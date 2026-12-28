"""The dashboard's car loop: frame in, the pilot decides, DriveControl chooses what is sent, each drive is recorded.
The web server only reads the last snapshot, so a slow browser never slows the car.
A second thread (guard) stops the car even when the loop itself waits for the camera or the pilot."""

from __future__ import annotations

import copy
import dataclasses
import queue
import threading
import time
from datetime import date
from pathlib import Path
from types import SimpleNamespace

from src.common import STOP, Frame, PilotOutput
from src.pilot.race_csv import CsvCommandSink
from src.world.race import RaceRecorder
from src.world.race_log import RaceMeta, Telemetry, new_race_dir

from .drive import DriveControl

AUTO_LIMIT_S = 60.0  # an autonomous drive ends like a race (assignment: one minute)
RETRY_S = 1.0  # pause between two tries to reach the camera
STALL_S = 3.0  # ESTIMATE: no picture for this long = open the stream again (a shorter gap only stops the car)
STOP_FRAMES = 10  # this many stopped frames go into the recording before it is closed
GUARD_S = 0.05  # period of the guard thread, the gap between STOP packets in the lecturer's tool
LOOP_STALL_S = 0.5  # ESTIMATE: no new command for the car this long = stop (a frame comes every 39 ms)
STOP_HOLD_S = 2.0  # ESTIMATE: STOP is repeated this long after a drive (UDP drops packets); not for ever,
# because a race may run beside an open dashboard
RECORD_QUEUE = 32  # frames that may wait for the disk, about 85 MB at 1280x720 (calculated)


class DriveRecording:
    """One folder per drive, the same files as a race (D22). A recording error never stops the driving."""

    def __init__(self, out: Path, mode: str, speed: int, fps: float, pilot, throttle_max: int | None,
                 options: dict, git: dict) -> None:
        # The telemetry reads this copy and not the pilot: we write in another thread, after the pilot moved on.
        self.view = SimpleNamespace(controller=None, state="")
        folder = new_race_dir(out, f"{date.today().isoformat()}_dash_{mode}_s{speed}")
        self.name = folder.name
        self.csv = CsvCommandSink(folder, self.name)
        self.recorder = RaceRecorder(folder, self.name, fps=fps, telemetry=Telemetry(
            folder / f"{self.name}_telemetry.csv", self.view, throttle_max))
        self.meta = RaceMeta(folder / f"{self.name}_meta.json", self.name, {**options, "mode": mode, "max_speed": speed}, git)

    def write(self, frame: Frame, out: PilotOutput, pilot_ms: float, age_ms: float | None, view=None) -> None:
        if view is not None:
            vars(self.view).update(vars(view))
        self.csv.send(out.command, frame)
        self.recorder.write(frame, out, pilot_ms=pilot_ms, frame_age_ms=age_ms)

    def close(self, reason: str) -> None:
        try:
            self.csv.close()
            self.recorder.close()
        finally:
            self.meta.finish(reason, self.recorder)


class BackgroundRecording:
    """A recording in its own thread: making the folder, writing and closing never make the car loop wait."""

    def __init__(self, create) -> None:
        self.name: str | None = None  # known once the folder exists
        self.failed = False
        self.dropped = 0
        self._items: queue.Queue = queue.Queue()
        self.thread = threading.Thread(target=self._run, args=(create,), name="dashboard-recording", daemon=True)  # daemon: never blocks the exit
        self.thread.start()

    def write(self, *row) -> None:
        if self._items.qsize() < RECORD_QUEUE:
            self._items.put(row)
        else:  # the disk is too slow: lose a frame of the video, not control of the car
            self.dropped += 1

    def close(self, reason: str) -> None:
        self._items.put(reason)  # a str = the end; does not wait

    def _run(self, create) -> None:
        recording = None
        try:
            recording = create()
            self.name = recording.name
            while True:
                item = self._items.get()
                if isinstance(item, str):
                    break
                recording.write(*item)
        except Exception as error:
            print(f"recording failed (driving goes on): {error!r}")
            self.failed, item = True, "recording error"
        if recording is not None:
            try:
                recording.close(item)  # also after an error, so the videos can be played
                dropped = f" ({self.dropped} frames dropped: slow disk)" if self.dropped else ""
                print(f"recorded: {recording.name}{dropped}")
            except Exception as error:
                print(f"close failed: {error!r}")


class DashboardSession:
    def __init__(self, open_source, pilot, sinks: list, control: DriveControl, *, record=None,
                 urgent_sink=None, pace_s: float = 0.0, reconnect: bool = False, clock=time.monotonic) -> None:
        # open_source() -> FrameSource, or raises. Called in the loop's thread, so the page is up before the camera is.
        # reconnect: a live camera is opened again and again; a file or the simulator only once.
        # record(mode, speed) -> DriveRecording, or None for no recording.
        # urgent_sink: the car's sink. It may get STOP from the web server's thread at once (UDP is thread safe), and it
        # gets nothing while no drive runs. The simulator's sink is not urgent: it needs a command for every step.
        # pace_s: the simulator gives frames as fast as asked, so the loop waits this long per frame.
        self.open_source, self.pilot, self.sinks, self.control = open_source, pilot, sinks, control
        self.record, self.urgent_sink, self.pace_s, self.clock = record, urgent_sink, pace_s, clock
        self.reconnect = reconnect
        self.source = None
        self._quit = threading.Event()
        self.link = "connecting"  # connecting, live, stalled (short gap), lost (opening again), crashed (our bug) or ended
        self.link_error = ""  # the last reason, a code from camera.py or a message
        self.shown = 0  # number of the newest frame, over all connections (Frame.index starts again)
        self._last_frame_at = 0.0
        self.latest: tuple[Frame, PilotOutput] | None = None  # for the video of the page; output.command = what was sent
        self.data: dict = {"state": "", "line_found": False, "wheel": 50, "speed": 0, "pilot_wheel": 50, "pilot_speed": 0}
        self._recording: BackgroundRecording | None = None
        self._recordings: list[BackgroundRecording] = []  # also the closed ones that still write
        self._commanded_at = clock()  # when the loop last gave the car a command
        self._was_running, self._stop_until = False, 0.0  # for the repeated STOP
        self._urgent_failed = False  # the last urgent send raised: its message is printed once
        self._recorded = 0  # drive_number of the last drive that got a recording
        self._reset_for = 0  # drive_number the pilot was last reset for
        self._stopped_frames = 0
        self._drive_start: float | None = None  # frame timestamp of the first frame of this drive

    def stop(self, reason: str, by_hand: bool = False) -> None:
        """Stop now: called by the web server, does not wait for the next camera frame.
        by_hand: a person pressed STOP, so it is repeated even if no drive was running (the earlier STOP may be lost).
        Not for the other reasons: a lost camera calls this again and again, and would disturb a race beside us."""
        with self.control.lock:  # the loop sends under the same lock, so no older command can follow this STOP
            if self.control.running or by_hand:
                self._was_running, self._stop_until = False, self.clock() + STOP_HOLD_S
            self.control.stop(reason)
            if self._car_needs_commands():
                self._send_urgent(STOP)
            self.data = {**self.data, "wheel": STOP.wheel, "speed": STOP.speed}  # no new frame may come to say it

    def _car_needs_commands(self) -> bool:
        """A drive runs, or it ended so recently that STOP is still repeated. Else the car may belong to a race beside us."""
        return self.control.running or self._was_running or self.clock() < self._stop_until

    def _send_urgent(self, command) -> bool:
        """Send to the car at once. False = the network refused it. Never raises: a stop must finish its other steps."""
        sink = self.urgent_sink
        if sink is None:
            return True
        errors = getattr(sink, "send_errors", 0)  # the car's sink counts network errors, it does not raise them
        try:
            sink.send(command, None)
        except Exception as error:
            if not self._urgent_failed:  # once, not 20 times a second
                print(f"command not sent, trying again: {error!r}")
            self._urgent_failed = True
            return False
        self._urgent_failed = False
        return getattr(sink, "send_errors", 0) == errors

    @property
    def quit(self) -> bool:
        return self._quit.is_set()

    def close(self) -> None:
        """Ask the loop to end (it sends STOP)."""
        self._quit.set()

    def start(self, driver: str) -> None:
        with self.control.lock:
            if self.link == "live":  # never drive without a picture
                self._commanded_at = self.clock()
                self.control.start(driver, self._commanded_at)

    def guard(self) -> None:
        """The stop rules that must not wait for the next frame. Called every GUARD_S by its own thread."""
        with self.control.lock:
            control, now = self.control, self.clock()
            self._was_running = self._was_running or control.running  # so a stop made below is repeated too
            control.check_silence(now)
            if control.running and now - self._commanded_at > LOOP_STALL_S:
                control.stop("no new frame in time")
            if control.running:
                self._stop_until = 0.0
                command = control.coast()  # W released or S pressed
            else:
                if self._was_running:  # stopped since the last look
                    self._was_running, self._stop_until = False, now + STOP_HOLD_S
                command = STOP if now < self._stop_until else None
            if command is not None and not self._send_urgent(command) and not control.running:
                self._stop_until = now + STOP_HOLD_S  # count again from the last failure: STOP must go out after it

    def _guard_loop(self, done: threading.Event) -> None:
        while not done.wait(GUARD_S):
            self._try(self.guard)

    def step(self) -> bool:
        """One frame. False = this source gives no more (or the camera is silent for too long)."""
        frame = self.source.latest()
        if frame is None:
            self.stop("no picture from the camera")
            reason = getattr(self.source, "stop_reason", None) or "end of stream"
            stalled = reason != "end of stream" and self.clock() - self._last_frame_at < STALL_S
            self.link, self.link_error = ("stalled" if stalled else "lost"), reason
            return stalled
        self._last_frame_at = self.clock()
        control = self.control
        if control.drive_number != self._reset_for:  # a new start: forget the old line history
            self._reset_for = control.drive_number
            self.pilot.reset()
            self._drive_start = frame.timestamp
        self.pilot.set_max_speed(control.auto_speed)  # here and not in the web server: only this thread uses the pilot
        before = self.clock()
        out = self.pilot.process(frame)
        now = self.clock()
        with control.lock:
            # Start was pressed while the pilot was working: this answer and _drive_start belong to the old drive.
            new_drive = control.drive_number != self._reset_for
            self._was_running = self._was_running or control.running  # a stop made below is still sent, and repeated
            car_needs_commands = self._car_needs_commands()
            if new_drive:
                command = STOP
            else:
                if (control.running and control.mode == "auto" and self._drive_start is not None
                        and frame.timestamp - self._drive_start >= AUTO_LIMIT_S):
                    control.stop(f"{AUTO_LIMIT_S:g} s are over")
                command = control.command(out.command, now)
            for sink in self.sinks:
                if sink is not self.urgent_sink or car_needs_commands:
                    sink.send(command, frame)
            self._commanded_at = self.clock()
            running, mode, number = control.running and not new_drive, control.mode, control.drive_number
        sent = dataclasses.replace(out, command=command)
        camera_now = getattr(self.source, "now", None)
        age_ms = (camera_now() - frame.timestamp) * 1000 if camera_now else None
        self._record(frame, sent, running, mode, number, (now - before) * 1000, age_ms)
        self.latest = (frame, sent)
        self.shown += 1
        self.link, self.link_error = "live", ""
        debug = getattr(getattr(self.pilot, "controller", None), "debug", None)
        self.data = {
            "state": debug.state if debug is not None else getattr(self.pilot, "state", ""),
            "line_found": bool(out.line_found), "wheel": command.wheel, "speed": command.speed,
            "pilot_wheel": out.command.wheel, "pilot_speed": out.command.speed,
            "visible_cm": None if debug is None else round(float(debug.visible_cm), 1),
            "offset_cm": None if debug is None else round(float(debug.offset), 1),
            "bend": None if debug is None else round(float(debug.bend), 2),
            "age_ms": None if age_ms is None else round(age_ms),
            "pilot_ms": round((now - before) * 1000, 1),
            "drive_s": round(frame.timestamp - self._drive_start, 1) if running and self._drive_start is not None else None,
        }
        return True

    def _record(self, frame, sent, running, mode, number, pilot_ms, age_ms) -> None:
        recording = self._recording
        if recording is not None and (number != self._recorded or recording.failed
                                      or (not running and self._stopped_frames >= STOP_FRAMES)):
            self._finish()
        self._stopped_frames = 0 if running else self._stopped_frames + 1
        if running and self.record is not None and number != self._recorded:
            self._recorded = number
            record, speed = self.record, self.control.auto_speed if mode == "auto" else self.control.manual_speed
            self._recording = BackgroundRecording(lambda: record(mode, speed))
            self._recordings = [r for r in self._recordings if r.thread.is_alive()] + [self._recording]
        if self._recording is not None:
            debug = getattr(getattr(self.pilot, "controller", None), "debug", None)
            view = SimpleNamespace(controller=SimpleNamespace(debug=copy.copy(debug)),
                                   state=getattr(self.pilot, "state", ""))
            self._recording.write(frame, sent, pilot_ms, age_ms, view)

    def _finish(self) -> None:
        recording, self._recording = self._recording, None
        if recording is not None:
            recording.close(self.control.reason or "new drive")

    def wait_recordings(self, timeout_s: float = 30.0) -> None:
        """Wait until the closed recordings are on the disk."""
        end = time.monotonic() + timeout_s
        for recording in self._recordings:
            if recording is not self._recording:
                recording.thread.join(max(0.0, end - time.monotonic()))

    @property
    def recording_name(self) -> str | None:
        return None if self._recording is None else self._recording.name

    def _drive(self) -> None:
        """Frames of one connection, until it ends."""
        next_time = self.clock()
        while not self.quit and self.step():
            if self.pace_s:
                next_time = max(next_time + self.pace_s, self.clock())
                time.sleep(max(0.0, next_time - self.clock()))

    def _close_source(self) -> None:
        source, self.source = self.source, None
        if source is not None:
            source.close()

    def run(self) -> None:
        done = threading.Event()
        guard = threading.Thread(target=self._guard_loop, args=(done,), name="dashboard-guard")
        guard.start()
        try:
            while not self.quit:
                try:
                    self.source = self.open_source()
                    self._last_frame_at = self.clock()
                    self._drive()
                except Exception as error:  # e.g. no WiFi, or a bug in the pilot: stop the car, keep the page alive
                    no_camera = isinstance(error, ConnectionError)
                    self.stop("no picture from the camera" if no_camera else "error")
                    code = getattr(error, "code", None) or f"{type(error).__name__}: {error}"
                    if code != self.link_error:  # once, not every second
                        print(f"camera: {code}")
                    self.link, self.link_error = "lost" if no_camera else "crashed", code
                if self.quit:
                    break  # the car is closed first, below
                for close in (self._finish, self._close_source):
                    self._try(close)
                if not self.reconnect:
                    self.link = "crashed" if self.link == "crashed" else "ended"
                    self._quit.wait()
                self._quit.wait(RETRY_S)
        finally:
            # The car first (STOP), then the video files, then the camera. One failing close does not skip the others.
            self.control.stop("dashboard closed")
            done.set()
            guard.join()  # before the sinks close: it sends through one of them
            for close in [*(sink.close for sink in self.sinks), self._finish, self._close_source, self.wait_recordings]:
                self._try(close)

    @staticmethod
    def _try(close) -> None:
        try:
            close()
        except Exception as error:
            print(f"close failed: {error!r}")
