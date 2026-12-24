"""Race loop and recorder (R33/R34, D22): run the contract loop and save the original and the overlay video.
The same loop serves the simulator today and the real car later; only the source and the sinks change.
The two videos are written by background threads: the camera sends a frame every 38 ms and writing both files takes about as long.
The recorder also gives the telemetry (src/world/race_log.py) one row per processed frame, with the loop times."""

from __future__ import annotations

import queue
import statistics
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2

from src.common import CommandSink, Frame, FrameSource, Pilot, PilotOutput
from src.pilot.overlay import draw_overlay

QUEUE_SIZE = 16  # frames waiting for each file: 16 x 2.64 MiB (1280x720 BGR) x 2 files = about 85 MiB (calculated)
RETRY_S = 0.1  # a full queue is waited for in steps this long, so Ctrl+C and the STOP of the car never get stuck behind it
_END = object()  # put in a queue to tell its thread that no more frames come


class _VideoThread:
    """One video file with its own thread and queue. The race loop only puts frames in the queue."""

    def __init__(self, path: Path, fps: float, size: tuple[int, int], queue_size: int, label: str) -> None:
        self.writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
        self.queue: queue.Queue = queue.Queue(queue_size)
        self.error: BaseException | None = None  # the first error of the writer; close() raises it at the end
        if not self.writer.isOpened():  # a file locked by a player (Windows) or a missing codec: say so, do not claim "written N"
            self.error = OSError(f"cannot open the video file {path} (is it open in a player? no mp4 codec?)")
        self.written = 0  # video frames really written (a repeated frame counts each time)
        self.peak = 0  # most frames that waited in the queue at one moment
        self.thread = threading.Thread(target=self._run, name=f"race-writer-{label}", daemon=True)  # daemon: never blocks the exit
        self.thread.start()

    def _run(self) -> None:
        # Runs in the thread: write what comes, until the end marker.
        while True:
            item = self.queue.get()
            if item is _END:
                return
            if self.error is not None:
                continue  # this file failed: keep emptying the queue, so the race loop never waits for it
            image, repeats = item
            try:
                for _ in range(repeats):
                    self.writer.write(image)
                    self.written += 1
            except BaseException as error:  # kept, and raised by close() after both files are closed
                self.error = error

    def put(self, image, repeats: int) -> float:
        """Add a frame. Returns the seconds the caller waited for a free place (0 when the queue was not full).
        Never drops a frame: the video must keep one frame for each CSV row (D4)."""
        waited = 0.0
        try:
            self.queue.put_nowait((image, repeats))
        except queue.Full:
            start = time.monotonic()
            while self.thread.is_alive():  # a dead thread would never make room
                try:
                    self.queue.put((image, repeats), timeout=RETRY_S)
                    break
                except queue.Full:
                    pass
            waited = time.monotonic() - start
        self.peak = max(self.peak, self.queue.qsize())
        return waited

    def finish(self) -> None:
        """Let the thread write everything in the queue and stop, then release the file (so the video is readable)."""
        try:
            while self.thread.is_alive():
                try:
                    self.queue.put(_END, timeout=RETRY_S)
                    break
                except queue.Full:
                    pass
            while self.thread.is_alive():
                self.thread.join(RETRY_S)
        finally:
            self.writer.release()  # also after a Ctrl+C: a file that is not released cannot be played


class RaceRecorder:
    """Writes `<name>_original.mp4` (camera image) and `<name>_overlay.mp4` (A's overlay) in `out_dir`.

    The overlay is drawn in the caller's thread (A's code, short); only the writing to disk is done in background threads.
    Every frame source gives a new image array for each frame, so a queued image is never changed by the source."""

    def __init__(self, out_dir: Path, name: str, fps: float, queue_size: int = QUEUE_SIZE, clock=time.perf_counter,
                 telemetry=None) -> None:
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        self.original_path = out_dir / f"{name}_original.mp4"
        self.overlay_path = out_dir / f"{name}_overlay.mp4"
        self.fps = fps
        self._queue_size = queue_size
        self.clock = clock  # only for the loop statistics and times; a test gives a fake one
        self.telemetry = telemetry  # a race_log.Telemetry, or None
        self.first_frame_at: datetime | None = None  # wall clock, to match videos filmed with a phone
        self._videos: tuple[_VideoThread, _VideoThread] | None = None  # opened at the first frame: (original, overlay)
        self._closed = False
        self._write_times: list[float] = []  # clock value at each write() call
        self._first_repeats = 0  # video frames of the first write() call
        self._skipped = 0
        self._wait_max_s = 0.0
        self._wait_total_s = 0.0

    def write(self, frame: Frame, out: PilotOutput, pilot_ms: float | None = None, frame_age_ms: float | None = None) -> None:
        """Add one frame to both videos: the camera image as it came, and the same image with the overlay."""
        if self._closed:
            return  # ignored on purpose, like the CSV sink: a late frame must not stop a race
        self._write_times.append(self.clock())
        if self.first_frame_at is None:
            self.first_frame_at = datetime.now().astimezone()
        overlay = draw_overlay(frame.image, out, f"race  frame {frame.index}  t {frame.timestamp:.1f} s")
        if self._videos is None:
            h, w = frame.image.shape[:2]
            self._videos = (_VideoThread(self.original_path, self.fps, (w, h), self._queue_size, "original"),
                            _VideoThread(self.overlay_path, self.fps, (w, h), self._queue_size, "overlay"))
        # A skipped frame is written as a copy of this one, so the video keeps the real time (D4).
        repeats = 1 + len(frame.skipped_timestamps)
        if len(self._write_times) == 1:
            self._first_repeats = repeats
        self._skipped += len(frame.skipped_timestamps)
        waited = self._videos[0].put(frame.image, repeats) + self._videos[1].put(overlay, repeats)
        self._wait_max_s = max(self._wait_max_s, waited)
        self._wait_total_s += waited
        if self.telemetry is not None:
            times = self._write_times
            self.telemetry.row(frame, out, frame_age_ms=frame_age_ms, pilot_ms=pilot_ms,
                               overlay_ms=(self.clock() - times[-1]) * 1000,
                               loop_ms=(times[-1] - times[-2]) * 1000 if len(times) > 1 else None)

    def close(self) -> None:
        # Safe to call twice. Both files are closed even if one fails; the first error is raised only at the end.
        if self._closed:
            return
        self._closed = True
        if self.telemetry is not None:
            self.telemetry.close()  # never raises
        errors: list[BaseException] = []
        for video in self._videos or ():
            try:
                video.finish()
            except BaseException as error:  # e.g. Ctrl+C while waiting: still close the other file
                errors.append(error)
        errors += [video.error for video in self._videos or () if video.error is not None]
        if errors:
            raise errors[0]

    def stats(self) -> dict:
        """Numbers for the line at the end of a race. Complete only after close()."""
        times = self._write_times
        gaps = [b - a for a, b in zip(times, times[1:])]  # seconds between two frames the pilot took = the loop period
        processed = len(times)
        video_frames = processed + self._skipped  # what the camera sent
        span = times[-1] - times[0] if processed > 1 else 0.0
        videos = self._videos or ()
        return {
            "processed": processed,
            "skipped": self._skipped,
            "written": min((v.written for v in videos), default=0),  # the smaller file: a failed file shows here
            "loop_median_s": statistics.median(gaps) if gaps else 0.0,
            "loop_max_s": max(gaps, default=0.0),
            # Frames after the first write() call, over the time since then; 0 when there is no span to divide by.
            "effective_fps": (video_frames - self._first_repeats) / span if span > 0 else 0.0,
            "peak_original": videos[0].peak if videos else 0,
            "peak_overlay": videos[1].peak if videos else 0,
            "wait_max_s": self._wait_max_s,
            "wait_total_s": self._wait_total_s,
        }

    def summary_line(self) -> str:
        """One line for the end of a race: was the loop slowed by the disk, how many frames were skipped, the real rate."""
        s = self.stats()
        if s["processed"] == 0:
            return "recorder: no frame"
        median, effective = s["loop_median_s"], s["effective_fps"]
        loop = f"{1 / median:.1f} Hz (median {median * 1000:.1f} ms, max {s['loop_max_s'] * 1000:.1f} ms)" if median > 0 else "n/a"
        return (f"recorder: processed {s['processed']}, skipped {s['skipped']}, written {s['written']} | loop {loop}"
                f" | camera rate {f'{effective:.1f} fps' if effective > 0 else 'n/a'}"
                f" | queue peak original {s['peak_original']}, overlay {s['peak_overlay']} (of {self._queue_size})"
                f" | loop waited for a full queue: max {s['wait_max_s'] * 1000:.0f} ms, total {s['wait_total_s'] * 1000:.0f} ms")


def run_race(source: FrameSource, pilot: Pilot, sinks: list[CommandSink], recorder: RaceRecorder,
             max_frames: int | None = None) -> int:
    """The loop of contract.md. Returns the number of frames the pilot processed."""
    count = 0
    timed = recorder.telemetry is not None  # take times only when somebody writes them down
    camera_now = getattr(source, "now", None)  # the clock of Frame.timestamp; only the car camera has it
    pilot.reset()
    try:
        # One step: newest frame in, pilot decides, command to every sink, frame to both videos.
        while max_frames is None or count < max_frames:
            frame = source.latest()
            if frame is None:
                break
            start = recorder.clock() if timed else 0.0
            output = pilot.process(frame)
            pilot_ms = (recorder.clock() - start) * 1000 if timed else None
            for sink in sinks:
                sink.send(output.command, frame)
            age_ms = (camera_now() - frame.timestamp) * 1000 if timed and camera_now else None  # right after the send
            recorder.write(frame, output, pilot_ms=pilot_ms, frame_age_ms=age_ms)
            count += 1
    finally:
        # On exit (end, error, Ctrl+C): sinks first (the car receives STOP), then the video files, then the source
        # (so a camera that fails to close cannot leave the videos unreadable).
        # One failing close (e.g. a second Ctrl+C in the STOP burst) must not skip the others: all run, the first error is raised.
        errors = []
        for close in [*(sink.close for sink in sinks), recorder.close, source.close]:
            try:
                close()
            except BaseException as error:
                errors.append(error)
        if errors:
            raise errors[0]
    return count
