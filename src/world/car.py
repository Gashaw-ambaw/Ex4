"""The real car behind the contract: camera frames in (RTSP), commands out (UDP), for `run.py race --source car`.
Packet, addresses and byte values come from the lecturer's beginner_car_control.py (github.com/naomital/my-car-control)."""

from __future__ import annotations

import os
import socket
import threading
import time

import cv2

from src.common import Command, CommandSink, Frame, FrameSource

# From the lecturer's code (MEASURED there, not yet on our car).
CAR_IP = "172.16.11.1"
CONTROL_PORT = 23458
RTSP_URL = "rtsp://172.16.11.1/live/ch00_1"
BASE_PACKET = bytes.fromhex("ca 47 d5 00 00 00 00 00 66 80 80 80 00 00 80 99")
STEERING_BYTE, THROTTLE_BYTE, CHECKSUM_BYTE = 9, 10, 14
CHECKSUM_INPUTS = (9, 10, 11)  # bytes XORed together into the checksum
# Left goes further than right: at 0x30 the circle is 13.8 cm, at 0x40 16.4 cm (MEASURED 2026-12-24 on the car).
STEER_LEFT, STEER_CENTER, STEER_RIGHT = 0x30, 0x80, 0xC0  # lecturer: key A lowers the value
THROTTLE_STOP = 0x80
# The useful throttle range of the car: MEASURED by A on car day 2026-12-09 (car lifted, byte raised one by one).
THROTTLE_MIN_MOVE = 0x8E  # smallest value that moves the car
THROTTLE_MAX = 0x96  # our 100 % (run 5: 60 s, about 2 laps, no departure); `run.py race --throttle-max` changes it
# Safe range for `run.py probe` (docs/world/car_day.md): no reverse, servo limits, throttle up to this byte.
PROBE_THROTTLE_MAX = 0xC0  # MEASURED by A on car day 2026-12-09: the top value tried on the car
# Car camera pitch for the pilot's floor model (negative = looking slightly up, see ground.py): MEASURED by A on car day 2026-12-09
# from the horizon in the race video (row 382 of 720). Indirect: it depends on the field of view, which is not measured yet.
CAR_CAMERA_PITCH_DEG = -2.3
CAR_STREAM_FPS = 25.8  # MEASURED 2026-12-19: rows per second in 3 race CSVs (25.73, 25.76 and 26.17; median gap 37 ms).
# The RTSP stream itself reports 30, so the race videos of the real car use this number to play at the real speed.
FPS_FALLBACK = 25.0  # ESTIMATE: frame rate used when a video file or the stream reports none (the car videos use CAR_STREAM_FPS)
FRAME_TIMEOUT_S = 1.0  # ESTIMATE, A's suggestion after essai7: the WiFi stream jumped and 0.3 s stopped a good run (largest gap in essai5/6 was 81 ms)
FIRST_FRAME_TIMEOUT_S = 5.0  # ESTIMATE, RTSP start takes time; before the first frame the car has no command yet
STOP_REPEATS = 10  # lecturer's stop_and_center: STOP 10 times, 0.05 s apart (UDP can drop packets)
# FFmpeg decoder threads for the stream. MEASURED 2026-12-22 on this laptop, a local live H.264 stream at 25.8 fps with the
# frame number in the picture, time from send to read: OpenCV's default (12 threads here) 495-499 ms, 2 threads 106-112 ms,
# 1 thread could not keep up (p90 752 ms); the options flags;low_delay|fflags;nobuffer changed nothing (499 ms).
# The car stream's codec is not checked yet.
DECODE_THREADS = 2


def wheel_to_byte(wheel: int) -> int:
    """Wheel % (0 left, 50 straight, 100 right) -> steering byte, linear on each side of 50."""
    full = STEER_CENTER - STEER_LEFT if wheel < 50 else STEER_RIGHT - STEER_CENTER  # the sides are not the same
    return round(STEER_CENTER + full * (wheel - 50) / 50)


def speed_to_byte(speed: int, throttle_max: int = THROTTLE_MAX) -> int:
    """Speed % (0 to 100, no reverse) -> throttle byte. 0 = stop; 1-100 = linear from THROTTLE_MIN_MOVE to throttle_max,
    so every speed above 0 really moves the car (no dead zone).
    Upgrade path: if the car turns out not linear, replace this body by a calibration table (% -> byte) measured on the car."""
    if speed <= 0:
        return THROTTLE_STOP
    return round(THROTTLE_MIN_MOVE + (throttle_max - THROTTLE_MIN_MOVE) * (speed - 1) / 99)


def packet_from_bytes(steer_byte: int, throttle_byte: int) -> bytes:
    """The lecturer's 16-byte drive packet with raw steering and throttle bytes, and a fresh checksum."""
    packet = bytearray(BASE_PACKET)
    packet[STEERING_BYTE] = steer_byte
    packet[THROTTLE_BYTE] = throttle_byte
    checksum = 0
    for i in CHECKSUM_INPUTS:
        checksum ^= packet[i]
    packet[CHECKSUM_BYTE] = checksum
    return bytes(packet)


def build_packet(wheel: int, speed: int, throttle_max: int = THROTTLE_MAX) -> bytes:
    """The lecturer's 16-byte drive packet with our wheel and speed in it."""
    return packet_from_bytes(wheel_to_byte(wheel), speed_to_byte(speed, throttle_max))


def send_stop_burst(sock, address, gap_s: float) -> None:
    """Send STOP STOP_REPEATS times, then close the socket. A failed send (e.g. WiFi drop, bad port) does not end the burst:
    the next STOP may still get through, and the car must stop. A Ctrl+C during the burst is kept until the burst is done,
    then raised again (the STOP matters more than the quick exit)."""
    stop = packet_from_bytes(STEER_CENTER, THROTTLE_STOP)
    sent = 0
    interrupted = None
    try:
        for _ in range(STOP_REPEATS):
            try:
                sock.sendto(stop, address)
                sent += 1
            except KeyboardInterrupt as e:
                interrupted = interrupted or e
            except Exception:  # OSError, or e.g. OverflowError for a bad port: try the next STOP
                pass
            try:
                if gap_s:
                    time.sleep(gap_s)
            except KeyboardInterrupt as e:
                interrupted = interrupted or e
    finally:
        sock.close()
        if sent == 0:  # only when the system reports the error; a lost UDP packet is not seen here
            print("STOP NOT SENT: the network failed. Catch the car!")
    if interrupted:
        raise interrupted


def probe(steer_byte: int, throttle_byte: int, seconds: float, ip: str = CAR_IP, port: int = CONTROL_PORT,
          period_s: float = 0.05, stop_gap_s: float = 0.05) -> int:
    """Car-day measurement (docs/world/car_day.md): send raw bytes for `seconds`, then STOP. Returns packets sent.
    Sends every 50 ms like the lecturer's tool (the car may stop if packets stop coming: ESTIMATE).
    STOP is sent in `finally`, so the car stops even on Ctrl+C."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    packet = packet_from_bytes(steer_byte, throttle_byte)
    sent = 0
    start = time.time()
    # The start time is printed so a phone video of screen + car can measure the delay to motion.
    print(f"probe start {time.strftime('%H:%M:%S')}.{int(start % 1 * 1000):03d}  steer=0x{steer_byte:02X} throttle=0x{throttle_byte:02X}")
    try:
        while time.time() - start < seconds:
            sock.sendto(packet, (ip, port))
            sent += 1
            time.sleep(period_s)
    finally:
        send_stop_burst(sock, (ip, port), stop_gap_s)
    return sent


def stream_fps(capture) -> float:
    """Frame rate a cv2 capture reports. Fallback when it is 0, not a number or not a camera rate."""
    try:
        value = float(capture.get(cv2.CAP_PROP_FPS))
    except (TypeError, ValueError):
        return FPS_FALLBACK  # the capture gave no number
    return value if 1 <= value <= 120 else FPS_FALLBACK  # NaN fails the test too


class CarCommandSink(CommandSink):
    """Sends one UDP packet per command. close() sends STOP several times (the car must stop), then ignores commands."""

    def __init__(self, ip: str = CAR_IP, port: int = CONTROL_PORT, stop_gap_s: float = 0.05,
                 throttle_max: int = THROTTLE_MAX) -> None:
        # Safety here too, not only in run.py: below MIN_MOVE a faster command would send a smaller byte (or reverse),
        # above the tested top the car was never tried.
        if not THROTTLE_MIN_MOVE <= throttle_max <= PROBE_THROTTLE_MAX:
            raise ValueError(f"throttle_max 0x{throttle_max:X} is outside 0x{THROTTLE_MIN_MOVE:02X}..0x{PROBE_THROTTLE_MAX:02X}")
        self.address = (ip, port)
        self.throttle_max = throttle_max  # the byte sent at speed 100 %
        self.stop_gap_s = stop_gap_s
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.closed = False
        self.send_errors = 0  # commands the network refused

    def send(self, command: Command, frame: Frame) -> None:
        if self.closed:
            return
        try:
            self.sock.sendto(build_packet(command.wheel, command.speed, self.throttle_max), self.address)
        except OSError:  # a short WiFi drop: D41 allows 1.0 s without frames, so one lost command must not end the race
            self.send_errors += 1
            if self.send_errors == 1:  # once: a message every frame would slow the loop and hide other lines
                print("command not sent (network error): the race goes on; the frame timeout stops it if the WiFi is gone")

    def close(self) -> None:
        if self.closed:
            return
        try:
            send_stop_burst(self.sock, self.address, self.stop_gap_s)
        finally:
            # The burst closes the socket. Still open = Ctrl+C came before the first STOP, so close() may try again.
            self.closed = self.sock.fileno() == -1


OPTIONS_ENV = "OPENCV_FFMPEG_CAPTURE_OPTIONS"  # FFmpeg options of OpenCV's FFMPEG backend, "key;value|key;value".
# MEASURED 2026-12-19 (this OpenCV 5.1.0 build, Windows, a local file with `format_whitelist`): the variable is read only when it is
# already in the environment as the program starts. Setting it from Python, before or after `import cv2`, is ignored (5 ways tried).
# So it is set in the shell before `python run.py`, and run.py only prints what is in effect (see `ffmpeg_options_note`).


def ffmpeg_options_note(environ=os.environ) -> str:
    """One line for the start of a car race: the FFmpeg options in effect, and a warning if they may have dropped TCP."""
    options = environ.get(OPTIONS_ENV, "")
    if not options:
        return "ffmpeg options: none (OpenCV default)"
    note = f"ffmpeg options: {options}"
    if "rtsp_transport" not in options:
        # ESTIMATE (OpenCV source as remembered, not checked on this build): OpenCV uses TCP only while the variable is not set.
        note += "  WARNING: no rtsp_transport in it, so the stream may no longer use TCP; add rtsp_transport;tcp"
    return note


CLOSE_JOIN_S = 1.0  # close() waits this long for the reader thread (ESTIMATE: far above one frame at 25 fps)


class CarFrameSource(FrameSource):
    """Camera frames from the car. A thread reads all the time and keeps only the newest frame (D7);
    frames that were replaced before the pilot took them go into `skipped_timestamps` (D4: one CSV row each)."""

    def __init__(self, url: str = RTSP_URL, timeout_s: float = FRAME_TIMEOUT_S, capture=None,
                 pace_fps: float | bool | None = None, first_frame_timeout_s: float = FIRST_FRAME_TIMEOUT_S,
                 decode_threads: int = DECODE_THREADS) -> None:
        # decode_threads: another count only for the A/B test on the car (run.py race --decode-threads).
        # timeout_s: no new frame for this long = the stream is lost, latest() returns None and the race ends (sinks send STOP).
        # first_frame_timeout_s: the wait for the very first frame is longer (the stream is still starting).
        # pace_fps: only for a video file (dry run): read at this frame rate (True = the file's own), like a camera, not as fast as possible.
        self.pace_fps = pace_fps
        self.decode_threads: int | None = None  # decoder threads in use, if OpenCV reports them (only for a stream opened here)
        if capture is None:
            try:
                capture = cv2.VideoCapture(url, cv2.CAP_FFMPEG, [cv2.CAP_PROP_N_THREADS, decode_threads])
            except (TypeError, AttributeError, cv2.error):  # an older OpenCV may raise here instead of giving a closed capture
                capture = None
            if capture is None or not capture.isOpened():  # another backend, or an OpenCV that refuses the parameter: OpenCV's plain open
                capture = cv2.VideoCapture(url)
            if not capture.isOpened():
                raise ConnectionError(f"cannot open the car video {url} (is the laptop on the car WiFi?)")
            # Lecturer's line. MEASURED 2026-12-19 on a video file: the FFMPEG backend answers False, so it does nothing;
            # the reader thread below already keeps only the newest frame.
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            # Read before the reader thread starts (see self.fps below). hasattr: an older OpenCV has no such property.
            threads = capture.get(cv2.CAP_PROP_N_THREADS) if hasattr(cv2, "CAP_PROP_N_THREADS") else 0
            self.decode_threads = int(threads) if threads >= 1 else None  # 0 or less: the backend does not report it
        self.capture = capture
        # Which OpenCV backend opened the stream (FFMPEG is expected); run.py prints it on car day.
        self.backend = capture.getBackendName() if hasattr(capture, "getBackendName") else "unknown"
        # Read once, before the reader thread starts: an OpenCV capture is not safe to use from two threads.
        self.fps = stream_fps(capture)  # frame rate for the race videos (fallback 25)
        if pace_fps is True:  # a video file: play it at the rate the file reports
            self.pace_fps = self.fps
        self.timeout_s = timeout_s
        self.first_frame_timeout_s = first_frame_timeout_s
        self.stop_reason: str | None = None  # why latest() returned None (None while the race runs); run.py prints it
        self._gave_first = False
        self._cond = threading.Condition()
        self._newest: Frame | None = None  # read by the thread, not yet given to the pilot
        self._skipped: list[float] = []  # timestamps of frames replaced before the pilot took them
        self._ended = False
        self._start = time.monotonic()
        self._thread = threading.Thread(target=self._read_loop, daemon=True)  # daemon: never blocks the exit
        self._thread.start()

    def _read_loop(self) -> None:
        # Runs in the thread: read frames as fast as the camera sends them, keep only the newest one.
        index = 0  # counts every frame the camera sent, so a gap in Frame.index = skipped frames
        while not self._ended:
            if self.pace_fps:
                # Wait until this frame is due: frame `index` comes at index / pace_fps seconds.
                time.sleep(max(0.0, self._start + index / self.pace_fps - time.monotonic()))
            ok, image = self.capture.read()
            with self._cond:
                if not ok or self._ended:
                    self._ended = True
                    self._cond.notify_all()
                    return
                if self._newest is not None:
                    self._skipped.append(self._newest.timestamp)  # the pilot never saw it
                self._newest = Frame(image=image, index=index, timestamp=time.monotonic() - self._start)
                index += 1
                self._cond.notify_all()

    def now(self) -> float:
        """Seconds on the clock of Frame.timestamp, to tell how long a frame has been in the computer."""
        return time.monotonic() - self._start

    def latest(self) -> Frame | None:
        # Wait until the thread has a frame the pilot has not seen yet, then hand it over with the skipped list.
        wait_s = self.timeout_s if self._gave_first else self.first_frame_timeout_s
        with self._cond:
            self._cond.wait_for(lambda: self._newest is not None or self._ended, timeout=wait_s)
            if self._newest is None:
                if self._ended:
                    self.stop_reason = "end of stream"
                elif self._gave_first:
                    self.stop_reason = f"no new frame for {wait_s:g} s"
                else:
                    self.stop_reason = f"no first frame within {wait_s:g} s"
                return None
            self._gave_first = True
            f, self._newest = self._newest, None
            skipped, self._skipped = tuple(self._skipped), []
            return Frame(image=f.image, index=f.index, timestamp=f.timestamp, skipped_timestamps=skipped)

    def close(self) -> None:
        # Tell the thread to stop, then free the camera stream.
        with self._cond:
            self._ended = True
            self._cond.notify_all()
        # Release only after the reader left read(): an OpenCV capture is not safe to use from two threads.
        self._thread.join(CLOSE_JOIN_S)
        if not self._thread.is_alive():  # stuck in read(): leave it, the daemon thread ends with the program
            self.capture.release()
