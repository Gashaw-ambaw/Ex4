"""The real car behind the contract: camera frames in (RTSP), commands out (UDP), for `run.py race --source car`.
Packet, addresses and byte values come from the lecturer's beginner_car_control.py (github.com/naomital/my-car-control)."""

from __future__ import annotations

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
STEER_LEFT, STEER_CENTER, STEER_RIGHT = 0x40, 0x80, 0xC0  # lecturer: key A lowers the value (left: ESTIMATE, check on the car)
THROTTLE_STOP = 0x80
# The useful throttle range of the car. Both ESTIMATE until measured on the car (P3.3, Q12):
# lift the car, raise the byte one by one, note where the wheels start to turn (MIN_MOVE) and the top safe value (MAX).
THROTTLE_MIN_MOVE = 0x81  # smallest value that moves the car (guess: one step above stop)
THROTTLE_MAX = 0x8A  # the lecturer's "gentle forward" = our 100 %; raise slowly on the car
# Safe range for `run.py probe` on car day (docs/world/car_day.md): no reverse, no full throttle, servo limits.
PROBE_THROTTLE_MAX = 0xA6  # ESTIMATE: top of the throttle test in web research 2026-12-08; raise here if the car needs more
STOP_REPEATS = 10  # lecturer's stop_and_center: STOP 10 times, 0.05 s apart (UDP can drop packets)


def wheel_to_byte(wheel: int) -> int:
    """Wheel % (0 left, 50 straight, 100 right) -> steering byte, linear between full left and full right."""
    return round(STEER_LEFT + (STEER_RIGHT - STEER_LEFT) * wheel / 100)


def speed_to_byte(speed: int) -> int:
    """Speed % (0 to 100, no reverse) -> throttle byte. 0 = stop; 1-100 = linear from THROTTLE_MIN_MOVE to THROTTLE_MAX,
    so every speed above 0 really moves the car (no dead zone).
    Upgrade path: if the car turns out not linear, replace this body by a calibration table (% -> byte) measured on the car."""
    if speed <= 0:
        return THROTTLE_STOP
    return round(THROTTLE_MIN_MOVE + (THROTTLE_MAX - THROTTLE_MIN_MOVE) * (speed - 1) / 99)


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


def build_packet(wheel: int, speed: int) -> bytes:
    """The lecturer's 16-byte drive packet with our wheel and speed in it."""
    return packet_from_bytes(wheel_to_byte(wheel), speed_to_byte(speed))


def send_stop_burst(sock, address, gap_s: float) -> None:
    """Send STOP STOP_REPEATS times, then close the socket. A failed send (e.g. WiFi drop) does not end the burst:
    the next STOP may still get through, and the car must stop."""
    stop = packet_from_bytes(STEER_CENTER, THROTTLE_STOP)
    sent = 0
    try:
        for _ in range(STOP_REPEATS):
            try:
                sock.sendto(stop, address)
                sent += 1
            except OSError:
                pass
            if gap_s:
                time.sleep(gap_s)
    finally:
        sock.close()
        if sent == 0:  # only when the system reports the error; a lost UDP packet is not seen here
            print("STOP NOT SENT: the network failed. Catch the car!")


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


class CarCommandSink(CommandSink):
    """Sends one UDP packet per command. close() sends STOP several times (the car must stop), then ignores commands."""

    def __init__(self, ip: str = CAR_IP, port: int = CONTROL_PORT, stop_gap_s: float = 0.05) -> None:
        self.address = (ip, port)
        self.stop_gap_s = stop_gap_s
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.closed = False

    def send(self, command: Command, frame: Frame) -> None:
        if not self.closed:
            self.sock.sendto(build_packet(command.wheel, command.speed), self.address)

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        send_stop_burst(self.sock, self.address, self.stop_gap_s)


class CarFrameSource(FrameSource):
    """Camera frames from the car. A thread reads all the time and keeps only the newest frame (D7);
    frames that were replaced before the pilot took them go into `skipped_timestamps` (D4: one CSV row each)."""

    def __init__(self, url: str = RTSP_URL, timeout_s: float = 1.0, capture=None, pace_fps: float | None = None) -> None:
        # timeout_s (ESTIMATE): no new frame for this long = the stream is lost, latest() returns None and the race ends.
        # pace_fps: only for a video file (dry run): read at the file's frame rate, like a camera, not as fast as possible.
        self.pace_fps = pace_fps
        if capture is None:
            capture = cv2.VideoCapture(url)
            if not capture.isOpened():
                raise ConnectionError(f"cannot open the car video {url} (is the laptop on the car WiFi?)")
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # lecturer: keep at most one frame in OpenCV's buffer
        self.capture = capture
        self.timeout_s = timeout_s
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

    def latest(self) -> Frame | None:
        # Wait until the thread has a frame the pilot has not seen yet, then hand it over with the skipped list.
        with self._cond:
            self._cond.wait_for(lambda: self._newest is not None or self._ended, timeout=self.timeout_s)
            if self._newest is None:
                return None  # end of stream, or nothing new within timeout_s
            f, self._newest = self._newest, None
            skipped, self._skipped = tuple(self._skipped), []
            return Frame(image=f.image, index=f.index, timestamp=f.timestamp, skipped_timestamps=skipped)

    def close(self) -> None:
        # Tell the thread to stop, then free the camera stream.
        with self._cond:
            self._ended = True
            self._cond.notify_all()
        self.capture.release()
