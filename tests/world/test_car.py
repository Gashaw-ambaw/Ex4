"""Tests for the real-car adapter (src/world/car.py): the lecturer's packet, % -> byte values, the UDP sink, the camera source."""

import socket
import threading
import time

import numpy as np
import pytest

from src.common import STOP, Command, Frame
from src.world.car import (
    STOP_REPEATS,
    THROTTLE_MAX,
    THROTTLE_MIN_MOVE,
    CarCommandSink,
    CarFrameSource,
    build_packet,
    packet_from_bytes,
    probe,
    speed_to_byte,
    wheel_to_byte,
)

LECTURER_STOP = bytes.fromhex("ca 47 d5 00 00 00 00 00 66 80 80 80 00 00 80 99")  # stop and centred
LECTURER_FORWARD = bytes.fromhex("ca 47 d5 00 00 00 00 00 66 80 8a 80 00 00 8a 99")  # gentle forward


def test_stop_packet_is_the_lecturers_stop_packet():
    assert build_packet(50, 0) == LECTURER_STOP


def test_full_speed_straight_is_the_lecturers_forward_packet():
    assert build_packet(50, 100) == LECTURER_FORWARD


def test_checksum_is_xor_of_steering_throttle_and_byte_11():
    p = build_packet(0, 100)
    assert p[9] == 0x40 and p[10] == THROTTLE_MAX
    assert p[14] == p[9] ^ p[10] ^ p[11]


def test_wheel_maps_0_50_100_to_full_left_straight_full_right():
    assert (wheel_to_byte(0), wheel_to_byte(50), wheel_to_byte(100)) == (0x40, 0x80, 0xC0)


def test_speed_0_is_stop_and_100_is_throttle_max():
    assert speed_to_byte(0) == 0x80 and speed_to_byte(100) == THROTTLE_MAX


def test_every_speed_above_0_moves_the_car():
    # No dead zone: 1 % already sends the smallest value that moves the car.
    assert speed_to_byte(1) == THROTTLE_MIN_MOVE
    assert all(speed_to_byte(s) >= THROTTLE_MIN_MOVE for s in range(1, 101))


def test_speed_is_linear_between_min_move_and_max():
    values = [speed_to_byte(s) for s in range(1, 101)]
    assert values == sorted(values)  # faster never gives a smaller byte
    assert THROTTLE_MIN_MOVE < speed_to_byte(50) < THROTTLE_MAX


@pytest.fixture
def receiver():
    """A local UDP socket that plays the car."""
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))  # port 0: the OS picks a free port
    rx.settimeout(1.0)
    yield rx
    rx.close()


def received(rx):
    """All packets waiting on the receiver."""
    packets = []
    rx.settimeout(0.2)
    try:
        while True:
            packets.append(rx.recv(64))
    except socket.timeout:
        return packets


FRAME = Frame(image=np.zeros((4, 4, 3), np.uint8), index=0, timestamp=0.0)


def test_sink_sends_one_packet_per_command(receiver):
    sink = CarCommandSink("127.0.0.1", receiver.getsockname()[1], stop_gap_s=0)
    sink.send(Command(50, 100), FRAME)
    sink.send(Command(0, 0), FRAME)
    assert received(receiver) == [LECTURER_FORWARD, build_packet(0, 0)]
    sink.close()


def test_sink_close_sends_stop_several_times_then_nothing(receiver):
    sink = CarCommandSink("127.0.0.1", receiver.getsockname()[1], stop_gap_s=0)
    sink.close()
    assert received(receiver) == [LECTURER_STOP] * STOP_REPEATS
    sink.close()  # a second close is safe and sends nothing
    sink.send(Command(50, 100), FRAME)  # after close, commands are ignored
    assert received(receiver) == []


class FakeCapture:
    """Stands in for cv2.VideoCapture: n frames, `delay` s each, then end of stream (or blocks if `hang`)."""

    def __init__(self, n, delay=0.0, hang=False):
        self.n, self.delay, self.hang, self.i = n, delay, hang, 0
        self.released = threading.Event()

    def read(self):
        if self.i >= self.n:
            if self.hang:
                self.released.wait(5)  # like a stream that stops sending
            return False, None
        time.sleep(self.delay)
        self.i += 1
        return True, np.full((4, 4, 3), self.i, np.uint8)

    def release(self):
        self.released.set()


def drain(source):
    frames = []
    while (f := source.latest()) is not None:
        frames.append(f)
    return frames


def test_source_gives_every_frame_when_the_pilot_keeps_up():
    source = CarFrameSource(capture=FakeCapture(5, delay=0.02), timeout_s=1.0)
    frames = drain(source)
    source.close()
    assert [f.index for f in frames] == [0, 1, 2, 3, 4]
    assert all(f.skipped_timestamps == () for f in frames)
    assert all(b.timestamp > a.timestamp for a, b in zip(frames, frames[1:]))


def test_source_drops_old_frames_and_counts_them_as_skipped():
    # The camera is faster than the pilot: only the newest frame is given (D7); the others are counted (D4).
    source = CarFrameSource(capture=FakeCapture(20, delay=0.005), timeout_s=1.0)
    frames = []
    while (f := source.latest()) is not None:
        frames.append(f)
        time.sleep(0.03)  # a slow pilot
    source.close()
    assert len(frames) < 20
    for a, b in zip(frames, frames[1:]):
        assert len(b.skipped_timestamps) == b.index - a.index - 1  # one timestamp per skipped frame
    assert frames[-1].index == 19  # the newest frame at the end of the stream is not lost
    total = len(frames) + sum(len(f.skipped_timestamps) for f in frames)
    assert total == frames[-1].index + 1  # every original frame is either given or counted


def test_source_returns_none_when_the_stream_hangs():
    capture = FakeCapture(1, hang=True)
    source = CarFrameSource(capture=capture, timeout_s=0.2)
    assert source.latest().index == 0
    start = time.monotonic()
    assert source.latest() is None  # no new frame within timeout_s: the race ends, the sinks send STOP
    assert time.monotonic() - start < 1.0
    source.close()
    assert capture.released.is_set()


def test_paced_source_reads_a_file_in_real_time_like_a_camera():
    # A video file is read much faster than a camera sends; pace_fps makes it real time (dry run without the car).
    source = CarFrameSource(capture=FakeCapture(6), timeout_s=1.0, pace_fps=50)
    start = time.monotonic()
    frames = drain(source)
    source.close()
    assert time.monotonic() - start >= 5 / 50  # 6 frames at 50 fps take at least 0.1 s
    assert [f.index for f in frames] == [0, 1, 2, 3, 4, 5]  # a fast pilot keeps up: nothing skipped


def test_source_that_cannot_open_raises():
    with pytest.raises(ConnectionError):
        CarFrameSource(url="no_such_video.mp4", timeout_s=0.2)


def test_stop_constant_matches_the_contract():
    assert build_packet(STOP.wheel, STOP.speed) == LECTURER_STOP


# Car-day probe (docs/world/car_day.md): raw bytes, so we can find the dead zone and the steering limits on the car.
def test_packet_from_raw_bytes_is_the_lecturers_packet():
    assert packet_from_bytes(0x80, 0x8A) == LECTURER_FORWARD
    assert packet_from_bytes(0x80, 0x80) == LECTURER_STOP


def test_probe_sends_the_bytes_for_the_given_time_then_stop(receiver):
    port = receiver.getsockname()[1]
    sent = probe(0x80, 0x90, 0.2, "127.0.0.1", port, period_s=0.05, stop_gap_s=0)
    packets = received(receiver)
    assert sent >= 3  # 0.2 s / 0.05 s = about 4 packets
    assert all(p[10] == 0x90 for p in packets[:sent])
    assert packets[sent:] == [LECTURER_STOP] * STOP_REPEATS  # always ends with STOP


def test_probe_sends_stop_even_when_interrupted(receiver, monkeypatch):
    port = receiver.getsockname()[1]
    import src.world.car as car_module

    def ctrl_c(_):
        raise KeyboardInterrupt  # like Ctrl+C in the middle of the probe

    monkeypatch.setattr(car_module.time, "sleep", ctrl_c)
    with pytest.raises(KeyboardInterrupt):
        probe(0x80, 0x90, 2.0, "127.0.0.1", port, stop_gap_s=0)
    assert received(receiver)[-1] == LECTURER_STOP


REAL_SOCKET = socket.socket  # kept before the tests patch socket.socket


class FlakySocket:
    """A real UDP socket whose first send fails, like a WiFi drop on car day."""

    def __init__(self, *args):
        self.real = REAL_SOCKET(*args)
        self.failed = False

    def sendto(self, data, address):
        if not self.failed:
            self.failed = True
            raise OSError("network is unreachable")
        return self.real.sendto(data, address)

    def close(self):
        self.real.close()


def test_probe_still_sends_the_other_stops_when_one_send_fails(receiver, monkeypatch):
    import src.world.car as car_module

    monkeypatch.setattr(car_module.socket, "socket", FlakySocket)
    probe(0x80, 0x90, 0.0, "127.0.0.1", receiver.getsockname()[1], stop_gap_s=0)  # 0 s: only the STOP burst
    assert received(receiver) == [LECTURER_STOP] * (STOP_REPEATS - 1)


def test_sink_close_still_sends_the_other_stops_when_one_send_fails(receiver, monkeypatch):
    import src.world.car as car_module

    monkeypatch.setattr(car_module.socket, "socket", FlakySocket)
    sink = CarCommandSink("127.0.0.1", receiver.getsockname()[1], stop_gap_s=0)
    sink.close()
    assert received(receiver) == [LECTURER_STOP] * (STOP_REPEATS - 1)


class DeadSocket(FlakySocket):
    """Every send fails, like a WiFi that is gone."""

    def sendto(self, data, address):
        raise OSError("network is unreachable")


def test_a_warning_is_printed_when_no_stop_could_be_sent(monkeypatch, capsys):
    import src.world.car as car_module

    monkeypatch.setattr(car_module.socket, "socket", DeadSocket)
    probe(0x80, 0x90, 0.0, "127.0.0.1", 9, stop_gap_s=0)
    assert "STOP NOT SENT" in capsys.readouterr().out
