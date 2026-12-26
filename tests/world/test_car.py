"""Tests for the real-car adapter (src/world/car.py): the lecturer's packet, % -> byte values, the UDP sink, the camera source."""

import socket
import threading
import time

import cv2
import numpy as np
import pytest

from src.common import STOP, Command, Frame
from src.world import car
from src.world.car import (
    CAR_CAMERA_PITCH_DEG,
    PROBE_THROTTLE_MAX,
    STOP_REPEATS,
    THROTTLE_MAX,
    THROTTLE_MIN_MOVE,
    CarCommandSink,
    FIRST_FRAME_TIMEOUT_S,
    FRAME_TIMEOUT_S,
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


def test_full_speed_straight_packet_carries_the_throttle_max():
    assert build_packet(50, 100, throttle_max=0xA0) == packet_from_bytes(0x80, 0xA0)


def test_car_constants_are_the_values_measured_on_car_day():
    # MEASURED by A on the car, 2026-12-09.
    assert (THROTTLE_MIN_MOVE, THROTTLE_MAX, PROBE_THROTTLE_MAX) == (0x8E, 0x96, 0xC0)
    assert CAR_CAMERA_PITCH_DEG == -2.3


def test_speed_100_gives_the_throttle_max_asked_for():
    # run.py race --throttle-max changes the top speed on the field without a code change.
    assert speed_to_byte(100, throttle_max=0xA0) == 0xA0
    assert speed_to_byte(1, throttle_max=0xA0) == THROTTLE_MIN_MOVE
    assert speed_to_byte(0, throttle_max=0xA0) == 0x80


def test_checksum_is_xor_of_steering_throttle_and_byte_11():
    p = build_packet(0, 100)
    assert p[9] == 0x30 and p[10] == THROTTLE_MAX
    assert p[14] == p[9] ^ p[10] ^ p[11]


def test_wheel_maps_0_50_100_to_full_left_straight_full_right():
    assert (wheel_to_byte(0), wheel_to_byte(50), wheel_to_byte(100)) == (0x30, 0x80, 0xC0)


def test_each_side_of_the_wheel_is_linear_to_its_own_full_lock():
    assert (wheel_to_byte(25), wheel_to_byte(75)) == (0x58, 0xA0)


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
    assert received(receiver) == [build_packet(50, 100), build_packet(0, 0)]
    sink.close()


def test_sink_uses_its_throttle_max_at_full_speed(receiver):
    sink = CarCommandSink("127.0.0.1", receiver.getsockname()[1], stop_gap_s=0, throttle_max=0xA0)
    sink.send(Command(50, 100), FRAME)
    assert received(receiver) == [packet_from_bytes(0x80, 0xA0)]
    sink.close()


@pytest.mark.parametrize("bad", [0x70, 0x80, THROTTLE_MIN_MOVE - 1, PROBE_THROTTLE_MAX + 1, 0x100])
def test_sink_rejects_a_throttle_max_outside_the_safe_range(bad):
    # Below the smallest moving byte a faster command would give a smaller byte (or reverse); above the tested top is unknown.
    with pytest.raises(ValueError):
        CarCommandSink("127.0.0.1", 9, throttle_max=bad)


@pytest.mark.parametrize("edge", [THROTTLE_MIN_MOVE, PROBE_THROTTLE_MAX])
def test_sink_accepts_the_edges_of_the_safe_range(edge):
    CarCommandSink("127.0.0.1", 9, throttle_max=edge).sock.close()


def test_sink_close_sends_stop_several_times_then_nothing(receiver):
    sink = CarCommandSink("127.0.0.1", receiver.getsockname()[1], stop_gap_s=0)
    sink.close()
    assert received(receiver) == [LECTURER_STOP] * STOP_REPEATS
    sink.close()  # a second close is safe and sends nothing
    sink.send(Command(50, 100), FRAME)  # after close, commands are ignored
    assert received(receiver) == []


class FakeCapture:
    """Stands in for cv2.VideoCapture: n frames, `delay` s each, then end of stream (or blocks if `hang`)."""

    def __init__(self, n, delay=0.0, hang=False, fps=0.0):
        self.n, self.delay, self.hang, self.i, self.fps = n, delay, hang, 0, fps
        self.calls = []
        self.released = threading.Event()

    def get(self, prop):
        self.calls.append("get")
        return self.fps  # only CAP_PROP_FPS is asked for

    def read(self):
        self.calls.append("read")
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
    capture.released.set()  # the reader is still stuck here, so close() left the capture alone: free the test's thread


def test_default_timeouts_are_the_estimates_of_the_plan():
    # 1.0 s mid-race (essai7: a WiFi jump stopped a good run at 0.3 s); 5 s for the first frame (RTSP start).
    assert FRAME_TIMEOUT_S == 1.0 and FIRST_FRAME_TIMEOUT_S == 5.0


def test_source_stops_when_a_frame_is_late_mid_race():
    source = CarFrameSource(capture=FakeCapture(2, delay=0.6), timeout_s=0.3, first_frame_timeout_s=2.0)
    assert source.latest().index == 0  # the first frame may take longer than timeout_s
    assert source.stop_reason is None  # still running
    start = time.monotonic()
    assert source.latest() is None  # the second frame needs 0.6 s, the wait is only 0.3 s
    assert time.monotonic() - start < 0.55
    assert source.stop_reason == "no new frame for 0.3 s"
    source.close()


def test_first_frame_gets_the_long_timeout():
    source = CarFrameSource(capture=FakeCapture(1, delay=0.6), timeout_s=0.3, first_frame_timeout_s=2.0)
    assert source.latest().index == 0  # 0.6 s is more than timeout_s but less than first_frame_timeout_s
    source.close()


def test_no_first_frame_gives_up_after_the_first_frame_timeout():
    capture = FakeCapture(0, hang=True)
    source = CarFrameSource(capture=capture, timeout_s=5.0, first_frame_timeout_s=0.3)
    start = time.monotonic()
    assert source.latest() is None
    assert time.monotonic() - start < 1.0
    assert "first frame" in source.stop_reason
    source.close()


def test_stop_reason_is_end_of_stream_when_the_stream_ends():
    source = CarFrameSource(capture=FakeCapture(2), timeout_s=1.0)
    drain(source)
    assert source.stop_reason == "end of stream"
    source.close()


def test_race_sends_stop_when_the_stream_hangs(receiver, tmp_path):
    from src.common import Pilot, PilotOutput
    from src.world.race import RaceRecorder, run_race

    class SteadyPilot(Pilot):
        def process(self, frame):
            return PilotOutput(Command(50, 30), path=[], line_found=True)

        def reset(self):
            pass

    source = CarFrameSource(capture=FakeCapture(3, delay=0.01, hang=True), timeout_s=0.3, first_frame_timeout_s=2.0)
    sink = CarCommandSink("127.0.0.1", receiver.getsockname()[1], stop_gap_s=0)
    start = time.monotonic()
    count = run_race(source, SteadyPilot(), [sink], RaceRecorder(tmp_path, "hang", fps=25.0))
    assert count >= 1 and time.monotonic() - start < 1.5  # ends by itself, no Ctrl+C (D7: a slow pilot may skip frames)
    assert source.stop_reason == "no new frame for 0.3 s"
    packets = received(receiver)
    assert packets[-STOP_REPEATS:] == [LECTURER_STOP] * STOP_REPEATS  # the STOP burst comes last


def test_paced_source_reads_a_file_in_real_time_like_a_camera():
    # A video file is read much faster than a camera sends; pace_fps makes it real time (dry run without the car).
    source = CarFrameSource(capture=FakeCapture(6), timeout_s=1.0, pace_fps=50)
    start = time.monotonic()
    frames = drain(source)
    source.close()
    assert time.monotonic() - start >= 5 / 50  # 6 frames at 50 fps take at least 0.1 s
    assert [f.index for f in frames] == [0, 1, 2, 3, 4, 5]  # a fast pilot keeps up: nothing skipped


@pytest.mark.parametrize("stream_fps, expected", [
    (30.0, 30.0),  # the stream says its rate: use it
    (0.0, 25.0),  # unknown (OpenCV gives 0): fallback 25
    (float("nan"), 25.0),
    (1000.0, 25.0),  # not a camera rate: fallback 25
    (-5.0, 25.0),
    (None, 25.0),  # a capture that gives no number
])
def test_source_fps_comes_from_the_stream_with_fallback_25(stream_fps, expected):
    source = CarFrameSource(capture=FakeCapture(0, fps=stream_fps), timeout_s=0.2)
    assert source.fps == expected
    source.close()


def test_source_reads_the_fps_before_the_reader_thread_starts():
    # OpenCV captures are not thread-safe: get() must not run while the thread is inside read().
    capture = FakeCapture(3, fps=30.0)
    source = CarFrameSource(capture=capture, timeout_s=1.0)
    drain(source)
    source.close()
    assert capture.calls[0] == "get" and capture.calls.count("get") == 1


def test_source_that_cannot_open_raises():
    with pytest.raises(ConnectionError):
        CarFrameSource(url="no_such_video.mp4", timeout_s=0.2)


# --- Opening the stream: FFmpeg with DECODE_THREADS decoder threads, else OpenCV's plain open ---


class OpenableCapture(FakeCapture):
    """A FakeCapture with the calls CarFrameSource makes on a capture it opened itself. No frames: the reader ends at once."""

    def __init__(self, opened, threads):
        super().__init__(0, fps=25.0)
        self.opened, self.threads = opened, threads

    def isOpened(self):
        return self.opened

    def set(self, prop, value):
        return False  # what the FFMPEG backend answers for CAP_PROP_BUFFERSIZE

    def get(self, prop):
        self.calls.append("get")
        return self.threads if prop == cv2.CAP_PROP_N_THREADS else self.fps


class OpenerSpy:
    """Stands in for cv2.VideoCapture(...): records the arguments of each call; call k gives a capture opened if opens[k]."""

    def __init__(self, opens, threads=2.0):
        self.opens, self.threads, self.calls = opens, threads, []

    def __call__(self, *args):
        self.calls.append(args)
        return OpenableCapture(self.opens[len(self.calls) - 1], self.threads)


FFMPEG_2_THREADS = ("rtsp://car", cv2.CAP_FFMPEG, [cv2.CAP_PROP_N_THREADS, 2])  # the first open CarFrameSource tries


def test_source_opens_the_stream_with_ffmpeg_and_2_decoder_threads(monkeypatch):
    # MEASURED 2026-12-22 (local live stream): OpenCV's default 12 threads gave about 0.5 s delay, 2 threads about 0.1 s.
    opener = OpenerSpy([True])
    monkeypatch.setattr(car.cv2, "VideoCapture", opener)
    source = CarFrameSource(url="rtsp://car", timeout_s=0.2)
    source.close()
    assert car.DECODE_THREADS == 2
    assert opener.calls == [FFMPEG_2_THREADS]
    assert source.decode_threads == 2  # the count OpenCV reports, so run.py can print it


def test_source_opens_the_stream_with_the_decoder_threads_it_is_given(monkeypatch):
    # For the A/B test on the car (run.py race --decode-threads); the default above stays 2.
    opener = OpenerSpy([True], threads=1.0)
    monkeypatch.setattr(car.cv2, "VideoCapture", opener)
    source = CarFrameSource(url="rtsp://car", timeout_s=0.2, decode_threads=1)
    source.close()
    assert opener.calls == [("rtsp://car", cv2.CAP_FFMPEG, [cv2.CAP_PROP_N_THREADS, 1])]
    assert source.decode_threads == 1


def test_source_falls_back_to_the_plain_open_when_the_ffmpeg_open_fails(monkeypatch):
    # Another backend, or an OpenCV that refuses the thread parameter: the stream must still open.
    opener = OpenerSpy([False, True], threads=0.0)
    monkeypatch.setattr(car.cv2, "VideoCapture", opener)
    source = CarFrameSource(url="rtsp://car", timeout_s=0.2)
    source.close()
    assert opener.calls == [FFMPEG_2_THREADS, ("rtsp://car",)]
    assert source.decode_threads is None  # 0 = this backend does not report a thread count


def test_source_raises_when_neither_open_works(monkeypatch):
    opener = OpenerSpy([False, False])
    monkeypatch.setattr(car.cv2, "VideoCapture", opener)
    with pytest.raises(ConnectionError):
        CarFrameSource(url="rtsp://car", timeout_s=0.2)
    assert opener.calls == [FFMPEG_2_THREADS, ("rtsp://car",)]


@pytest.mark.parametrize("error", [TypeError, AttributeError, cv2.error])
def test_source_falls_back_to_the_plain_open_when_the_ffmpeg_open_raises(monkeypatch, error):
    # An older OpenCV may raise on the parameter list instead of giving a closed capture: the race must still start.
    opener = OpenerSpy([None, True], threads=0.0)  # entry 0 is never used: that call raises below

    def old_opencv(*args):
        if len(args) == 3:
            opener.calls.append(args)
            raise error("this OpenCV takes no parameter list")
        return opener(*args)

    monkeypatch.setattr(car.cv2, "VideoCapture", old_opencv)
    source = CarFrameSource(url="rtsp://car", timeout_s=0.2)
    source.close()
    assert opener.calls == [FFMPEG_2_THREADS, ("rtsp://car",)]


def test_source_opens_on_an_opencv_without_the_thread_property(monkeypatch):
    # An OpenCV older than CAP_PROP_N_THREADS raises AttributeError wherever the name is used: in the open and in the count.
    monkeypatch.delattr(car.cv2, "CAP_PROP_N_THREADS")
    calls = []

    def old_opencv(*args):
        calls.append(args)
        capture = FakeCapture(0, fps=25.0)
        capture.isOpened = lambda: True
        capture.set = lambda prop, value: False
        return capture

    monkeypatch.setattr(car.cv2, "VideoCapture", old_opencv)
    source = CarFrameSource(url="rtsp://car", timeout_s=0.2)
    source.close()
    assert calls == [("rtsp://car",)]  # the open with the thread parameter cannot even be written
    assert source.decode_threads is None


def test_a_capture_given_by_the_caller_has_no_decode_thread_count():
    source = CarFrameSource(capture=FakeCapture(0), timeout_s=0.2)
    source.close()
    assert source.decode_threads is None  # the caller opened it, CarFrameSource does not ask it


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

    def fileno(self):
        return -1  # asked only after close()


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


def test_a_failed_send_does_not_end_the_race(monkeypatch, capsys):
    # A short WiFi drop must not crash the race; D41's frame timeout ends it if the WiFi is really gone.
    import src.world.car as car_module

    monkeypatch.setattr(car_module.socket, "socket", DeadSocket)
    sink = CarCommandSink("127.0.0.1", 9, stop_gap_s=0)
    sink.send(Command(50, 100), FRAME)
    sink.send(Command(0, 0), FRAME)
    assert sink.send_errors == 2
    assert capsys.readouterr().out.count("command not sent") == 1  # warned once, not for every frame
    sink.close()  # the STOP burst still runs and says that nothing got out
    assert "STOP NOT SENT" in capsys.readouterr().out


def test_stop_burst_survives_a_second_ctrl_c_and_still_raises_it(receiver, monkeypatch):
    import src.world.car as car_module

    calls = []

    def sleep(_):
        calls.append(1)
        if len(calls) == 2:
            raise KeyboardInterrupt  # the user presses Ctrl+C again in the middle of the burst

    monkeypatch.setattr(car_module.time, "sleep", sleep)
    sink = CarCommandSink("127.0.0.1", receiver.getsockname()[1])
    with pytest.raises(KeyboardInterrupt):
        sink.close()
    assert received(receiver) == [LECTURER_STOP] * STOP_REPEATS  # the car still got every STOP


def test_stop_burst_survives_an_error_that_is_not_oserror(receiver, monkeypatch):
    import src.world.car as car_module

    class OddSocket(FlakySocket):
        def sendto(self, data, address):
            if not self.failed:
                self.failed = True
                raise OverflowError("port out of range")  # what a bad port gives
            return self.real.sendto(data, address)

    monkeypatch.setattr(car_module.socket, "socket", OddSocket)
    CarCommandSink("127.0.0.1", receiver.getsockname()[1], stop_gap_s=0).close()
    assert received(receiver) == [LECTURER_STOP] * (STOP_REPEATS - 1)


def test_paced_true_uses_the_fps_of_the_stream():
    source = CarFrameSource(capture=FakeCapture(0, fps=50.0), timeout_s=0.2, pace_fps=True)
    assert source.pace_fps == 50.0
    source.close()


class BusyCapture(FakeCapture):
    """A real capture does not wake read() on release(): it notes a release that happens during a read."""

    def __init__(self, read_s):
        super().__init__(10_000, delay=read_s)
        self.reading = False
        self.released_while_reading = False

    def read(self):
        self.reading = True
        result = super().read()
        self.reading = False
        return result

    def release(self):
        self.released_while_reading = self.reading
        super().release()


def test_close_waits_for_the_reader_before_releasing_the_capture():
    capture = BusyCapture(read_s=0.2)
    source = CarFrameSource(capture=capture)
    source.latest()  # the reader thread is now inside the next read()
    source.close()
    assert capture.released.is_set() and not capture.released_while_reading


def test_close_does_not_release_a_capture_that_is_stuck_in_read(monkeypatch):
    import src.world.car as car_module

    monkeypatch.setattr(car_module, "CLOSE_JOIN_S", 0.1)
    capture = FakeCapture(1, hang=True)
    source = CarFrameSource(capture=capture, timeout_s=0.1)
    source.latest()
    start = time.monotonic()
    source.close()
    assert time.monotonic() - start < 1.0  # close() never hangs
    assert not capture.released.is_set()  # not safe while the other thread is inside it
    capture.released.set()  # let the test's thread end


def test_a_close_interrupted_before_the_stop_can_be_repeated(receiver, monkeypatch):
    import src.world.car as car_module

    def ctrl_c(*_):
        raise KeyboardInterrupt

    sink = CarCommandSink("127.0.0.1", receiver.getsockname()[1], stop_gap_s=0)
    with monkeypatch.context() as m:
        m.setattr(car_module, "send_stop_burst", ctrl_c)  # Ctrl+C before any STOP left
        with pytest.raises(KeyboardInterrupt):
            sink.close()
    sink.close()
    assert received(receiver) == [LECTURER_STOP] * STOP_REPEATS


def test_no_false_warning_after_a_fully_sent_burst_that_was_interrupted(receiver, monkeypatch, capsys):
    import src.world.car as car_module

    def ctrl_c(_):
        raise KeyboardInterrupt

    sink = CarCommandSink("127.0.0.1", receiver.getsockname()[1], stop_gap_s=0.01)
    with monkeypatch.context() as m:
        m.setattr(car_module.time, "sleep", ctrl_c)  # Ctrl+C between the STOPs
        with pytest.raises(KeyboardInterrupt):
            sink.close()
    sink.close()
    assert "STOP NOT SENT" not in capsys.readouterr().out


# --- FFmpeg options: only reported, never set from Python (this OpenCV build ignores that, see OPTIONS_ENV in car.py) ---


def test_options_note_says_what_is_in_effect_and_warns_without_a_transport():
    assert "none" in car.ffmpeg_options_note({})
    good = car.ffmpeg_options_note({car.OPTIONS_ENV: "rtsp_transport;tcp|fflags;nobuffer"})
    assert "rtsp_transport;tcp|fflags;nobuffer" in good and "WARNING" not in good
    bad = car.ffmpeg_options_note({car.OPTIONS_ENV: "fflags;nobuffer"})
    assert "fflags;nobuffer" in bad and "WARNING" in bad  # OpenCV may stop using TCP once the variable is set


class NamedCapture(FakeCapture):
    """A FakeCapture that says which backend it is, like the FFMPEG backend does."""

    def getBackendName(self):
        return "FFMPEG"


def test_car_frame_source_knows_its_backend():
    assert CarFrameSource(capture=NamedCapture(0), timeout_s=0.2).backend == "FFMPEG"
    assert CarFrameSource(capture=FakeCapture(0), timeout_s=0.2).backend == "unknown"  # a fake without getBackendName
