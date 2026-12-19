"""Tests for the car-day stream delay tool: the picture it shows and saves, and the delay worked out from the numbers read off it."""

import csv
import time

import numpy as np
import pytest

from src.common import Frame
from src.world import stream_latency as sl


class FakeSource:
    """Gives a grey frame every 5 ms until closed (like a camera); the real source blocks the same way."""

    def __init__(self):
        self.closed = False

    def latest(self):
        time.sleep(0.005)
        return None if self.closed else Frame(np.full((72, 128, 3), 90, np.uint8), 0, 0.0)

    def close(self):
        self.closed = True


def test_canvas_has_the_live_counter_on_the_left_and_the_camera_on_the_right():
    camera = np.full((72, 128, 3), 200, np.uint8)
    blank = sl.make_canvas(1234, None)
    shown = sl.make_canvas(1234, camera)
    assert shown.shape == blank.shape == (sl.CANVAS_H, sl.CANVAS_W, 3)
    half = sl.CANVAS_W // 2
    assert np.array_equal(shown[:, :half], blank[:, :half])  # the counter does not depend on the camera
    assert shown[:, half:].mean() > blank[:, half:].mean()
    assert not np.array_equal(sl.make_canvas(1234, None), sl.make_canvas(1235, None))  # the counter changes with the time


def test_run_saves_the_shots_and_a_csv_to_fill_in(tmp_path):
    source = FakeSource()
    path = sl.run(source, tmp_path, shots=3, every_s=0.03)
    assert source.closed
    assert sorted(f.name for f in tmp_path.glob("shot_*.png")) == ["shot_01.png", "shot_02.png", "shot_03.png"]
    rows = list(csv.DictReader(path.open()))
    assert [r["shot"] for r in rows] == ["1", "2", "3"] and all(r["seen_ms"] == "" for r in rows)
    live = [int(r["live_ms"]) for r in rows]
    assert live == sorted(live) and live[1] - live[0] >= 25  # about every_s apart


def test_the_window_can_stop_the_run(tmp_path):
    shown = []
    sl.run(FakeSource(), tmp_path, shots=50, every_s=0.01, show=lambda canvas: shown.append(canvas) or len(shown) >= 5)
    assert len(shown) == 5  # the show function said "stop" (the q key) at the fifth picture


def write_csv(path, rows):
    path.write_text("shot,live_ms,seen_ms\n" + "".join(f"{i},{live},{seen}\n" for i, (live, seen) in enumerate(rows, 1)))
    return path


def test_report_is_the_median_of_the_filled_rows(tmp_path):
    result = sl.report(write_csv(tmp_path / "s.csv", [(2000, 1500), (3000, 2400), (4000, ""), (5000, 4300)]))
    assert result == {"n": 3, "median_ms": 600, "min_ms": 500, "max_ms": 700}


def test_report_handles_the_counter_wrapping_and_empty_files(tmp_path):
    assert sl.report(write_csv(tmp_path / "w.csv", [(100, 99700)]))["median_ms"] == 400  # the counter shows 5 digits and starts again
    with pytest.raises(ValueError, match="seen_ms"):
        sl.report(write_csv(tmp_path / "e.csv", [(2000, "")]))


def test_the_text_says_what_the_number_is_not(tmp_path, capsys):
    path = write_csv(tmp_path / "s.csv", [(2000, 1500)])
    assert sl.main(["--report", str(path)]) == 0
    out = capsys.readouterr().out
    assert "500" in out and "upper limit" in out and "not the motor alone" in out.lower()


class DeadSource:
    """A wrong address: the camera never gives a frame (latest() returns None at once, like a closed stream)."""

    def __init__(self):
        self.closed = False

    def latest(self):
        return None

    def close(self):
        self.closed = True


def test_a_stream_that_never_gives_a_frame_ends_with_a_clear_message_not_a_hang(tmp_path):
    source = DeadSource()
    started = time.monotonic()
    with pytest.raises(RuntimeError, match="no camera frame"):
        sl.run(source, tmp_path, shots=3, every_s=0.03, first_frame_timeout_s=0.3)
    assert time.monotonic() - started < 2.0 and source.closed
