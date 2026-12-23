"""Tests for src/world/loop_lag.py: the loop delay found from a race CSV and its car video."""

import csv

import cv2
import numpy as np
import pytest

from src.world import loop_lag

FPS = 25.0
LAG_S = 0.6
SECONDS = 12.0


def wheel_at(t: float) -> int:
    """Turns of different lengths, so that only one delay lines the signals up."""
    for start, end, wheel in ((2.0, 3.0, 10), (4.5, 5.0, 90), (6.0, 8.0, 15), (9.0, 9.6, 85)):
        if start <= t < end:
            return wheel
    return 46  # the car's real straight is about 45.5


def write_race(folder, lag_s: float, name: str = "r1"):
    """A CSV and a video whose picture slides the way the commands ask, `lag_s` later."""
    times = np.arange(int(SECONDS * FPS)) / FPS
    path = folder / f"{name}.csv"
    with path.open("w", newline="", encoding="utf-8") as f:
        out = csv.writer(f)
        out.writerow(("time", "frame", "wheel", "speed"))
        for i, t in enumerate(times):
            out.writerow((f"{t:.3f}", i, wheel_at(t), 30))
    noise = np.random.default_rng(1).integers(0, 255, (90, 160)).astype(np.uint8)
    texture = cv2.resize(cv2.GaussianBlur(noise, (0, 0), 2), (640, 360))
    video = cv2.VideoWriter(str(folder / f"{name}_original.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (640, 360))
    x = 0.0
    for t in times:
        # A right turn (wheel above 45.5) moves the background to the left.
        x -= 0.25 * (wheel_at(t - lag_s) - 46)
        shifted = np.roll(texture, int(round(x)), axis=1)
        video.write(cv2.cvtColor(shifted, cv2.COLOR_GRAY2BGR))
    video.release()
    return path


def test_lag_of_a_shifted_signal_is_found():
    times = np.arange(300) / FPS
    asked = np.array([1.0 if 3 <= t < 4 or 6 <= t < 6.4 else 0.0 for t in times])
    seen = np.array([1.0 if 3.5 <= t < 4.5 or 6.5 <= t < 6.9 else 0.0 for t in times])

    lag, r = loop_lag.lag_s(times, asked, seen)

    assert lag == pytest.approx(0.5, abs=0.05)
    assert r > 0.8


def test_a_race_too_short_gives_no_number():
    times = np.arange(40) / FPS

    assert loop_lag.lag_s(times, np.zeros(40), np.zeros(40)) is None


def test_the_delay_of_a_race_is_found(tmp_path):
    path = write_race(tmp_path, LAG_S)

    lag, r = loop_lag.measure(path)

    assert lag == pytest.approx(LAG_S, abs=0.08)
    assert r > 0.6


def test_main_prints_the_median(tmp_path, capsys):
    paths = [write_race(tmp_path, LAG_S, "r1"), write_race(tmp_path, LAG_S, "r2")]

    assert loop_lag.main([str(p) for p in paths]) == 0

    assert "median loop delay of 2 races" in capsys.readouterr().out


def test_missing_video_says_which_file(tmp_path):
    path = write_race(tmp_path, LAG_S)
    (tmp_path / "r1_original.mp4").unlink()

    with pytest.raises(SystemExit, match="r1_original.mp4"):
        loop_lag.main([str(path)])
