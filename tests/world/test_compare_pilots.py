"""Tests for src/world/compare_pilots.py: the same video through several pilots, with a table and a side by side video."""

import cv2
import numpy as np
import pytest

from src.common import Command, Pilot, PilotOutput
from src.world.compare_pilots import compare, main, side_ok


class Spy(Pilot):
    def __init__(self, wheel: int = 50) -> None:
        self.wheel, self.seen = wheel, []

    def process(self, frame):
        self.seen.append((frame.index, round(frame.timestamp, 3)))
        h, w = frame.image.shape[:2]
        return PilotOutput(Command(self.wheel, 30), ((w // 2, h - 5), (w // 2, h // 2)), True)

    def reset(self):
        self.seen = []


def write_video(path, frames: int = 30):
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), 25.0, (320, 180))
    for i in range(frames):
        writer.write(np.full((180, 320, 3), i * 5 % 255, np.uint8))
    writer.release()


def test_all_variants_get_the_same_frames(tmp_path):
    video = tmp_path / "v_original.mp4"
    write_video(video)
    pilots = {"a": Spy(), "b": Spy(), "c": Spy()}
    rows = compare(video, pilots, tmp_path, until=0.8)
    assert pilots["a"].seen == pilots["b"].seen == pilots["c"].seen
    assert len(pilots["a"].seen) == 21  # frames at 0.00 .. 0.80 s
    assert [r["pilot"] for r in rows] == ["a", "b", "c"]
    assert rows[0]["found"] == 1.0 and rows[0]["jumps"] == 0
    assert (tmp_path / "v_side.mp4").is_file() and (tmp_path / "v_frames_1.jpg").is_file()


def test_times_come_from_the_csv_next_to_the_video(tmp_path):
    write_video(tmp_path / "v_original.mp4", 3)
    (tmp_path / "v.csv").write_text("time,frame\n0.000,0\n0.100,1\n0.300,2\n")
    pilot = Spy()
    compare(tmp_path / "v_original.mp4", {"a": pilot}, tmp_path)
    assert pilot.seen == [(0, 0.0), (1, 0.1), (2, 0.3)]


def test_side_ok_on_a_synthetic_turn():
    times = np.arange(100) * 0.04
    shifts = np.full(100, -4.0)  # the room moves left: the car turns right
    assert side_ok([70] * 100, shifts, times) == 1.0
    assert side_ok([20] * 100, shifts, times) == 0.0
    assert side_ok([70] * 100, np.zeros(100), times) is None  # nothing turns: no number


def test_missing_video_is_an_error(tmp_path):
    with pytest.raises(SystemExit):
        main([str(tmp_path / "no_such.mp4"), "--out", str(tmp_path)])


def test_until_before_the_first_frame_is_an_error(tmp_path):
    write_video(tmp_path / "v_original.mp4", 3)
    (tmp_path / "v.csv").write_text("time,frame\n3.000,0\n3.100,1\n3.200,2\n")
    with pytest.raises(SystemExit):
        compare(tmp_path / "v_original.mp4", {"a": Spy()}, tmp_path, until=1.0)
