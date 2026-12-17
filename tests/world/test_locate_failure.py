"""Tests for locate_failure: where and why a real run left the road, from its original video and CSV."""

import csv

import cv2
import numpy as np
import pytest

from src.world import locate_failure as lf
from src.world.locate_failure import Row


def row(i, found=True, wheel=50, state="FOLLOW", t=None, speed=30, tight=0.0):
    return Row(index=i, t=i * 0.04 if t is None else t, state=state, line_found=found, wheel=wheel, speed=speed, tight=tight)


def test_segments_merge_neighbours_of_the_same_kind():
    rows = [row(0), row(1), row(2, wheel=0), row(3, wheel=3), row(4, found=False, state="SEARCH"), row(5, found=False, state="SEARCH")]
    got = [(s.kind, s.first, s.last) for s in lf.segments(rows)]
    assert got == [("FOLLOW", 0, 1), ("LOCK_L", 2, 3), ("LOST", 4, 5)]


def test_a_full_lock_to_the_right_is_its_own_kind():
    assert [s.kind for s in lf.segments([row(0, wheel=100), row(1, wheel=96)])] == ["LOCK_R"]


def test_a_lost_line_wins_over_the_wheel():
    # With the line lost the wheel comes from the search, not from the line: it must not count as a lock on a seen line.
    assert [s.kind for s in lf.segments([row(0, found=False, wheel=0, state="SEARCH")])] == ["LOST"]


def test_verdict_line_lost_in_the_window_is_perception():
    rows = [row(i, found=False, wheel=0, state="SEARCH") for i in range(100)]
    assert lf.verdict(rows, window_s=3.0).kind == "perception"


def test_verdict_line_seen_and_wheel_at_full_lock_is_physics():
    rows = [row(i, wheel=0) for i in range(100)]
    v = lf.verdict(rows, window_s=3.0)
    assert v.kind == "physics" and v.found == 1.0 and v.locked == 1.0


def test_verdict_line_seen_and_wheel_not_at_full_lock_is_controller():
    rows = [row(i, wheel=30) for i in range(100)]
    assert lf.verdict(rows, window_s=3.0).kind == "controller"


def test_verdict_looks_only_at_the_window_before_the_failure():
    # 5 s of a lost line, then 3 s of full lock on a seen line: the end of the run decides.
    rows = [row(i, found=False, wheel=0, state="SEARCH") for i in range(125)] + [row(125 + i, wheel=0) for i in range(75)]
    assert lf.verdict(rows, window_s=3.0).kind == "physics"
    assert lf.verdict(rows, window_s=3.0, fail_at=4.0).kind == "perception"  # a window that ends at 4 s


def test_match_with_the_csv_counts_frames_within_two_wheel_points():
    rows = [row(0, wheel=10), row(1, wheel=20), row(2, wheel=30), row(3, wheel=40)]
    assert lf.csv_match(rows, [10, 22, 35, 40]) == pytest.approx(0.75)  # 5 points apart is not a match
    assert lf.csv_match(rows, [10, 20, 30, 40]) == 1.0


def test_match_with_a_csv_of_another_length_is_compared_on_the_common_part():
    assert lf.csv_match([row(0, wheel=10), row(1, wheel=20)], [10]) == 1.0
    assert lf.csv_match([], [10]) == 0.0


def write_video(path, frames, fps=25):
    h, w = frames[0].shape[:2]
    out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
    for f in frames:
        out.write(f)
    out.release()


def test_a_video_without_a_line_is_judged_perception_and_a_picture_is_saved(tmp_path, capsys):
    video = tmp_path / "v.mp4"
    write_video(video, [np.zeros((36, 64, 3), np.uint8)] * 20)
    rc = lf.main([str(video), "--speed", "30", "--out", str(tmp_path / "pics")])
    printed = capsys.readouterr().out
    assert rc == 0 and "perception" in printed and "20 frames" in printed
    assert list((tmp_path / "pics").glob("*.png"))


def test_a_simulator_video_fills_every_field_and_reads_the_csv(tmp_path, capsys):
    import run
    from src.common import Command
    from src.world.sim.simulator import SimCommandSink, SimFrameSource, Simulator

    args = run.parse_args(["sim", "--track", "road1", "--car", "real", "--pilot", "real"])
    sim = Simulator(*run.sim_world(args))
    source, sink = SimFrameSource(sim), SimCommandSink(sim)
    images, wheels = [], []
    for _ in range(40):  # drive straight; only the replay matters here
        frame = source.latest()
        images.append(frame.image)
        wheels.append(50)
        sink.send(Command(50, 30), frame)
    video, csv_path = tmp_path / "sim.mp4", tmp_path / "sim.csv"
    write_video(video, images, fps=20)
    with csv_path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time", "frame", "wheel", "speed"])
        for i, wheel in enumerate(wheels):
            w.writerow([f"{i * 0.05:.3f}", i, wheel, 30])
    rc = lf.main([str(video), "--csv", str(csv_path), "--speed", "30", "--out", str(tmp_path / "p")])
    printed = capsys.readouterr().out
    assert rc == 0 and "40 frames" in printed
    assert "matches the live run" in printed  # the CSV was read and compared
    assert "FOLLOW" in printed or "LOST" in printed  # the segment table is there


def test_a_missing_video_is_a_clear_error(tmp_path):
    with pytest.raises(SystemExit):
        lf.main([str(tmp_path / "nope.mp4")])
