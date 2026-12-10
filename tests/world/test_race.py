"""Tests for the race loop and recorder (R33/R34, FR-11/FR-12): original + overlay video, close order of the contract."""

import cv2
import numpy as np
import pytest

from src.common import Command, CommandSink, Frame, FrameSource, Pilot, PilotOutput
from src.world.race import RaceRecorder, run_race

W, H = 160, 96  # small frames keep the tests fast


def gray_image(i: int) -> np.ndarray:
    """A plain grey frame; a different shade for each index."""
    return np.full((H, W, 3), 40 + 10 * i, dtype=np.uint8)


class ListSource(FrameSource):
    """Gives the frames of a list, then None. Logs close()."""

    def __init__(self, frames, log):
        self.frames, self.log = list(frames), log

    def latest(self):
        return self.frames.pop(0) if self.frames else None

    def close(self):
        self.log.append("source")


class LogSink(CommandSink):
    """Keeps the commands it gets and logs close(), to check the close order."""

    def __init__(self, name, log):
        self.name, self.log, self.sent = name, log, []

    def send(self, command, frame):
        self.sent.append(command)

    def close(self):
        self.log.append(self.name)


class FixedPilot(Pilot):
    """Always the same command and path; raises an error at frame `fail_at` (to test the cleanup)."""

    def __init__(self, fail_at=None):
        self.fail_at, self.resets = fail_at, 0

    def process(self, frame):
        if frame.index == self.fail_at:
            raise RuntimeError("pilot error")
        return PilotOutput(Command(60, 30), path=[(10, 90), (80, 10)], line_found=True)

    def reset(self):
        self.resets += 1


def frames(n):
    return [Frame(image=gray_image(i), index=i, timestamp=i / 20) for i in range(n)]


def count_frames(path):
    """Number of frames in a video file."""
    video = cv2.VideoCapture(str(path))
    n = int(video.get(cv2.CAP_PROP_FRAME_COUNT))
    video.release()
    return n


def first_frame(path):
    video = cv2.VideoCapture(str(path))
    ok, image = video.read()
    video.release()
    assert ok
    return image


def test_race_writes_original_and_overlay_with_one_frame_per_step(tmp_path):
    log = []
    rec = RaceRecorder(tmp_path, "r1", fps=20)
    sink = LogSink("sink", log)
    pilot = FixedPilot()
    n = run_race(ListSource(frames(5), log), pilot, [sink], rec)
    assert n == 5 and len(sink.sent) == 5 and pilot.resets == 1
    assert count_frames(rec.original_path) == 5 and count_frames(rec.overlay_path) == 5
    assert rec.original_path.name == "r1_original.mp4" and rec.overlay_path.name == "r1_overlay.mp4"


def test_skipped_frames_are_repeated_so_the_video_keeps_real_time(tmp_path):
    rec = RaceRecorder(tmp_path, "r2", fps=20)
    f = [Frame(gray_image(0), 0, 0.0), Frame(gray_image(1), 3, 0.15, skipped_timestamps=(0.05, 0.10))]
    run_race(ListSource(f, []), FixedPilot(), [], rec)
    assert count_frames(rec.original_path) == 4 and count_frames(rec.overlay_path) == 4


def test_original_is_the_camera_image_and_overlay_has_the_drawing(tmp_path):
    rec = RaceRecorder(tmp_path, "r3", fps=20)
    run_race(ListSource(frames(3), []), FixedPilot(), [], rec)
    camera = gray_image(0).astype(int)
    original = first_frame(rec.original_path).astype(int)
    overlay = first_frame(rec.overlay_path).astype(int)
    assert np.abs(original - camera).mean() < 3  # mp4 is lossy: close, not equal
    assert np.abs(overlay - camera).mean() > 3  # yellow line and text drawn


def test_sinks_close_before_the_source(tmp_path):
    log = []
    run_race(ListSource(frames(2), log), FixedPilot(), [LogSink("car", log), LogSink("csv", log)],
             RaceRecorder(tmp_path, "r4", fps=20))
    assert log == ["car", "csv", "source"]


def test_pilot_error_still_closes_everything_and_keeps_the_video(tmp_path):
    log = []
    rec = RaceRecorder(tmp_path, "r5", fps=20)
    with pytest.raises(RuntimeError):
        run_race(ListSource(frames(5), log), FixedPilot(fail_at=3), [LogSink("car", log)], rec)
    assert log == ["car", "source"]
    assert count_frames(rec.original_path) == 3  # the frames before the error are readable


def test_max_frames_stops_the_race(tmp_path):
    rec = RaceRecorder(tmp_path, "r6", fps=20)
    assert run_race(ListSource(frames(10), []), FixedPilot(), [], rec, max_frames=4) == 4
    assert count_frames(rec.original_path) == 4


class BrokenCloseSink(LogSink):
    """close() fails, like a second Ctrl+C in the middle of the STOP burst."""

    def close(self):
        self.log.append(self.name)
        raise KeyboardInterrupt


def test_a_failing_sink_close_does_not_skip_the_other_closes(tmp_path):
    log = []
    rec = RaceRecorder(tmp_path, "r7", fps=20)
    with pytest.raises(KeyboardInterrupt):
        run_race(ListSource(frames(2), log), FixedPilot(), [BrokenCloseSink("car", log), LogSink("csv", log)], rec)
    assert log == ["car", "csv", "source"]  # the CSV and the source were still closed
    assert count_frames(rec.original_path) == 2  # and the video is readable
