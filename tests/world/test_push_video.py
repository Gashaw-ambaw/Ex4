"""Tests for src/world/push_video.py: record the car camera while the car is pushed by hand, send nothing."""

import socket

import cv2
import numpy as np
import pytest

from src.common import Frame, FrameSource
from src.world.push_video import main, record


class FakeSource(FrameSource):
    """`count` frames at 25 fps; then the stream ends, or raises `error`."""

    def __init__(self, count: int, error: BaseException | None = None, skipped_at: int | None = None) -> None:
        self.count, self.error, self.skipped_at = count, error, skipped_at
        self.index = 0
        self.closed = False

    def latest(self) -> Frame | None:
        if self.index >= self.count:
            if self.error is not None:
                raise self.error
            return None
        i = self.index
        self.index += 1
        skipped = (i * 0.04 - 0.02,) if i == self.skipped_at else ()
        return Frame(np.full((48, 64, 3), i * 10 % 255, np.uint8), i, i * 0.04, skipped)

    def close(self) -> None:
        self.closed = True


def video_frames(path) -> int:
    cap = cv2.VideoCapture(str(path))
    n = 0
    while cap.read()[0]:
        n += 1
    cap.release()
    return n


def csv_rows(path) -> list[str]:
    return path.read_text().strip().splitlines()


def test_one_csv_row_per_video_frame(tmp_path):
    source = FakeSource(6, skipped_at=3)  # one frame was dropped by the camera thread before frame 3
    written = record(source, tmp_path, "push", seconds=60)
    assert written == 7  # 6 frames + 1 copy for the skipped one, so the video keeps real time
    rows = csv_rows(tmp_path / "push.csv")
    assert rows[0] == "time,frame" and len(rows) - 1 == 7
    assert video_frames(tmp_path / "push_original.mp4") == 7
    assert source.closed


def test_recording_stops_after_the_given_seconds(tmp_path):
    assert record(FakeSource(100), tmp_path, "push", seconds=0.2) == 6  # frames at 0.00 .. 0.20 s


def test_file_is_playable_when_stream_ends_early(tmp_path):
    record(FakeSource(3), tmp_path, "push", seconds=60)
    assert video_frames(tmp_path / "push_original.mp4") == 3


def test_ctrl_c_closes_the_file(tmp_path):
    source = FakeSource(4, error=KeyboardInterrupt())
    assert record(source, tmp_path, "push", seconds=60) == 4
    assert video_frames(tmp_path / "push_original.mp4") == 4
    assert source.closed


def test_no_udp_socket_is_opened(tmp_path, monkeypatch):
    def refuse(*args, **kwargs):
        raise AssertionError("the recorder must never talk to the car's control port")

    monkeypatch.setattr(socket, "socket", refuse)
    record(FakeSource(3), tmp_path, "push", seconds=60)


def test_no_frame_at_all_is_an_error(tmp_path):
    with pytest.raises(SystemExit):
        record(FakeSource(0), tmp_path, "push", seconds=60)


def test_an_existing_recording_is_not_overwritten(tmp_path):
    record(FakeSource(5), tmp_path, "push", seconds=60)
    with pytest.raises(SystemExit):
        record(FakeSource(3), tmp_path, "push", seconds=60)
    assert len(csv_rows(tmp_path / "push.csv")) - 1 == 5


def test_seconds_count_from_the_first_frame(tmp_path):
    source = FakeSource(10)
    source.index, source.count = 100, 110  # the stream needed 4 s to start
    assert record(source, tmp_path, "late", seconds=0.2) == 6


def test_a_camera_that_cannot_be_opened_is_a_message_not_a_stack_trace(tmp_path):
    with pytest.raises(SystemExit) as error:
        main(["--video", str(tmp_path / "no.mp4"), "--out", str(tmp_path)])
    assert "cannot open" in str(error.value)
