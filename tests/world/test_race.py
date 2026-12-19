"""Tests for the race loop and recorder (R33/R34, FR-11/FR-12): original + overlay video, close order of the contract."""

import threading
import time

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


# --- Background writing: one thread and one queue for each video file (plan of 2026-12-19) ---


def fake_writers(monkeypatch, delay=0.0, fail_original_at=None, original_opens=True):
    """Replace cv2.VideoWriter by a fake that counts frames, can be slow, and can fail. Returns {"original": w, "overlay": w}.
    original_opens=False: the original file cannot be opened (locked by a player, or no codec)."""
    made = {}

    class FakeWriter:
        def __init__(self, path, fourcc, fps, size):
            self.name = "original" if "_original" in str(path) else "overlay"
            self.frames, self.released = 0, False
            self.opened = original_opens or self.name != "original"
            self.path = str(path)
            made[self.name] = self

        def isOpened(self):
            return self.opened

        def write(self, image):
            if delay:
                time.sleep(delay)
            if self.name == "original" and self.frames == fail_original_at:
                raise OSError("disk full")
            self.frames += 1

        def release(self):
            self.released = True

    monkeypatch.setattr(cv2, "VideoWriter", FakeWriter)
    return made


def line_output(found=True):
    return PilotOutput(Command(60, 30), path=[(10, 90), (80, 10)] if found else [], line_found=found)


def test_a_failing_writer_does_not_block_the_loop_and_close_raises_after_both_files_are_closed(tmp_path, monkeypatch):
    made = fake_writers(monkeypatch, fail_original_at=2)
    rec = RaceRecorder(tmp_path, "w1", fps=20, queue_size=2)  # tiny queue: a loop that waited for the dead writer would hang here
    with pytest.raises(OSError, match="disk full"):
        run_race(ListSource(frames(20), []), FixedPilot(), [], rec)
    assert made["original"].frames == 2 and made["original"].released  # the file that failed is still closed
    assert made["overlay"].frames == 20 and made["overlay"].released  # the other video got every frame


def test_a_video_file_that_cannot_be_opened_is_an_error_with_its_path_not_a_silent_success(tmp_path, monkeypatch):
    made = fake_writers(monkeypatch, original_opens=False)
    rec = RaceRecorder(tmp_path, "w3", fps=20, queue_size=2)
    with pytest.raises(OSError, match="w3_original.mp4"):  # a locked file (player open on Windows) or a missing codec
        run_race(ListSource(frames(12), []), FixedPilot(), [], rec)  # and the loop does not hang on the dead file (tiny queue)
    assert made["original"].frames == 0 and made["original"].released
    assert made["overlay"].frames == 12 and made["overlay"].released  # the other video is complete
    assert rec.stats()["written"] == 0  # the summary line shows the failed file, not "written 12"


def test_a_full_queue_makes_the_loop_wait_and_no_frame_is_lost(tmp_path, monkeypatch):
    made = fake_writers(monkeypatch, delay=0.01)
    rec = RaceRecorder(tmp_path, "w2", fps=20, queue_size=1)
    run_race(ListSource(frames(12), []), FixedPilot(), [], rec)
    assert made["original"].frames == 12 and made["overlay"].frames == 12  # D4: one video frame for each CSV row
    stats = rec.stats()
    assert stats["wait_total_s"] > 0.02 and 0 < stats["wait_max_s"] <= stats["wait_total_s"]
    assert stats["peak_original"] == 1 and stats["peak_overlay"] == 1


def test_stats_count_processed_skipped_and_written_frames(tmp_path):
    rec = RaceRecorder(tmp_path, "s1", fps=20)
    f = [Frame(gray_image(0), 0, 0.0), Frame(gray_image(1), 3, 0.15, skipped_timestamps=(0.05, 0.10)), Frame(gray_image(2), 4, 0.2)]
    run_race(ListSource(f, []), FixedPilot(), [], rec)
    stats = rec.stats()
    assert (stats["processed"], stats["skipped"], stats["written"]) == (3, 2, 5)
    assert stats["wait_total_s"] == 0  # nothing waited: the queue never filled
    line = rec.summary_line()
    assert "processed 3" in line and "skipped 2" in line and "written 5" in line


def test_loop_gaps_and_effective_rate_come_from_the_write_times(tmp_path):
    times = iter([10.0, 10.1, 10.2])  # a fake clock: one value for each write()
    rec = RaceRecorder(tmp_path, "s2", fps=20, clock=lambda: next(times))
    f = [Frame(gray_image(0), 0, 0.0), Frame(gray_image(1), 3, 0.15, skipped_timestamps=(0.05, 0.10)), Frame(gray_image(2), 4, 0.2)]
    for frame in f:
        rec.write(frame, line_output())
    rec.close()
    stats = rec.stats()
    assert stats["loop_median_s"] == pytest.approx(0.1) and stats["loop_max_s"] == pytest.approx(0.1)
    # 5 video frames, the first one came before the first write time: 4 frames in 0.2 s
    assert stats["effective_fps"] == pytest.approx(20.0)


def test_stats_and_summary_are_safe_with_no_frame_and_with_one_frame(tmp_path):
    empty = RaceRecorder(tmp_path, "s3", fps=20)
    empty.close()
    assert empty.stats()["processed"] == 0 and "no frame" in empty.summary_line()
    one = RaceRecorder(tmp_path, "s4", fps=20)
    one.write(frames(1)[0], line_output())
    one.close()
    assert one.stats()["effective_fps"] == 0  # one write time: no division by zero
    assert "processed 1" in one.summary_line()


@pytest.mark.parametrize("found", [True, False])
def test_the_overlay_never_changes_the_camera_image(tmp_path, found):
    # The original video gets the very same array that the overlay was drawn from: it must stay untouched.
    image = gray_image(1)
    before = image.copy()
    rec = RaceRecorder(tmp_path, "c1", fps=20)
    rec.write(Frame(image, 0, 0.0), line_output(found))
    rec.close()
    assert np.array_equal(image, before)


def test_close_twice_and_write_after_close_are_safe_and_the_threads_end(tmp_path):
    RaceRecorder(tmp_path, "t0", fps=20).close()  # never got a frame: nothing to close
    rec = RaceRecorder(tmp_path, "t1", fps=20)
    rec.write(frames(1)[0], line_output())
    rec.close()
    rec.close()
    rec.write(frames(1)[0], line_output())  # ignored on purpose, like the CSV sink: logging must not stop a race
    assert count_frames(rec.original_path) == 1 and count_frames(rec.overlay_path) == 1
    assert not [t for t in threading.enumerate() if t.name.startswith("race-writer")]
