"""Race CSV sink (FR-13, D4, D22): header, rows, skipped frames, close, and one row per original frame."""

from __future__ import annotations

import csv
from pathlib import Path

import cv2
import numpy as np

from src.common import STOP, Command, Frame, FrameSource, Pilot, PilotOutput
from src.pilot.race_csv import HEADER, CsvCommandSink

IMG = np.zeros((48, 64, 3), np.uint8)


def frame(index: int, t: float, skipped: tuple[float, ...] = ()) -> Frame:
    return Frame(image=IMG, index=index, timestamp=t, skipped_timestamps=skipped)


def read(path: Path) -> list[list[str]]:
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.reader(f))


def test_header_only_and_folder_created(tmp_path):
    sink = CsvCommandSink(tmp_path / "races", "2026-12-08_test")
    sink.close()
    assert sink.path == tmp_path / "races" / "2026-12-08_test.csv"
    assert read(sink.path) == [list(HEADER)]
    assert HEADER == ("time", "frame", "wheel", "speed")


def test_simple_rows(tmp_path):
    sink = CsvCommandSink(tmp_path, "r")
    sink.send(Command(50, 20), frame(0, 0.0))
    sink.send(Command(61, 18), frame(1, 0.05))
    sink.send(Command(40, 0), frame(2, 0.1004))
    sink.close()
    assert read(sink.path)[1:] == [["0.000", "0", "50", "20"], ["0.050", "1", "61", "18"], ["0.100", "2", "40", "0"]]
    assert sink.rows == 3


def test_skipped_frames_repeat_command_in_force(tmp_path):
    sink = CsvCommandSink(tmp_path, "r")
    sink.send(Command(55, 30), frame(0, 0.0))
    # Frames 1 and 2 were dropped before the pilot took frame 3.
    sink.send(Command(70, 25), frame(3, 0.15, skipped=(0.05, 0.1)))
    sink.send(Command(45, 20), frame(4, 0.2))
    sink.close()
    assert read(sink.path)[1:] == [
        ["0.000", "0", "55", "30"],
        ["0.050", "1", "55", "30"],  # command in force = the last one sent (D4)
        ["0.100", "2", "55", "30"],
        ["0.150", "3", "70", "25"],  # the new command starts at its own frame
        ["0.200", "4", "45", "20"],
    ]


def test_skipped_before_first_command_is_stop(tmp_path):
    sink = CsvCommandSink(tmp_path, "r")
    sink.send(Command(60, 40), frame(2, 0.1, skipped=(0.0, 0.05)))
    sink.close()
    stop = [str(STOP.wheel), str(STOP.speed)]
    rows = read(sink.path)[1:]
    assert rows == [["0.000", "0", *stop], ["0.050", "1", *stop], ["0.100", "2", "60", "40"]]


def test_close_twice_and_send_after_close_ignored(tmp_path):
    sink = CsvCommandSink(tmp_path, "r")
    sink.send(Command(50, 10), frame(0, 0.0))
    sink.close()
    sink.close()
    sink.send(Command(50, 10), frame(1, 0.05))  # must not raise (never stop a race for a log)
    assert len(read(sink.path)) == 2


def test_rows_readable_while_running(tmp_path):
    # Flushed after every frame: a crash or Ctrl+C leaves every row so far on disk.
    sink = CsvCommandSink(tmp_path, "r")
    sink.send(Command(52, 15), frame(0, 0.0))
    sink.send(Command(53, 15), frame(2, 0.1, skipped=(0.05,)))
    rows = read(sink.path)
    sink.close()
    assert rows[0] == list(HEADER)
    assert len(rows) == 1 + 3
    for t, i, w, s in rows[1:]:
        float(t), int(i), int(w), int(s)


class FakeSource(FrameSource):
    """Frames 0..n-1 at 20 Hz; every 4th processed frame comes after two dropped ones."""

    def __init__(self, n: int) -> None:
        self.n, self.next, self.step = n, 0, 0

    def latest(self) -> Frame | None:
        if self.next >= self.n:
            return None
        drop = 2 if self.step % 4 == 3 else 0
        drop = min(drop, self.n - 1 - self.next)
        skipped = tuple((self.next + k) / 20 for k in range(drop))
        index = self.next + drop
        self.next, self.step = index + 1, self.step + 1
        return frame(index, index / 20, skipped)

    def close(self) -> None:
        pass


class TurningPilot(Pilot):
    def __init__(self) -> None:
        self.k = 0

    def process(self, f: Frame) -> PilotOutput:
        self.k += 1
        return PilotOutput(Command(wheel=40 + self.k % 20, speed=20), line_found=False)

    def reset(self) -> None:
        self.k = 0


def video_frames(path: Path) -> int:
    cap = cv2.VideoCapture(str(path))
    n = 0
    while cap.read()[0]:
        n += 1
    cap.release()
    return n


def test_end_to_end_one_row_per_original_frame(tmp_path):
    from src.world.race import RaceRecorder, run_race

    sink = CsvCommandSink(tmp_path, "race")
    recorder = RaceRecorder(tmp_path, "race", fps=20)
    processed = run_race(FakeSource(30), TurningPilot(), [sink], recorder)
    rows = read(sink.path)[1:]
    assert processed < 30  # some frames were really skipped
    assert len(rows) == 30 == video_frames(recorder.original_path)
    assert [int(r[1]) for r in rows] == list(range(30))
    times = [float(r[0]) for r in rows]
    assert times == sorted(times)
