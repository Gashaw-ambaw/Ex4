"""Race CSV log (FR-13, D4, D22): one row `time,frame,wheel,speed` per frame of the original video.

The loop of contract.md hands the sink only the frames the pilot processed. Frames dropped before the
pilot took them (D7) arrive in `frame.skipped_timestamps`; each one still gets a row, with the command
that was in force at that moment (the last one sent, or STOP before the first one), as D4 asks.
So the CSV has exactly as many rows as the original video written by the race recorder.

Usage in the race loop (file `<out_dir>/<name>.csv`, D22: `outputs/races/<date>_<name>.csv`):

    sinks.append(CsvCommandSink(out_dir, name))
"""

from __future__ import annotations

import csv
from pathlib import Path

from src.common import STOP, Command, CommandSink, Frame

HEADER = ("time", "frame", "wheel", "speed")


class CsvCommandSink(CommandSink):
    """Writes the race CSV as the race runs (one flush per processed frame).

    A Ctrl+C or a crash therefore leaves a readable file with every row written so far.
    `send` after `close` is ignored on purpose: logging must never stop a race or the STOP of the car.
    """

    def __init__(self, out_dir: Path, name: str) -> None:
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        self.path = out_dir / f"{name}.csv"
        # newline="" so the csv module writes the same line endings on macOS and Windows.
        self._file = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(HEADER)
        self._file.flush()
        self._in_force: Command = STOP  # command the car is executing; STOP before the first send
        self.rows = 0  # data rows written (header not counted)

    def send(self, command: Command, frame: Frame) -> None:
        if self._file is None:
            return  # closed: ignore (documented above)
        skipped = frame.skipped_timestamps
        # Skipped frames come just before this one in the original stream: indices index-n .. index-1 (D4).
        first = frame.index - len(skipped)
        for i, t in enumerate(skipped):
            self._row(t, first + i, self._in_force)
        self._row(frame.timestamp, frame.index, command)
        self._in_force = command
        self._file.flush()

    def _row(self, t: float, index: int, command: Command) -> None:
        self._writer.writerow((f"{t:.3f}", index, int(command.wheel), int(command.speed)))
        self.rows += 1

    def close(self) -> None:
        # Safe to call twice.
        if self._file is not None:
            self._file.close()
            self._file = None
