"""What one race leaves besides the videos and the race CSV (D22): its own folder, a telemetry CSV (one row per frame the
pilot processed) and a meta JSON. Logging is extra: an error here prints one message and never stops a race."""

from __future__ import annotations

import csv
import json
import subprocess
from datetime import datetime
from pathlib import Path

from src.common import Frame, PilotOutput
from src.world.car import speed_to_byte, wheel_to_byte

GIT_TIMEOUT_S = 5.0  # ESTIMATE: git answers in well under a second here; a stuck git must not hold the race back

# What each telemetry column means. Also written into the meta file, so it travels with the data.
COLUMNS = {
    "time": "s since the stream started, when the frame arrived in the computer",
    "frame": "index of the frame in the original stream (same as the race CSV)",
    "skipped": "frames dropped just before this one",
    "frame_age_ms": "from the decoded frame in the computer until the command was sent. NOT the true age: the camera and "
                    "stream delay before that is not in it (the car sends no capture time). Empty in the simulator",
    "pilot_ms": "time the pilot needed for this frame",
    "overlay_ms": "drawing the overlay and putting both images in the video queues (encoding runs in the background)",
    "loop_ms": "time since the previous processed frame, waiting for the camera included",
    "state": "state of the pilot",
    "line_found": "1 = the pilot saw the line",
    "wheel": "wheel command, % (0 left, 50 straight, 100 right)",
    "speed": "speed command, %",
    "steer_byte": "steering byte for that wheel (empty: simulated car without bytes)",
    "throttle_byte": "throttle byte for that speed (empty: simulated car without bytes)",
}
# The pilot's own numbers, only for a pilot with a controller (ControlDebug in src/pilot/controller.py).
DEBUG_COLUMNS = {
    "raw_wheel": "wheel before smoothing and rate limit, %",
    "offset": "target point, cm right of the car",
    "heading": "curvature asked for, 1/cm (+ right)",
    "bend": "bend of the line further ahead, 0..1",
    "visible_cm": "how far ahead the line is seen, cm",
    "edge_cm": "sideways distance to the nearest road edge, cm (+ right, 0 none)",
    "boost": "share of the turn throttle boost, 0..1",
}
HEADER = (*COLUMNS, *DEBUG_COLUMNS)


def new_race_dir(out: Path, name: str) -> Path:
    """Create `out/name`, or `out/name_2`, `_3`, ... : an earlier race is never overwritten."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    folder, number = out / name, 2
    while True:
        try:
            folder.mkdir()
            return folder
        except FileExistsError:
            folder, number = out / f"{name}_{number}", number + 1


def _number(value: float | None, digits: int = 1) -> str:
    return "" if value is None else f"{value:.{digits}f}"


class Telemetry:
    """Writes `<name>_telemetry.csv` while the race runs (flushed per row, so Ctrl+C keeps what was written)."""

    def __init__(self, path: Path, pilot, throttle_max: int | None) -> None:
        self.pilot = pilot
        self.throttle_max = throttle_max  # None = this car gets no bytes
        self._file = None
        try:
            self._file = Path(path).open("w", newline="", encoding="utf-8")
            self._writer = csv.writer(self._file)
            self._writer.writerow(HEADER)
        except Exception as error:
            self._stop(error)

    def row(self, frame: Frame, out: PilotOutput, *, frame_age_ms: float | None, pilot_ms: float | None,
            overlay_ms: float | None, loop_ms: float | None) -> None:
        if self._file is None:
            return
        try:
            debug = getattr(getattr(self.pilot, "controller", None), "debug", None)
            state = debug.state if debug is not None else getattr(self.pilot, "state", "")  # TrialPilot has no controller
            wheel, speed = out.command.wheel, out.command.speed
            sends_bytes = self.throttle_max is not None
            self._writer.writerow((
                f"{frame.timestamp:.3f}", frame.index, len(frame.skipped_timestamps), _number(frame_age_ms),
                _number(pilot_ms), _number(overlay_ms), _number(loop_ms), state, int(out.line_found), wheel, speed,
                wheel_to_byte(wheel) if sends_bytes else "",
                speed_to_byte(speed, self.throttle_max) if sends_bytes else "",
                *("" if debug is None else round(float(getattr(debug, name)), 4) for name in DEBUG_COLUMNS),
            ))
            self._file.flush()
        except Exception as error:
            self._stop(error)

    def _stop(self, error: Exception) -> None:
        print(f"telemetry stopped (the race goes on): {error!r}")
        self.close()

    def close(self) -> None:
        # Safe to call twice; never raises.
        file, self._file = self._file, None
        if file is not None:
            try:
                file.close()
            except OSError as error:
                print(f"telemetry file not closed cleanly: {error!r}")


def git_state(root: Path) -> dict:
    """Branch, commit and whether tracked files were changed; None where git cannot say."""

    def ask(*args: str) -> str | None:
        try:
            done = subprocess.run(["git", "-C", str(root), *args], capture_output=True, text=True, timeout=GIT_TIMEOUT_S)
        except (OSError, subprocess.SubprocessError):
            return None
        return done.stdout.strip() if done.returncode == 0 else None

    status = ask("status", "--porcelain", "--untracked-files=no")
    return {"branch": ask("rev-parse", "--abbrev-ref", "HEAD"), "commit": ask("rev-parse", "--short", "HEAD"),
            "uncommitted_changes": None if status is None else bool(status)}


def _now() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


class RaceMeta:
    """Writes `<name>_meta.json` at the start of the race (kept even if the program dies) and completes it at the end."""

    def __init__(self, path: Path, name: str, options: dict, git: dict) -> None:
        self.path = Path(path)
        # A full path holds the user name: keep only the file name.
        clean = {key: value.name if isinstance(value, Path) else value for key, value in options.items()}
        self.data = {"name": name, "started_at": _now(), **git, "options": clean,
                     "telemetry_columns": {**COLUMNS, **DEBUG_COLUMNS}}
        self._write()

    def finish(self, end_reason: str, recorder) -> None:
        try:
            first = recorder.first_frame_at
            self.data.update(first_frame_at=None if first is None else first.isoformat(timespec="milliseconds"),
                             ended_at=_now(), end_reason=end_reason, stats=recorder.stats())
        except Exception as error:
            print(f"meta file not completed: {error!r}")
        self._write()

    def _write(self) -> None:
        try:
            self.path.write_text(json.dumps(self.data, indent=2, default=str), encoding="utf-8")
        except (OSError, TypeError, ValueError) as error:
            print(f"meta file not written: {error!r}")
