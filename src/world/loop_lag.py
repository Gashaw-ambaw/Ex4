"""Car-day tool: how long from a camera picture until the steering shows in the picture (the whole loop delay)?
Compares the turning the race CSV asked for with the turning seen in the car video of the same race."""

# Use: python -m src.world.loop_lag outputs/races/<name>.csv [more.csv ...] [--throttle-max 0xA0]
# The video must be next to the CSV as <name>_original.mp4 (as `run.py race` writes them), one frame per CSV row.
# The result holds stream delay + waiting + processing + command path + servo. It is what `--delay-ms` plus the picture
# age stand for in the simulator. `stream_latency` measures only the stream part.
# MEASURED 2026-12-22: 0.62-0.66 s on 9 races (median 0.64); on the simulator the method gave 0.40 s for 400 ms.

from __future__ import annotations

import argparse
import csv
import statistics
from pathlib import Path

import cv2
import numpy as np

from src.world.car import speed_to_byte
from src.world.sim.measured_car import SPEED_TABLE_BYTES, SPEED_TABLE_CM_S, MeasuredParams, MeasuredVehicle

THROTTLE_MAX = 0xA0  # the byte at 100 % in the car races
STEP_S = 0.01  # both signals are resampled to this step
MAX_LAG_S = 1.5  # longest delay searched (ESTIMATE: more than twice the delay measured)
START_S = 1.0  # the start of a race is left out: the car is not moving yet
MIN_SAMPLES = 100  # less than 1 s of overlap says nothing
BURST_GAP_S = 0.02  # while the stream starts, frames arrive in a burst, closer together than this
LOW_R = 0.5  # ESTIMATE: below this the two signals hardly match, so do not trust the number


def read_csv(path: Path) -> tuple[np.ndarray, list[int], list[int]]:
    """(time, wheel, speed) of every row of a race CSV."""
    with path.open(newline="", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    return (np.array([float(r["time"]) for r in rows]), [int(r["wheel"]) for r in rows],
            [int(r["speed"]) for r in rows])


def asked_turning(wheel: list[int], speed: list[int], throttle_max: int = THROTTLE_MAX) -> np.ndarray:
    """Turn rate the commands ask for (+ = right), from the measured car model. Only its shape matters here."""
    car = MeasuredVehicle(MeasuredParams(throttle_max=throttle_max))
    straight = [float(np.interp(speed_to_byte(s, throttle_max), SPEED_TABLE_BYTES, SPEED_TABLE_CM_S)) if s > 0 else 0.0
                for s in speed]
    return np.array([car._curvature(w) * v for w, v in zip(wheel, straight)])


def image_shifts(video: Path, frames: int) -> np.ndarray:
    """Sideways shift of the background between each frame and the one before it, in pixels of a 320 px wide picture."""
    cap = cv2.VideoCapture(str(video))
    window = cv2.createHanningWindow((320, 80), cv2.CV_32F)
    shifts = np.zeros(frames)
    previous = None
    for i in range(frames):
        ok, image = cap.read()
        if not ok:
            break
        small = cv2.resize(image, (320, 180), interpolation=cv2.INTER_AREA)
        # Rows 5-85 of 180 are above the horizon (row 95): the room moves only when the car turns, not when it drives.
        band = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).astype(np.float32)[5:85]
        if previous is not None:
            shifts[i] = cv2.phaseCorrelate(previous, band, window)[0][0]
        previous = band
    cap.release()
    return shifts


def lag_s(times: np.ndarray, asked: np.ndarray, seen: np.ndarray) -> tuple[float, float] | None:
    """(delay in s, correlation r) for which `seen` follows `asked` best, or None for a signal too short."""
    if len(times) < 2:
        return None
    grid = np.arange(max(START_S, times[0]), times[-1], STEP_S)
    a = asked[np.searchsorted(times, grid, side="right") - 1]  # a command stays in force until the next row
    s = np.convolve(np.interp(grid, times, seen), np.ones(5) / 5, mode="same") if len(grid) >= 5 else grid
    # The same samples for every delay, so the correlations can be compared.
    n = len(grid) - int(round(MAX_LAG_S / STEP_S))
    if n < MIN_SAMPLES or np.ptp(a[:n]) == 0 or np.ptp(s) == 0:
        return None
    best = max((float(np.corrcoef(a[:n], s[k:k + n])[0, 1]), k) for k in range(int(round(MAX_LAG_S / STEP_S))))
    return best[1] * STEP_S, best[0]


def measure(csv_path: Path, throttle_max: int = THROTTLE_MAX) -> tuple[float, float] | None:
    """Loop delay of one race from its CSV and the video next to it."""
    csv_path = Path(csv_path)
    video = csv_path.with_name(f"{csv_path.stem}_original.mp4")
    if not video.is_file():
        raise SystemExit(f"no video {video} next to {csv_path.name}")
    times, wheel, speed = read_csv(csv_path)
    gaps = np.diff(times)
    first = int(np.argmax(gaps > BURST_GAP_S)) + 1  # leave out the burst at the start
    shifts = image_shifts(video, len(times))
    seen = np.zeros(len(times))
    seen[1:] = -shifts[1:] / np.maximum(gaps, 1e-3)  # a right turn moves the background left
    return lag_s(times[first:], asked_turning(wheel, speed, throttle_max)[first:], seen[first:])


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Loop delay from race CSVs and their videos (see the top of this file).")
    parser.add_argument("csv", nargs="+", type=Path)
    parser.add_argument("--throttle-max", type=lambda s: int(s, 16), default=THROTTLE_MAX,
                        help="throttle byte of the races, hex (default 0xA0)")
    args = parser.parse_args(argv)
    lags = []
    for path in args.csv:
        result = measure(path, args.throttle_max)
        if result is None:
            print(f"{path.name}: too short or no turning, no number")
            continue
        lag, r = result
        if r < LOW_R:
            print(f"{path.name}: {lag:.2f} s (r={r:.2f}, weak match: left out)")
            continue
        lags.append(lag)
        print(f"{path.name}: {lag:.2f} s (r={r:.2f})")
    if lags:
        print(f"median loop delay of {len(lags)} races: {statistics.median(lags):.2f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
