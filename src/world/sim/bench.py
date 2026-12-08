"""Benchmark helper: run the fixed seeds in the simulator and print one row of the Results table (docs/benchmark.md)."""

from __future__ import annotations

import dataclasses
import statistics
import time
from typing import Callable

from src.common import Pilot

from .loop import RunScore, drive
from .params import SimParams
from .simulator import Simulator
from .track import Track

SEEDS = (1, 2, 3, 4, 5)  # N = 5 is an ESTIMATE (see benchmark.md)
LAP_MAX_S = 60.0  # a clean lap must be faster than this (assignment, NFR-03)


def run_seeds(
    make_pilot: Callable[[], Pilot],
    seeds: tuple[int, ...] = SEEDS,
    params: SimParams | None = None,
    max_frames: int | None = None,
) -> list[RunScore]:
    """Drive once per seed with a fresh pilot. The seed only changes the image noise."""
    base = params or SimParams()
    frames = max_frames or int(LAP_MAX_S * base.control_hz)  # a longer run cannot be a clean lap anyway
    track = Track(base)  # load the mat once and share it between the runs
    # One run per seed: same settings, only the seed (image noise) changes.
    return [drive(Simulator(dataclasses.replace(base, seed=s), track), make_pilot(), max_frames=frames) for s in seeds]


def is_clean_lap(run: RunScore) -> bool:
    """Full lap, under 60 s, and no departure from the road."""
    return run.full_lap and run.lap_time_s is not None and run.lap_time_s < LAP_MAX_S and run.departures == 0


def summarize(runs: list[RunScore]) -> dict:
    """The ranking numbers of benchmark.md: clean laps first, then the medians."""
    all_frames = sum(r.frames for r in runs)
    return {
        "runs": len(runs),
        "clean_laps": sum(is_clean_lap(r) for r in runs),  # rule 1: more is better
        # Rules 2 to 4: the median of each number over all the seeds.
        "departures": statistics.median(r.departures for r in runs),
        "offroad_s": statistics.median(r.offroad_s for r in runs),
        "checkpoints": statistics.median(r.checkpoints_passed for r in runs),
        # Extra: share of frames where the pilot saw the line (not used to rank).
        "line_found": sum(r.line_found_frames for r in runs) / all_frames if all_frames else 0.0,
    }


def results_row(name: str, s: dict) -> str:
    """One row for the Results table. The last column (real videos) is not measured here."""
    return (
        f"| {name} | {s['clean_laps']} / {s['runs']} | {s['departures']:g} | {s['offroad_s']:.2f} "
        f"| {s['checkpoints']:g} | - |"
    )


def main() -> None:
    """Run LanePilot at a few speeds on the fixed seeds and print the table rows."""
    from src.pilot.lane_pilot import LanePilot  # imported here: only the command line needs the real pilot

    rows = []
    for speed in (15, 20, 25, 30, 40):  # max speed in % (ESTIMATE: A's tested range 15-30; 40 to check A's claim)

        def make_pilot(speed=speed) -> Pilot:  # a new pilot for every seed, so nothing is remembered between runs
            pilot = LanePilot()
            pilot.set_max_speed(speed)
            return pilot

        start = time.time()
        runs = run_seeds(make_pilot)
        print(f"LanePilot, max speed {speed}%  ({time.time() - start:.0f} s to run {len(runs)} seeds)")
        for seed, r in zip(SEEDS, runs):  # one line per seed, to see which run failed
            print(f"  seed {seed}: lap={r.full_lap} departures={r.departures} offroad_s={r.offroad_s:.2f} "
                  f"checkpoints={r.checkpoints_passed}/{r.checkpoints_total} frames={r.frames}")
        rows.append(results_row(f"LanePilot, max speed {speed}%", summarize(runs)))
    # The table header and the rows: copy them into the Results table of docs/benchmark.md.
    print("\n| Parameter set | Clean laps / N | Departures (median) | `offroad_s` (median) | Checkpoints (median) "
          "| Line found, real |")
    print("|---|---|---|---|---|---|")
    print("\n".join(rows))


if __name__ == "__main__":
    main()
