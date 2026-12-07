"""The single entry point of the project (D28). Today only `sim`: drive LanePilot in the simulator and record a demo.
Usage: python run.py sim [--speed 15] [--seed 1] [--max-frames 1200] [--out outputs/sim/demo_s15_seed1.mp4]"""

from __future__ import annotations

import argparse
import dataclasses
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SIM_OUT = ROOT / "outputs" / "sim"  # outputs/ is git-ignored: videos never go into git (R42)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Ex4 entry point (D28).")
    sub = parser.add_subparsers(dest="command", required=True)
    sim = sub.add_parser("sim", help="drive LanePilot in the simulator and record a demo video")
    sim.add_argument("--speed", type=int, default=15, help="max speed in %% (default 15)")
    sim.add_argument("--seed", type=int, default=1, help="image noise seed (default 1)")
    sim.add_argument("--max-frames", type=int, default=1200, help="1200 = 60 s at 20 Hz (default)")
    sim.add_argument("--out", type=Path, default=None, help="video file (default outputs/sim/demo_s<speed>_seed<seed>.mp4)")
    args = parser.parse_args(argv)
    if args.out is None:
        args.out = SIM_OUT / f"demo_s{args.speed}_seed{args.seed}.mp4"
    return args


def run_sim(args: argparse.Namespace):
    # Imported here so `python run.py --help` works fast and without OpenCV.
    from src.pilot.lane_pilot import LanePilot
    from src.world.sim.demo import record_demo
    from src.world.sim.params import SimParams

    pilot = LanePilot()
    pilot.set_max_speed(args.speed)
    params = dataclasses.replace(SimParams(), seed=args.seed)
    start = time.time()
    score = record_demo(pilot, args.out, params, max_frames=args.max_frames)
    # One result line, the same numbers as the benchmark (docs/benchmark.md).
    print(f"video: {args.out}  ({time.time() - start:.0f} s to run)")
    print(f"lap={score.full_lap} lap_time_s={score.lap_time_s} departures={score.departures} "
          f"offroad_s={score.offroad_s:.2f} checkpoints={score.checkpoints_passed}/16 frames={score.frames}")
    return score


def main(argv: list[str] | None = None):
    args = parse_args(argv)
    if args.command == "sim":
        return run_sim(args)


if __name__ == "__main__":
    main()
