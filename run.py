"""The single entry point of the project (D28): `sim` records a simulator demo, `race` records a race (D22).
Usage: python run.py sim [--speed 15] [--seed 1] [--max-frames 1200] [--out outputs/sim/demo_s15_seed1.mp4]
       python run.py race --source sim [--speed 15] [--seed 1] [--max-frames 1200] [--name ...] [--out outputs/races]
       python run.py race --source car [--speed 10] [--car-ip ...] [--car-port ...] [--video file.mp4 (no car)]
       python run.py probe --throttle 0x90 [--steer 0x80] [--seconds 2] [--car-ip ...] [--car-port ...]  (car day)"""

from __future__ import annotations

import argparse
import dataclasses
import time
from datetime import date
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SIM_OUT = ROOT / "outputs" / "sim"  # outputs/ is git-ignored: videos never go into git (R42)
RACE_OUT = ROOT / "outputs" / "races"  # D22


def hex_byte(text: str, low: int, high: int) -> int:
    """One packet byte, typed in hex only (0x90): "90" would silently mean 0x5A, below stop."""
    if not text.lower().startswith("0x"):
        raise argparse.ArgumentTypeError(f"{text}: write the byte in hex, e.g. 0x90")
    value = int(text, 16)
    if not low <= value <= high:
        raise argparse.ArgumentTypeError(f"{text} is outside the safe range 0x{low:02X}..0x{high:02X}")
    return value


def throttle_arg(text: str) -> int:
    from src.world.car import PROBE_THROTTLE_MAX, THROTTLE_STOP

    return hex_byte(text, THROTTLE_STOP, PROBE_THROTTLE_MAX)  # from stop up; no reverse


def steer_arg(text: str) -> int:
    from src.world.car import STEER_LEFT, STEER_RIGHT

    return hex_byte(text, STEER_LEFT, STEER_RIGHT)  # the lecturer's full left .. full right


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Ex4 entry point (D28).")
    sub = parser.add_subparsers(dest="command", required=True)
    sim = sub.add_parser("sim", help="drive LanePilot in the simulator and record a demo video")
    sim.add_argument("--speed", type=int, default=15, help="max speed in %% (default 15)")
    sim.add_argument("--seed", type=int, default=1, help="image noise seed (default 1)")
    sim.add_argument("--max-frames", type=int, default=1200, help="1200 = 60 s at 20 Hz (default)")
    sim.add_argument("--out", type=Path, default=None, help="video file (default outputs/sim/demo_s<speed>_seed<seed>.mp4)")
    race = sub.add_parser("race", help="run a race and record the original and the overlay video")
    race.add_argument("--source", choices=["sim", "car"], required=True, help="where frames come from")
    race.add_argument("--speed", type=int, default=15, help="max speed in %% (default 15)")
    race.add_argument("--seed", type=int, default=1, help="simulator image noise seed (default 1)")
    race.add_argument("--max-frames", type=int, default=1200, help="1200 = 60 s race at 20 Hz (default)")
    race.add_argument("--name", default=None, help="race name in the file names (default <source>_s<speed>_seed<seed>)")
    race.add_argument("--out", type=Path, default=RACE_OUT, help="output folder (default outputs/races)")
    # Car only. Defaults (None) = the lecturer's values in src/world/car.py.
    race.add_argument("--car-ip", default=None, help="car IP (default 172.16.11.1)")
    race.add_argument("--car-port", type=int, default=None, help="car UDP control port (default 23458)")
    race.add_argument("--video", default=None, help="video file instead of the car camera (test without the car)")
    probe = sub.add_parser("probe", help="car day: send raw steering/throttle bytes for a few seconds, then STOP")
    probe.add_argument("--throttle", type=throttle_arg, required=True, help="throttle byte in hex, 0x80 (stop) .. 0xA6")
    probe.add_argument("--steer", type=steer_arg, default=0x80, help="steering byte in hex, 0x40 (left) .. 0xC0 (right), default 0x80")
    probe.add_argument("--seconds", type=float, default=2.0, help="how long to send (default 2)")
    probe.add_argument("--car-ip", default=None, help="car IP (default 172.16.11.1)")
    probe.add_argument("--car-port", type=int, default=None, help="car UDP control port (default 23458)")
    args = parser.parse_args(argv)
    # Default names, filled in after parsing because they depend on speed and seed.
    if args.command == "sim" and args.out is None:
        args.out = SIM_OUT / f"demo_s{args.speed}_seed{args.seed}.mp4"
    if args.command == "race" and args.name is None:
        # The seed only matters in the simulator.
        args.name = f"sim_s{args.speed}_seed{args.seed}" if args.source == "sim" else f"car_s{args.speed}"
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
          f"offroad_s={score.offroad_s:.2f} checkpoints={score.checkpoints_passed}/{score.checkpoints_total} frames={score.frames}")
    return score


def run_race_cmd(args: argparse.Namespace) -> int:
    """Run one race and record it (D22). Returns the number of frames the pilot processed."""
    # Imported here, like in run_sim, so `--help` stays fast.
    from src.pilot.lane_pilot import LanePilot
    from src.world.race import RaceRecorder, run_race

    pilot = LanePilot()
    pilot.set_max_speed(args.speed)
    if args.source == "sim":
        from src.world.sim.params import SimParams
        from src.world.sim.simulator import SimCommandSink, SimFrameSource, Simulator

        sim = Simulator(dataclasses.replace(SimParams(), seed=args.seed))
        source, sinks, fps = SimFrameSource(sim), [SimCommandSink(sim)], sim.p.control_hz
    else:
        from src.world import car

        if args.video:
            # Dry run without the car: the file plays at its own frame rate, like the camera would.
            import cv2

            file_fps = cv2.VideoCapture(args.video).get(cv2.CAP_PROP_FPS) or 20
            source, fps = car.CarFrameSource(url=args.video, pace_fps=file_fps), file_fps
        else:
            source = car.CarFrameSource(url=car.RTSP_URL)
            fps = 20  # ESTIMATE: the car camera sends 20 FPS (product manual); measure on the car (P3.3)
        # A --video dry run must not drive the real car (the laptop may be on the car WiFi): default to the laptop itself.
        default_ip = "127.0.0.1" if args.video else car.CAR_IP
        sinks = [car.CarCommandSink(args.car_ip or default_ip, args.car_port or car.CONTROL_PORT)]
    # File names start with the date: outputs/races/<date>_<name>_original.mp4, ..._overlay.mp4, <date>_<name>.csv (D22).
    name = f"{date.today().isoformat()}_{args.name}"
    from src.pilot.race_csv import CsvCommandSink  # A's CSV log: one row per frame of the original video (D4)

    # After the car/sim sink on purpose: sinks close in this order, so the car gets STOP before any file closes.
    sinks.append(CsvCommandSink(args.out, name))
    recorder = RaceRecorder(args.out, name, fps=fps)
    # A race does not stop when the car leaves the road: it runs until max_frames (60 s) or Ctrl+C.
    frames = run_race(source, pilot, sinks, recorder, max_frames=args.max_frames)
    print(f"original: {recorder.original_path}\noverlay:  {recorder.overlay_path}\nframes={frames}")
    return frames


def main(argv: list[str] | None = None):
    args = parse_args(argv)
    if args.command == "sim":
        return run_sim(args)
    if args.command == "race":
        return run_race_cmd(args)
    if args.command == "probe":
        from src.world import car

        return car.probe(args.steer, args.throttle, args.seconds, args.car_ip or car.CAR_IP, args.car_port or car.CONTROL_PORT)


if __name__ == "__main__":
    main()
