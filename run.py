"""The single entry point of the project (D28): `sim` records a simulator demo, `race` records a race (D22).
Usage: python run.py sim [--speed 15] [--seed 1] [--max-frames 1200] [--out outputs/sim/demo_s15_seed1.mp4]
       python run.py race --source sim [--speed 15] [--seed 1] [--max-frames 1200] [--name ...] [--out outputs/races]
       python run.py race --source car [--speed 100] [--throttle-max 0x96] [--car-ip ...] [--car-port ...] [--video file.mp4 (no car)]
       python run.py probe --throttle 0x90 [--steer 0x80] [--seconds 2] [--car-ip ...] [--car-port ...]  (car day)"""

from __future__ import annotations

import argparse
import dataclasses
import sys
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


def throttle_max_arg(text: str) -> int:
    from src.world.car import PROBE_THROTTLE_MAX, THROTTLE_MIN_MOVE

    return hex_byte(text, THROTTLE_MIN_MOVE, PROBE_THROTTLE_MAX)  # from the smallest moving byte up to the tested top


def port_arg(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError(f"{text}: a UDP port is 1..65535")
    return value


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
    race.add_argument("--max-frames", type=int, default=1200, help="1200 = 60 s at 20 Hz in the simulator; on the car 60 s = 60 x the stream fps")
    race.add_argument("--name", default=None, help="race name in the file names (default <source>_s<speed>_seed<seed>)")
    race.add_argument("--out", type=Path, default=RACE_OUT, help="output folder (default outputs/races)")
    # Car only. Defaults (None) = the lecturer's values in src/world/car.py.
    race.add_argument("--car-ip", default=None, help="car IP (default 172.16.11.1)")
    race.add_argument("--car-port", type=port_arg, default=None, help="car UDP control port (default 23458)")
    race.add_argument("--video", default=None, help="video file instead of the car camera (test without the car)")
    race.add_argument("--throttle-max", type=throttle_max_arg, default=None,
                      help="throttle byte at speed 100 %% in hex, 0x8E .. 0xC0 (default 0x96, measured on car day)")
    probe = sub.add_parser("probe", help="car day: send raw steering/throttle bytes for a few seconds, then STOP")
    probe.add_argument("--throttle", type=throttle_arg, required=True, help="throttle byte in hex, 0x80 (stop) .. 0xC0")
    probe.add_argument("--steer", type=steer_arg, default=0x80, help="steering byte in hex, 0x40 (left) .. 0xC0 (right), default 0x80")
    probe.add_argument("--seconds", type=float, default=2.0, help="how long to send (default 2)")
    probe.add_argument("--car-ip", default=None, help="car IP (default 172.16.11.1)")
    probe.add_argument("--car-port", type=port_arg, default=None, help="car UDP control port (default 23458)")
    args = parser.parse_args(argv)
    # Default names, filled in after parsing because they depend on speed and seed.
    if args.command == "sim" and args.out is None:
        args.out = SIM_OUT / f"demo_s{args.speed}_seed{args.seed}.mp4"
    if args.command == "race" and args.video and args.car_ip not in (None, "127.0.0.1", "localhost"):
        # A recorded video must never steer the real car (a car-day command line with --video added would move it).
        parser.error("--video is a dry run: --car-ip may only be the laptop itself (127.0.0.1)")
    if args.command == "race" and args.throttle_max is None:
        from src.world.car import THROTTLE_MAX

        args.throttle_max = THROTTLE_MAX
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


def car_pilot():
    """LanePilot with the car camera pitch measured on car day. One camera object for the detector AND the controller,
    so both project the image onto the same floor."""
    from src.pilot.controller import ControllerConfig
    from src.pilot.ground import CameraModel
    from src.pilot.lane_detector import LaneDetectorConfig
    from src.pilot.lane_pilot import LanePilot, LanePilotConfig
    from src.world import car

    cam = CameraModel(pitch_deg=car.CAR_CAMERA_PITCH_DEG)
    return LanePilot(LanePilotConfig(detector=LaneDetectorConfig(camera=cam), controller=ControllerConfig(camera=cam)))


def run_race_cmd(args: argparse.Namespace) -> int:
    """Run one race and record it (D22). Returns the number of frames the pilot processed."""
    # Imported here, like in run_sim, so `--help` stays fast.
    from src.pilot.lane_pilot import LanePilot
    from src.world.race import RaceRecorder, run_race

    pilot = LanePilot() if args.source == "sim" else car_pilot()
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
            source = car.CarFrameSource(url=args.video, pace_fps=True)
        else:
            source = car.CarFrameSource(url=car.RTSP_URL)
        fps = source.fps  # the rate the stream reports (fallback 25), so the videos play at real speed
        print(f"fps={fps:g} (from the stream; 25 if it reports none). On car day compare with frames / seconds.")
        # A --video dry run must not drive the real car (the laptop may be on the car WiFi): default to the laptop itself.
        default_ip = "127.0.0.1" if args.video else car.CAR_IP
        sinks = [car.CarCommandSink(args.car_ip or default_ip, args.car_port or car.CONTROL_PORT,
                                    throttle_max=args.throttle_max)]
    # File names start with the date: outputs/races/<date>_<name>_original.mp4, ..._overlay.mp4, <date>_<name>.csv (D22).
    name = f"{date.today().isoformat()}_{args.name}"
    from src.pilot.race_csv import CsvCommandSink  # A's CSV log: one row per frame of the original video (D4)

    # After the car/sim sink on purpose: sinks close in this order, so the car gets STOP before any file closes.
    sinks.append(CsvCommandSink(args.out, name))
    recorder = RaceRecorder(args.out, name, fps=fps)
    # A race does not stop when the car leaves the road: it runs until max_frames (60 s) or Ctrl+C.
    frames = run_race(source, pilot, sinks, recorder, max_frames=args.max_frames)
    reason = getattr(source, "stop_reason", None)  # only the car source has one
    if reason:
        print(f"race ended: {reason} (STOP sent)")
    print(f"original: {recorder.original_path}\noverlay:  {recorder.overlay_path}\nframes={frames}")
    return frames


def main(argv: list[str] | None = None):
    args = parse_args(argv)
    try:
        return dispatch(args)
    except ConnectionError as error:  # e.g. a video file or the car camera that cannot be opened: no stack trace
        print(f"error: {error}", file=sys.stderr)
        raise SystemExit(2) from error


def dispatch(args: argparse.Namespace):
    if args.command == "sim":
        return run_sim(args)
    if args.command == "race":
        return run_race_cmd(args)
    if args.command == "probe":
        from src.world import car

        return car.probe(args.steer, args.throttle, args.seconds, args.car_ip or car.CAR_IP, args.car_port or car.CONTROL_PORT)


if __name__ == "__main__":
    main()
