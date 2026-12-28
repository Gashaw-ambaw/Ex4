"""The single entry point of the project (D28): `sim` records a simulator demo, `race` records a race (D22).
Usage: python run.py sim [--speed 15] [--seed 1] [--max-frames 1200] [--out outputs/sim/demo_s15_seed1.mp4] [SIM]
       python run.py race --source sim [--speed 15] [--seed 1] [--max-frames 1200] [--name ...] [--out outputs/races] [SIM]
       Each race gets its own folder <out>/<date>_<name>/ (videos, race CSV, telemetry CSV, meta JSON).
       SIM = [--track k6] [--car stock|real] [--delay-ms ms] [--turn-loss 0..1] [--throttle-max 0x96 (--car real)]
             [--pilot trial|default|real] [--turn-gas %] [--dead-zone 5]  (--dead-zone = the pilot's, as on the car)
       python run.py race --source car --speed 56 --throttle-max 0xA0 [--pilot trial|default|real] [--turn-gas 60] [--dead-zone 5] [--throttle-max 0x96] [--frame-timeout 1.0] [--decode-threads 1|2] [--car-ip ...] [--car-port ...] [--video file.mp4 (no car)]
       python run.py dashboard --source sim|car [the same options]  (web page: auto, or manual with W A S D; not for the race)
       python run.py dashboard --source sim|car --phone [the same options]  (also on a phone: watch, start, stop, max speed)
       python run.py probe --throttle 0x90 [--steer 0x80] [--seconds 2] [--car-ip ...] [--car-port ...]  (car day)"""

from __future__ import annotations

import argparse
import dataclasses
import math
import signal
import sys
import time
from datetime import date
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SIM_OUT = ROOT / "outputs" / "sim"  # outputs/ is git-ignored: videos never go into git (R42)
RACE_OUT = ROOT / "outputs" / "races"  # D22
SIM_MAX_FRAMES = 1200  # 60 s at the simulator's 20 Hz
CAR_RACE_SECONDS = 120.0  # safety limit if nobody presses Ctrl+C; the race itself is one minute (assignment)


class TimeLimitedSource:
    """A camera that ends after `seconds` of video, counted from its first frame. Time, not a frame count:
    the stream is not 20 Hz and the pilot may skip frames."""

    def __init__(self, source, seconds: float) -> None:
        self.source, self.seconds = source, seconds
        self.first = None  # timestamp of the first frame: the stream takes a while to start
        self.over = False

    def latest(self):
        if self.over:  # do not wait for the camera again
            return None
        frame = self.source.latest()
        if frame is None:
            return None
        if self.first is None:
            self.first = frame.timestamp
        self.over = frame.timestamp - self.first >= self.seconds
        return frame  # also the frame that reached the limit: it has CSV rows (D4); the next call ends the race

    @property
    def stop_reason(self):
        return f"{self.seconds:g} s are over" if self.over else self.source.stop_reason

    def close(self) -> None:
        self.source.close()

    def __getattr__(self, name):  # everything else (fps, timeouts) is the camera's own
        return getattr(self.source, name)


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


def track_arg(name: str) -> str:
    from src.world.sim.track import available_tracks  # a track built with build_track is found by its folder

    if name not in available_tracks():
        raise argparse.ArgumentTypeError(f"no track '{name}' (available: {', '.join(available_tracks())})")
    return name


def video_arg(path: str) -> str:
    if not path.strip():  # "" counts as "not given" later, and the race would drive the real car
        raise argparse.ArgumentTypeError("--video needs a file name")
    return path


def number_arg(kind, low, high=None, low_ok=True):
    """An argparse type: a number >= low (> low when low_ok is False) and, if given, <= high."""

    def parse(text: str):
        value = kind(text)
        if not math.isfinite(value) or value < low or (value == low and not low_ok) or (high is not None and value > high):
            raise argparse.ArgumentTypeError(f"{text} is outside the allowed range")
        return value

    parse.__name__ = "number"  # argparse uses it in "invalid number value"
    return parse


# Simulator-only options (--pilot, --turn-gas, --dead-zone and --throttle-max also work on the car). None = not given, so a car race can refuse them; the defaults are filled in after parsing.
SIM_OPTIONS = ("track", "car", "delay_ms", "turn_loss")


def add_sim_options(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--track", type=track_arg, default=None, help="simulator track, any built one (default k6)")
    parser.add_argument("--car", choices=["stock", "real"], default=None, help="simulated car (default stock)")
    parser.add_argument("--pilot", choices=["trial", "default", "real"], default=None,
                        help="trial (default, src/pilot/trial), or the older LanePilot: default, real (its car settings)")
    parser.add_argument("--delay-ms", type=number_arg(int, 0), default=None, help="command delay, ms")
    parser.add_argument("--dead-zone", type=number_arg(float, 0, 49), default=None, help="the pilot's dead-zone compensation, wheel points")
    parser.add_argument("--turn-gas", type=number_arg(float, 0, 100), default=None,
                        help="A's turn throttle boost near full lock, %% speed")
    parser.add_argument("--turn-loss", type=number_arg(float, 0, 1), default=None, help="speed lost at full lock, 0..1")
    parser.add_argument("--throttle-max", type=throttle_max_arg, default=None,
                        help="throttle byte at speed 100 %% in hex, 0x8E .. 0xC0 (default 0x96; in sim: with --car real)")


def sim_tag(args: argparse.Namespace) -> str:
    """The changed simulator options, for file names: "" when everything is at its default."""
    parts = [args.track if args.track != "k6" else "", "realcar" if args.car == "real" else ""]
    for value, prefix in ((args.delay_ms, "d"), (args.dead_zone, "dz"), (args.turn_loss, "loss")):
        parts.append("" if value is None else f"{prefix}{value:g}")
    if args.throttle_max is not None:  # None in `sim` when not given; a race has the default filled in already
        from src.world.car import THROTTLE_MAX

        parts.append("" if args.throttle_max == THROTTLE_MAX else f"tm{args.throttle_max:X}")
    parts.append("realpilot" if args.pilot == "real" else "")
    parts.append("trial" if args.pilot == "trial" else "")
    parts.append("" if args.turn_gas is None else f"gas{args.turn_gas:g}")
    return "".join(f"_{p}" for p in parts if p)


DRIVES = ("race", "dashboard")  # the commands that drive a source: they share options and safety checks
DASHBOARD_FRAME_TIMEOUT_S = 0.5  # shorter than a race: a person expects the car to obey at once
REAL_PILOT_THROTTLE_MAX = 0xA0  # A's real-car profile was measured with this byte at 100 % (its speed table assumes it)


def check_real_pilot_on_car(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    """Refuse the settings that make A's real-car profile wrong on the real car (project check, 2026-12-14).

    With another throttle max the speed table is wrong, below min_speed the car barely moves, and --dead-zone would
    overwrite the measured left/right dead zones with one value. A refusal is safer than a warning: the car moves.
    """
    from src.pilot.lane_pilot import REAL_CAR_CONTROL

    if args.throttle_max != REAL_PILOT_THROTTLE_MAX:
        parser.error(f"--pilot real needs --throttle-max 0x{REAL_PILOT_THROTTLE_MAX:X} on the car (its speed table assumes it)")
    min_speed = math.ceil(REAL_CAR_CONTROL["min_speed"])
    if args.speed < min_speed:
        parser.error(f"--pilot real needs --speed {min_speed} or more on the car (below it the car barely moves)")
    if args.dead_zone is not None:
        parser.error("--pilot real does not take --dead-zone on the car (it would replace the measured left/right values)")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Ex4 entry point (D28).")
    sub = parser.add_subparsers(dest="command", required=True)
    sim = sub.add_parser("sim", help="drive the pilot in the simulator and record a demo video")
    sim.add_argument("--speed", type=number_arg(int, 0, 100), default=15, help="max speed in %% (default 15)")
    sim.add_argument("--seed", type=int, default=1, help="image noise seed (default 1)")
    sim.add_argument("--max-frames", type=int, default=1200, help="1200 = 60 s at 20 Hz (default)")
    sim.add_argument("--out", type=Path, default=None, help="video file (default outputs/sim/demo_s<speed>_seed<seed>.mp4)")
    add_sim_options(sim)
    race = sub.add_parser("race", help="run a race and record the original and the overlay video")
    race.add_argument("--source", choices=["sim", "car"], required=True, help="where frames come from")
    race.add_argument("--speed", type=number_arg(int, 0, 100), default=15, help="max speed in %% (default 15)")
    race.add_argument("--seed", type=int, default=1, help="simulator image noise seed (default 1)")
    race.add_argument("--max-frames", type=int, default=None,
                      help="stop after this many frames (default: sim 1200 = 60 s; the car always stops after 120 s)")
    race.add_argument("--name", default=None, help="race name in the file names (default <source>_s<speed>_seed<seed>)")
    race.add_argument("--out", type=Path, default=RACE_OUT, help="output folder (default outputs/races); each race gets a sub-folder")
    # Car only. Defaults (None) = the lecturer's values in src/world/car.py.
    race.add_argument("--car-ip", default=None, help="car IP (default 172.16.11.1)")
    race.add_argument("--car-port", type=port_arg, default=None, help="car UDP control port (default 23458)")
    race.add_argument("--video", type=video_arg, default=None, help="video file instead of the car camera (test without the car)")
    race.add_argument("--frame-timeout", type=number_arg(float, 0, 10, low_ok=False), default=None,
                      help="car only: seconds without a new frame before STOP (default 1.0, max 10; the car is blind meanwhile)")
    # Temporary, for the A/B test of the stream delay on the car: 1 thread = about 35 ms less delay on a local stream, but less headroom.
    race.add_argument("--decode-threads", type=int, choices=[1, 2], default=None, help="car only: video decoder threads (default 2)")
    add_sim_options(race)
    board = sub.add_parser("dashboard", help="local web page: see what the car decides, drive auto or manual (W A S D)")
    board.add_argument("--source", choices=["sim", "car"], required=True, help="where frames come from")
    board.add_argument("--speed", type=number_arg(int, 0, 100), default=15, help="max speed in %% (default 15)")
    board.add_argument("--seed", type=int, default=1, help="simulator image noise seed (default 1)")
    board.add_argument("--out", type=Path, default=RACE_OUT, help="output folder (default outputs/races)")
    board.add_argument("--car-ip", default=None, help="car IP (default 172.16.11.1)")
    board.add_argument("--car-port", type=port_arg, default=None, help="car UDP control port (default 23458)")
    board.add_argument("--video", type=video_arg, default=None, help="video file instead of the car camera (test without the car)")
    board.add_argument("--frame-timeout", type=number_arg(float, 0, 10, low_ok=False), default=None,
                       help="car only: seconds without a new frame before STOP (default and max 0.5)")
    board.add_argument("--port", type=port_arg, default=8000, help="web page port on this computer (default 8000)")
    board.add_argument("--no-browser", action="store_true", help="do not open the page")
    board.add_argument("--no-record", action="store_true", help="do not save the drives")
    board.add_argument("--phone", action="store_true",
                       help="let a phone on the same network watch, start, stop and set the max speed (asks for a code)")
    add_sim_options(board)
    board.set_defaults(decode_threads=None, max_frames=None, name=None)
    probe = sub.add_parser("probe", help="car day: send raw steering/throttle bytes for a few seconds, then STOP")
    probe.add_argument("--throttle", type=throttle_arg, required=True, help="throttle byte in hex, 0x80 (stop) .. 0xC0")
    probe.add_argument("--steer", type=steer_arg, default=0x80, help="steering byte in hex, 0x30 (left) .. 0xC0 (right), default 0x80")
    probe.add_argument("--seconds", type=number_arg(float, 0, 10), default=2.0, help="how long to send, 0..10 (default 2)")
    probe.add_argument("--car-ip", default=None, help="car IP (default 172.16.11.1)")
    probe.add_argument("--car-port", type=port_arg, default=None, help="car UDP control port (default 23458)")
    args = parser.parse_args(argv)
    if args.command in DRIVES and args.source == "car":
        for name in SIM_OPTIONS:
            if getattr(args, name) is not None:
                parser.error(f"--{name.replace('_', '-')} works only with --source sim")
    if args.command in DRIVES and args.source == "sim" and args.decode_threads is not None:
        parser.error("--decode-threads works only with --source car")
    if args.command == "dashboard" and (args.frame_timeout or 0) > DASHBOARD_FRAME_TIMEOUT_S:
        parser.error(f"--frame-timeout of the dashboard is at most {DASHBOARD_FRAME_TIMEOUT_S:g} (its guard stops the car then anyway)")
    if args.command in ("sim", *DRIVES):
        in_sim = args.command == "sim" or args.source == "sim"
        if in_sim and args.car != "real" and args.throttle_max is not None:
            parser.error("--throttle-max works only with --car real in the simulator")  # the stock car has no bytes
        args.track, args.car, args.pilot = args.track or "k6", args.car or "stock", args.pilot or "trial"
    # Default names, filled in after parsing because they depend on speed, seed and the simulator options.
    if args.command == "sim" and args.out is None:
        args.out = SIM_OUT / f"demo{sim_tag(args)}_s{args.speed}_seed{args.seed}.mp4"
    if args.command in DRIVES and args.video and args.car_ip not in (None, "127.0.0.1", "localhost"):
        # A recorded video must never steer the real car (a car-day command line with --video added would move it).
        parser.error("--video is a dry run: --car-ip may only be the laptop itself (127.0.0.1)")
    if args.command in DRIVES and args.throttle_max is None:
        from src.world.car import THROTTLE_MAX

        args.throttle_max = THROTTLE_MAX
    if args.command in DRIVES and args.source == "car" and args.decode_threads is None:
        from src.world.car import DECODE_THREADS

        args.decode_threads = DECODE_THREADS  # filled in here so the meta file always says which count a race used
    if args.command in ("sim", *DRIVES) and args.pilot == "trial":
        if args.turn_gas is not None or args.dead_zone is not None:  # they would be ignored, but be in the file name
            parser.error(f"--pilot {args.pilot} does not take --turn-gas or --dead-zone")
    if args.command in DRIVES and args.source == "car" and args.pilot == "real":
        check_real_pilot_on_car(parser, args)
    if args.command in DRIVES and args.source == "car" and args.pilot == "trial":
        check_trial_pilot_on_car(parser, args)
    if args.command == "race" and args.source == "sim" and args.max_frames is None:
        args.max_frames = SIM_MAX_FRAMES
    if args.command == "race" and args.name is None:
        # The seed only matters in the simulator.
        args.name = f"sim{sim_tag(args)}_s{args.speed}_seed{args.seed}" if args.source == "sim" else f"car_s{args.speed}{sim_tag(args)}"
    return args


def sim_world(args: argparse.Namespace):
    """The simulator settings and the track that the options ask for."""
    from src.world.sim.measured_car import MeasuredParams
    from src.world.sim.params import SimParams
    from src.world.sim.track import Track

    changes = {"seed": args.seed}  # a value given on the command line wins over the car's value
    if args.delay_ms is not None:
        changes["cmd_delay_ms"] = args.delay_ms
    if args.car == "real":
        if args.turn_loss is not None:
            changes["turn_loss_low"] = changes["turn_loss_high"] = args.turn_loss
        if args.throttle_max is not None:
            changes["throttle_max"] = args.throttle_max
        params = MeasuredParams(**changes)
    else:
        if args.turn_loss is not None:
            changes["turn_speed_loss"] = args.turn_loss
        params = SimParams(**changes)
    return params, Track(params, name=args.track)


def check_trial_pilot_on_car(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    """Refuse settings the trial pilot cannot use: its speeds are throttle bytes and its steering is fixed."""
    from src.pilot.trial.trial_pilot import SPEED_TURN

    if args.throttle_max != REAL_PILOT_THROTTLE_MAX:
        parser.error(f"--pilot trial needs --throttle-max 0x{REAL_PILOT_THROTTLE_MAX:X} on the car")
    if args.speed < SPEED_TURN:
        parser.error(f"--pilot trial needs --speed {SPEED_TURN} or more (a lower cap cuts the throttle it uses in turns)")


def min_auto_speed(args: argparse.Namespace) -> int:
    """The lowest --speed that the two checks above accept. The phone can not set a lower maximum speed either."""
    from src.pilot.lane_pilot import REAL_CAR_CONTROL
    from src.pilot.trial.trial_pilot import SPEED_TURN

    if args.source == "sim":
        return 0
    return {"trial": SPEED_TURN, "real": math.ceil(REAL_CAR_CONTROL["min_speed"])}.get(args.pilot, 0)


def pilot_with_options(config, turn_gas: float | None = None, dead_zone: float | None = None):
    """LanePilot from config, with the pilot values given on the command line (None = keep the config's value)."""
    from src.pilot.lane_pilot import LanePilot

    changes = {}
    if turn_gas is not None:
        changes["turn_boost_speed"] = turn_gas
    if dead_zone is not None:
        changes["dead_zone_left"] = changes["dead_zone_right"] = dead_zone
    return LanePilot(dataclasses.replace(config, controller=dataclasses.replace(config.controller, **changes)))


def sim_pilot(args: argparse.Namespace):
    """The pilot for the simulator. The measured car is drawn with the car's camera, so it gets the car pilot."""
    if args.car == "real":
        return car_pilot(args.pilot, args.turn_gas, args.dead_zone)
    from src.pilot.ground import CameraModel

    from src.pilot.lane_pilot import LanePilotConfig, real_car_config

    if args.pilot == "trial":
        return trial_pilot(CameraModel())
    # The stock car keeps the default camera: its simulator draws with that pitch, not the car's (D40).
    config = real_car_config(CameraModel()) if args.pilot == "real" else LanePilotConfig()
    return pilot_with_options(config, args.turn_gas, args.dead_zone)


def off_road_line(spans: list[tuple[float, float | None]]) -> str:
    """One line for the console: when the simulated car was off the road."""
    parts = [f"{out:.2f} s- (not back)" if back is None else f"{out:.2f}-{back:.2f} s" for out, back in spans]
    return "off road: " + (", ".join(parts) or "never")


def run_sim(args: argparse.Namespace):
    # Imported here so `python run.py --help` works fast and without OpenCV.
    from src.world.sim.demo import record_demo

    pilot = sim_pilot(args)
    pilot.set_max_speed(args.speed)
    params, track = sim_world(args)
    start = time.time()
    score = record_demo(pilot, args.out, params, max_frames=args.max_frames, track=track)
    # One result line, the same numbers as the benchmark (docs/benchmark.md).
    print(f"video: {args.out}  ({time.time() - start:.0f} s to run)")
    print(f"lap={score.full_lap} lap_time_s={score.lap_time_s} departures={score.departures} "
          f"offroad_s={score.offroad_s:.2f} checkpoints={score.checkpoints_passed}/{score.checkpoints_total} frames={score.frames}")
    return score


def trial_pilot(camera):
    """The final pilot (src/pilot/trial/)."""
    from src.pilot.trial.trial_pilot import TrialPilot

    return TrialPilot(camera)


def car_pilot(kind: str, turn_gas: float | None = None, dead_zone: float | None = None):
    """The pilot with the car camera pitch measured on car day. One camera object for the detector AND the controller,
    so both project the image onto the same floor. kind "trial" = TrialPilot; "real" / "default" = LanePilot settings."""
    from src.pilot.controller import ControllerConfig
    from src.pilot.ground import CameraModel
    from src.pilot.lane_detector import LaneDetectorConfig
    from src.pilot.lane_pilot import LanePilotConfig, real_car_config
    from src.world import car

    cam = CameraModel(pitch_deg=car.CAR_CAMERA_PITCH_DEG)
    if kind == "trial":
        return trial_pilot(cam)
    if kind == "real":
        config = real_car_config(cam)
    else:
        config = LanePilotConfig(detector=LaneDetectorConfig(camera=cam), controller=ControllerConfig(camera=cam))
    return pilot_with_options(config, turn_gas, dead_zone)


def open_drive(args: argparse.Namespace):
    """Pilot, frame source, command sinks and video frame rate for `race` and `dashboard` (sim = None on the car)."""
    if args.source == "sim":
        pilot = sim_pilot(args)
    else:
        pilot = car_pilot(args.pilot, args.turn_gas, args.dead_zone)
    pilot.set_max_speed(args.speed)
    sim = None
    if args.source == "sim":
        from src.world.sim.simulator import SimCommandSink, SimFrameSource, Simulator

        sim = Simulator(*sim_world(args))
        source, sinks, fps = SimFrameSource(sim), [SimCommandSink(sim)], sim.p.control_hz
    else:
        from src.world import car

        # None = D41's default (1.0 s). Longer survives WiFi jumps but the car drives blind for that long.
        timeout_s = args.frame_timeout or car.FRAME_TIMEOUT_S
        # Given to the camera only when it is not the default (temporary A/B test).
        extra = {} if args.decode_threads == car.DECODE_THREADS else {"decode_threads": args.decode_threads}
        if args.video:
            # Dry run without the car: the file plays at its own frame rate, like the camera would.
            source = car.CarFrameSource(url=args.video, pace_fps=True, timeout_s=timeout_s, **extra)
        else:
            source = car.CarFrameSource(url=car.RTSP_URL, timeout_s=timeout_s, **extra)
            print(f"stream backend: {source.backend}; {car.ffmpeg_options_note()}")
            # car.DECODE_THREADS cut the stream delay, so show that they are in effect. getattr: a fake source may not have it.
            threads = getattr(source, "decode_threads", None)  # None = OpenCV does not report it
            note = "unknown" if threads is None else str(threads)
            if threads is not None and threads != args.decode_threads:
                # MEASURED 2026-12-22 (see car.DECODE_THREADS): 12 threads about 0.4 s slower than 2; other counts not measured.
                note += f" (expected {args.decode_threads}: the stream may be about 0.4 s slower)"
            print(f"decoder threads: {note}")
        # A video file: its own rate. The real stream reports 30, but the camera really sends about 26 (MEASURED), so the videos
        # use car.CAR_STREAM_FPS to play at real speed. The summary line at the end shows the rate of the race itself.
        fps = source.fps if args.video else car.CAR_STREAM_FPS
        reported = source.fps
        print(f"fps={fps:g} ({'video file: its own rate' if args.video else f'measured camera rate; the stream reports {reported:g}'}). On car day compare with the camera rate in the last line.")
        # A --video dry run must not drive the real car (the laptop may be on the car WiFi): default to the laptop itself.
        default_ip = "127.0.0.1" if args.video else car.CAR_IP
        sinks = [car.CarCommandSink(args.car_ip or default_ip, args.car_port or car.CONTROL_PORT,
                                    throttle_max=args.throttle_max)]
    return pilot, source, sinks, fps, sim


# The other ways to end the program: the terminal window was closed (SIGHUP, macOS and Linux), `kill` (SIGTERM), Ctrl+Break
# (SIGBREAK, Windows). NOT covered: closing the console window on Windows. As far as we know Windows ends the program as soon
# as Python has noted that signal, before our code runs (not tested), so close the dashboard by its button or by Ctrl+C.
END_SIGNALS = ("SIGHUP", "SIGTERM", "SIGBREAK")


def on_end_signals(handler) -> None:
    for name in END_SIGNALS:
        if hasattr(signal, name):  # each system has only some of them
            signal.signal(getattr(signal, name), handler)


def end_like_ctrl_c() -> None:
    """Without this, these signals end the program at once and the car keeps its last command."""
    on_end_signals(signal.default_int_handler)  # it raises KeyboardInterrupt


def run_dashboard(args: argparse.Namespace) -> None:
    """Serve the control page and drive from it until Ctrl+C or the page's close button."""
    import threading
    import webbrowser

    from src.world import car
    from src.world.dashboard.camera import open_camera
    from src.world.dashboard.drive import DriveControl
    from src.world.dashboard.phone import PhoneAccess, network_addresses
    from src.world.dashboard.server import DashboardServer, close_older
    from src.world.dashboard.session import DashboardSession, DriveRecording
    from src.world.race_log import git_state

    git = git_state(ROOT)
    addresses = network_addresses(args.car_ip or car.CAR_IP) if args.phone else []
    if args.phone and not addresses:
        raise ConnectionError("--phone: this computer has no network address. Connect it to the WiFi that the phone uses, then try again")
    if args.source == "car" and args.frame_timeout is None:
        args.frame_timeout = DASHBOARD_FRAME_TIMEOUT_S
    if close_older(args.port):
        print("closed the older dashboard")
    live = args.source == "car" and not args.video
    if live:
        pilot = car_pilot(args.pilot, args.turn_gas, args.dead_zone)
        pilot.set_max_speed(args.speed)
        sinks = [car.CarCommandSink(args.car_ip or car.CAR_IP, args.car_port or car.CONTROL_PORT, throttle_max=args.throttle_max)]
        fps = car.CAR_STREAM_FPS

        def open_source():  # in the background and again after a loss, so the page opens even when the car is off
            return open_camera(args.frame_timeout, args.decode_threads)
    else:
        pilot, source, sinks, fps, sim = open_drive(args)

        def open_source():
            return source
    options = {key: value for key, value in vars(args).items() if not (args.source == "car" and key in SIM_OPTIONS)}
    options["video"] = Path(args.video) if args.video else None
    throttle_max = args.throttle_max if args.source == "car" or args.car == "real" else None

    def record(mode: str, speed: int):
        return DriveRecording(args.out, mode, speed, fps, pilot, throttle_max, options, git)

    control = DriveControl(manual_speed=min(args.speed, 30), auto_speed=args.speed, auto_min=min_auto_speed(args))
    session = DashboardSession(
        open_source, pilot, sinks, control, reconnect=live,
        record=None if args.no_record else record,
        urgent_sink=sinks[0] if isinstance(sinks[0], car.CarCommandSink) else None,
        pace_s=1 / fps if args.source == "sim" else 0.0)
    phone = PhoneAccess() if args.phone else None
    try:
        server = DashboardServer(session, args.port, info={"source": args.source, "pilot": args.pilot}, phone=phone)
    except OSError as error:
        for sink in sinks:
            sink.close()
        raise ConnectionError(f"cannot open port {args.port} (another program uses it; try --port 8001): {error}") from error
    loop = threading.Thread(target=session.run, name="dashboard-loop")
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    try:
        end_like_ctrl_c()
        loop.start()
        print(f"dashboard: {url}  (close it with the button on the page or Ctrl+C)")
        if phone is not None:
            print("phone, on the same WiFi: " + "  or  ".join(f"http://{a}:{args.port}/" for a in addresses))
            print(f"phone code (new for every run): {phone.code}", flush=True)
        if not args.no_browser:
            webbrowser.open(url)
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        print("dashboard stopped by Ctrl+C")
    finally:
        on_end_signals(signal.SIG_IGN)  # a closing terminal may signal twice: the second one must not cut the STOP
        session.stop("dashboard closed")
        session.close()
        if loop.ident is not None:  # None = Ctrl+C came before the loop started
            loop.join()
        server.server_close()


def run_race_cmd(args: argparse.Namespace) -> int:
    """Run one race and record it (D22). Returns the number of frames the pilot processed."""
    # Imported here, like in run_sim, so `--help` stays fast.
    from src.world.race import RaceRecorder, run_race
    from src.world.race_log import RaceMeta, Telemetry, git_state, new_race_dir

    git = git_state(ROOT)  # before the camera opens: git takes a moment
    pilot, source, sinks, fps, sim = open_drive(args)
    if args.source == "car":
        source = TimeLimitedSource(source, CAR_RACE_SECONDS)  # always on the car; --max-frames can only end earlier
    # One folder per race, files named like it: <date>_<name>/<date>_<name>.csv, ..._original.mp4, ..._overlay.mp4,
    # ..._telemetry.csv, ..._meta.json (D22). A name used before gets _2, so no race is overwritten.
    folder = new_race_dir(args.out, f"{date.today().isoformat()}_{args.name}")
    name = folder.name
    from src.pilot.race_csv import CsvCommandSink  # A's CSV log: one row per frame of the original video (D4)

    # After the car/sim sink on purpose: sinks close in this order, so the car gets STOP before any file closes.
    sinks.append(CsvCommandSink(folder, name))
    # Bytes only where a car gets them: the real car and the measured car of the simulator.
    throttle_max = args.throttle_max if args.source == "car" or args.car == "real" else None
    recorder = RaceRecorder(folder, name, fps=fps,
                            telemetry=Telemetry(folder / f"{name}_telemetry.csv", pilot, throttle_max))
    options = {key: value for key, value in vars(args).items()
               if not (args.source == "car" and key in SIM_OPTIONS)}  # on the car they are only filled-in defaults
    options["video"] = Path(args.video) if args.video else None  # a Path: the meta file keeps only its name
    meta = RaceMeta(folder / f"{name}_meta.json", name, options, git)
    end_reason = "error"
    # A race does not stop when the car leaves the road: it runs until Ctrl+C, the time limit or max_frames.
    try:
        try:
            frames = run_race(source, pilot, sinks, recorder, max_frames=args.max_frames)
        except KeyboardInterrupt as interrupt:
            # Ctrl+C is a normal way to end a race by hand: run_race has already sent STOP and closed the files, so print the
            # same summary as after a normal end (no stack trace) and keep the exit clean.
            frames = recorder.stats()["processed"]
            print("race stopped by Ctrl+C")
            # A second Ctrl+C may have cut a close() short (the car's STOP burst). Close again: a sink that is already closed does nothing.
            for sink in sinks:
                try:
                    sink.close()
                except BaseException as error:
                    print(f"close again failed: {error!r}", file=sys.stderr)
            # Ctrl+C that arrives while a pilot error is being handled would hide it: show the error that was on its way.
            context = interrupt.__context__
            if context is not None and not isinstance(context, KeyboardInterrupt):
                print(f"error before Ctrl+C: {context!r}", file=sys.stderr)
            end_reason = "Ctrl+C"
        else:
            full = args.max_frames is not None and frames >= args.max_frames
            end_reason = getattr(source, "stop_reason", None) or ("max frames" if full else "source ended")
    except BaseException as error:
        end_reason = f"error: {type(error).__name__}"  # the type only: a message may hold a full path
        raise
    finally:
        meta.finish(end_reason, recorder)
    reason = getattr(source, "stop_reason", None)  # only the car source has one
    if reason:
        print(f"race ended: {reason} (STOP sent)")
    if args.source == "sim":
        from src.world.sim.loop import offroad_spans

        print(off_road_line(offroad_spans(sim.track, sim.path, fps)))  # a race keeps going off the road, so say when
    print(f"original: {recorder.original_path}\noverlay:  {recorder.overlay_path}\nframes={frames}")
    print(recorder.summary_line())  # skipped frames, loop rate and disk waits: what the CSV alone cannot show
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
    if args.command == "dashboard":
        return run_dashboard(args)
    if args.command == "probe":
        from src.world import car

        return car.probe(args.steer, args.throttle, args.seconds, args.car_ip or car.CAR_IP, args.car_port or car.CONTROL_PORT)


if __name__ == "__main__":
    main()
