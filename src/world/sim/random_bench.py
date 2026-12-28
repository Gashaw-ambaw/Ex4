"""Random-conditions benchmark: a car pilot in the simulator, in both directions, while the car itself varies (delay, camera,
steering, speed). It reports laps and how far the car body goes over the road edge. Usage: python -m src.world.sim.random_bench [--n 8]"""

from __future__ import annotations

import argparse
import collections
import concurrent.futures
import dataclasses
import os
import random
import statistics
from typing import Callable

from src.common import Frame, Pilot, PilotOutput

from .loop import body_over_cm, drive, offroad_spans
from .measured_car import MeasuredParams  # the simulator then drives MeasuredVehicle
from .night_bench import RACE_THROTTLE_MAX
from .simulator import Simulator
from .track import Track

# The ranges are ESTIMATE, around what was measured. Loop delay = picture age + command delay = 0.13 to 0.33 s.
AGE_S = (0.0, 0.1)  # picture age when it arrives; the whole loop measured 0.21-0.23 s (loop_lag, 2026-12-25; tool removed, see docs/world/car_day.md)
CMD_MS = (130, 230)  # command to first motion
CAM_HEIGHT_CM = (2.8, 3.8)  # ruler 3.3 (B), bank card 3.4 (A)
CAM_PITCH_DEG = (-3.4, -1.0)  # the car camera measured -2.3
STEER_TRIM = (1.5, 7.5)  # wheel points; measured 4.5 +- 3
LEFT_RADIUS_CM = (13.2, 14.8)  # full left (byte 0x30); measured 13.6 and 14.7
SPEED_SCALE = (0.85, 1.25)  # times the speed table, about 18 to 26 cm/s (ESTIMATE); the car drove 19 to 25 on road1
CAM_AHEAD_CM = 3.5  # camera in front of the rear axle, MEASURED with a ruler; the same for every case


@dataclasses.dataclass(frozen=True)
class Case:
    noise_seed: int
    cmd_delay_ms: int
    age_s: float
    cam_height_cm: float
    steer_trim: float
    cam_pitch_deg: float
    left_radius_cm: float
    speed_scale: float


@dataclasses.dataclass(frozen=True)
class Result:
    first_exit_s: float | None  # the rear axle left the road (D38)
    checkpoints: int
    full_lap: bool
    lap_time_s: float | None = None
    departures: int = 0
    body_max_cm: float = 0.0  # how far the worst corner of the car got outside the road
    body_share: float = 0.0  # part of the run with any corner outside


def draw(n: int, seed: int = 1) -> list[Case]:
    """n random cases; the same seed gives the same list, so a pilot change can be compared fairly."""
    rng = random.Random(seed)
    speed_rng = random.Random(f"speed {seed}")  # its own list, so the other values of a seed stay as they were
    return [Case(i + 1, rng.randint(*CMD_MS), round(rng.uniform(*AGE_S), 3), round(rng.uniform(*CAM_HEIGHT_CM), 2),
                 round(rng.uniform(*STEER_TRIM), 1), round(rng.uniform(*CAM_PITCH_DEG), 1),
                 round(rng.uniform(*LEFT_RADIUS_CM), 1), round(speed_rng.uniform(*SPEED_SCALE), 2)) for i in range(n)]


def car_params(case: Case) -> MeasuredParams:
    """The simulated car of one case; the pilot is not told any of these numbers."""
    return MeasuredParams(seed=case.noise_seed, cmd_delay_ms=case.cmd_delay_ms, cam_height_cm=case.cam_height_cm,
                          cam_pitch_deg=case.cam_pitch_deg, steer_trim=case.steer_trim,
                          left_full_radius_cm=case.left_radius_cm, cam_ahead_cm=CAM_AHEAD_CM, throttle_max=RACE_THROTTLE_MAX,
                          speed_scale=case.speed_scale)


def make_pilot(kind: str, speed: int) -> Pilot:
    """The pilot as run.py builds it for the real car."""
    import run  # here: importing run.py at the top would be a circle

    pilot = run.car_pilot(kind, None, None)
    pilot.set_max_speed(speed)
    return pilot


class OldPicturePilot(Pilot):
    """Gives the inner pilot a picture that is age_s old (the simulator camera itself has no delay)."""

    def __init__(self, inner: Pilot, age_s: float, hz: float) -> None:
        self.inner = inner
        self._pictures: collections.deque = collections.deque(maxlen=round(age_s * hz) + 1)

    def process(self, frame: Frame) -> PilotOutput:
        self._pictures.append(frame.image)
        return self.inner.process(dataclasses.replace(frame, image=self._pictures[0]))

    def reset(self) -> None:
        self._pictures.clear()
        self.inner.reset()


def run_case(case: Case, make_pilot: Callable[[], Pilot], track_name: str = "road1", max_s: float = 30.0,
             reverse: bool = False) -> Result:
    params = car_params(case)
    track = Track(params, name=track_name)
    sim = Simulator(params, track.reversed() if reverse else track)
    pilot = OldPicturePilot(make_pilot(), case.age_s, params.control_hz)
    score = drive(sim, pilot, max_frames=int(max_s * params.control_hz))
    spans = offroad_spans(sim.track, sim.path, params.control_hz)
    over = body_over_cm(sim.track, sim.path)
    return Result(spans[0][0] if spans else None, score.checkpoints_passed, score.full_lap, score.lap_time_s, score.departures,
                  round(max(over), 1), sum(o > 0 for o in over) / len(over))


def _job(job: tuple) -> Result:
    """One run in a worker process (the arguments must be plain values)."""
    case, kind, speed, track_name, direction, max_s = job
    return run_case(case, lambda: make_pilot(kind, speed), track_name, max_s, reverse=direction == "rev")


def run_cases(cases: list[Case], kind: str, speed: int, track_name: str, directions: list[str], max_s: float,
              workers: int) -> list[tuple[str, Case, Result]]:
    """Every case in every direction, in order. The result does not depend on the number of workers."""
    jobs = [(c, kind, speed, track_name, d, max_s) for d in directions for c in cases]
    if workers <= 1:
        results = [_job(j) for j in jobs]
    else:
        os.environ.setdefault("OMP_NUM_THREADS", "1")  # the workers inherit it: one thread each, no crowding
        with concurrent.futures.ProcessPoolExecutor(workers) as pool:
            results = list(pool.map(_job, jobs))
    return [(j[4], j[0], r) for j, r in zip(jobs, results)]


def summary(results: list[Result]) -> str:
    exits = [r.first_exit_s for r in results if r.first_exit_s is not None]
    exit_text = f"median first exit {statistics.median(exits):.1f} s ({len(exits)} left the road)" if exits else "never left the road"
    times = [r.lap_time_s for r in results if r.full_lap and r.lap_time_s is not None]
    lap_text = f"median lap {statistics.median(times):.1f} s" if times else "no lap time"
    return (f"laps {sum(r.full_lap for r in results)}/{len(results)} | {lap_text} | {exit_text} | "
            f"median checkpoints {statistics.median(r.checkpoints for r in results):g} | "
            f"body over the edge in {sum(r.body_max_cm > 0 for r in results)}/{len(results)}, "
            f"worst {max(r.body_max_cm for r in results):.1f} cm, median time over {statistics.median(r.body_share for r in results):.0%}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Random cars in the simulator (nothing is sent anywhere).")
    parser.add_argument("--n", type=int, default=8, help="random cars to run, each in every direction")
    parser.add_argument("--seed", type=int, default=1, help="which list of cars (keep it to compare before and after)")
    parser.add_argument("--pilot", choices=("trial", "trial-eyes", "real"), default="trial")
    parser.add_argument("--track", default="road1")
    parser.add_argument("--speed", type=int, default=56)
    parser.add_argument("--direction", choices=("both", "fwd", "rev"), default="both")
    parser.add_argument("--max-s", type=float, default=30.0, help="seconds per run")
    parser.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) // 2), help="runs at the same time")
    args = parser.parse_args(argv)
    directions = ["fwd", "rev"] if args.direction == "both" else [args.direction]

    results = run_cases(draw(args.n, args.seed), args.pilot, args.speed, args.track, directions, args.max_s, args.workers)
    for direction, case, r in results:
        lap = f"LAP {r.lap_time_s:.1f} s" if r.full_lap else f"no lap ({r.checkpoints} checkpoints)"
        exit_text = f"left the road at {r.first_exit_s:.1f} s" if r.first_exit_s is not None else "stayed on the road"
        print(f"{direction} car {case.noise_seed:2d}: cmd {case.cmd_delay_ms} ms, picture {case.age_s:.2f} s, "
              f"camera {case.cam_height_cm} cm {case.cam_pitch_deg} deg, trim {case.steer_trim}, left R {case.left_radius_cm}, speed x{case.speed_scale} -> "
              f"{lap}, {exit_text}, body over max {r.body_max_cm:.1f} cm ({r.body_share:.0%} of time)")
    for direction in directions:
        print(f"{args.pilot} {direction}: {summary([r for d, _, r in results if d == direction])}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
