"""Random-conditions benchmark: A's real pilot in the simulator while the delays, the camera height and the steering trim vary.
The defaults of the simulator and the pilot are not changed. Usage: python -m src.world.sim.random_bench [--n 27] [--speed 26]"""

from __future__ import annotations

import argparse
import collections
import dataclasses
import random
import statistics
from typing import Callable

from src.common import Frame, Pilot, PilotOutput

from .loop import drive, offroad_spans
from .measured_car import MeasuredParams  # the simulator then drives MeasuredVehicle
from .simulator import Simulator
from .track import Track

# Ranges, all ESTIMATE around what was measured. Total delay (picture age + command) = 0.4 to 1.1 s.
AGE_S = (0.3, 0.7)  # picture age when it arrives; B measured 0.635 s on their laptop, A's whole loop is 0.43-0.50 s
CMD_MS = (100, 400)  # command to first motion; the simulator's real-car default is 400
CAM_HEIGHT_CM = (2.8, 3.8)  # ruler 3.3 (B), bank card 3.4 (A)
STEER_TRIM = (1.5, 7.5)  # wheel points; measured 4.5 +- 3


@dataclasses.dataclass(frozen=True)
class Case:
    noise_seed: int
    cmd_delay_ms: int
    age_s: float
    cam_height_cm: float
    steer_trim: float


@dataclasses.dataclass(frozen=True)
class Result:
    first_exit_s: float | None
    checkpoints: int
    full_lap: bool


def draw(n: int, seed: int = 1) -> list[Case]:
    """n random cases; the same seed gives the same list, so a pilot change can be compared fairly."""
    rng = random.Random(seed)
    return [Case(i + 1, rng.randint(*CMD_MS), round(rng.uniform(*AGE_S), 3), round(rng.uniform(*CAM_HEIGHT_CM), 2),
                 round(rng.uniform(*STEER_TRIM), 1)) for i in range(n)]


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


def run_case(case: Case, make_pilot: Callable[[], Pilot], track_name: str = "track1", max_s: float = 60.0) -> Result:
    params = MeasuredParams(seed=case.noise_seed, cmd_delay_ms=case.cmd_delay_ms,
                            cam_height_cm=case.cam_height_cm, steer_trim=case.steer_trim)
    sim = Simulator(params, Track(params, name=track_name))
    pilot = OldPicturePilot(make_pilot(), case.age_s, params.control_hz)
    score = drive(sim, pilot, max_frames=int(max_s * params.control_hz))
    spans = offroad_spans(sim.track, sim.path, params.control_hz)
    return Result(spans[0][0] if spans else None, score.checkpoints_passed, score.full_lap)


def summary(results: list[Result]) -> str:
    exits = [r.first_exit_s for r in results if r.first_exit_s is not None]
    exit_text = f"median first exit {statistics.median(exits):.1f} s ({len(exits)} left the road)" if exits else "never left the road"
    return (f"laps {sum(r.full_lap for r in results)}/{len(results)} | {exit_text} | "
            f"median checkpoints {statistics.median(r.checkpoints for r in results):g}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Random delays, camera height and trim in the simulator (nothing is sent anywhere).")
    parser.add_argument("--n", type=int, default=27, help="cases to run")
    parser.add_argument("--seed", type=int, default=1, help="which list of cases (keep it to compare before and after)")
    parser.add_argument("--track", default="track1")
    parser.add_argument("--speed", type=int, default=26)
    args = parser.parse_args(argv)
    import run  # here: run.py builds A's pilot exactly as for the real car

    def make_pilot() -> Pilot:
        pilot = run.car_pilot("real", None, None)
        pilot.set_max_speed(args.speed)
        return pilot

    results = []
    for case in draw(args.n, args.seed):
        r = run_case(case, make_pilot, args.track)
        results.append(r)
        exit_text = f"{r.first_exit_s:.1f} s" if r.first_exit_s is not None else "none"
        print(f"case {case.noise_seed:2d}: cmd {case.cmd_delay_ms} ms, picture {case.age_s:.2f} s, camera {case.cam_height_cm} cm, "
              f"trim {case.steer_trim} -> first exit {exit_text}, {r.checkpoints} checkpoints{', LAP' if r.full_lap else ''}", flush=True)
    print(summary(results))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
