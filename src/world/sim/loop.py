"""Drive loop for tests and benchmarks: a pilot drives the simulator and the run is scored."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

from src.common import Pilot

from .lap import LapTracker
from .simulator import SimCommandSink, SimFrameSource, Simulator


@dataclass
class RunScore:
    frames: int = 0
    distance_cm: float = 0.0
    time_s: float = 0.0
    offroad_s: float = 0.0
    first_off_cm: float | None = None  # distance driven when the car first left the road
    checkpoints_passed: int = 0
    full_lap: bool = False
    lap_time_s: float | None = None
    line_found_frames: int = 0  # frames where the pilot saw the line

    def as_dict(self) -> dict:
        return asdict(self)


def drive(sim: Simulator, pilot: Pilot, max_frames: int = 2000, stop_off_road_s: float = 0.75) -> RunScore:
    """Run until max_frames, a full lap, or the car has been off the road for stop_off_road_s."""
    hz = sim.p.control_hz
    source, sink = SimFrameSource(sim), SimCommandSink(sim)
    lap = LapTracker(sim.track)
    score = RunScore()
    off_run = 0
    pilot.reset()
    for _ in range(max_frames):
        frame = source.latest()
        if frame is None:
            break
        out = pilot.process(frame)
        px, py, _ = sim.path[-1]
        sink.send(out.command, frame)
        x, y, _ = sim.path[-1]
        score.frames += 1
        score.time_s = score.frames / hz
        score.distance_cm += math.hypot(x - px, y - py)
        score.line_found_frames += bool(out.line_found)
        lap.update(x, y, score.time_s)
        if lap.done:
            break
        if sim.track.on_road(x, y):
            off_run = 0
        else:
            off_run += 1
            score.offroad_s += 1 / hz
            if score.first_off_cm is None:
                score.first_off_cm = score.distance_cm
            if off_run >= stop_off_road_s * hz:
                break
    sink.close()
    score.checkpoints_passed, score.full_lap, score.lap_time_s = lap.passed, lap.done, lap.lap_time_s
    return score
