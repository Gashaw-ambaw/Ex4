"""Drive loop for tests and benchmarks: a pilot drives the simulator and the run is scored."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Callable

from src.common import Frame, Pilot, PilotOutput

from .lap import LapTracker
from .simulator import SimCommandSink, SimFrameSource, Simulator


@dataclass
class RunScore:
    """The result of one run. Every field is filled in by drive() below."""

    frames: int = 0
    distance_cm: float = 0.0
    time_s: float = 0.0
    offroad_s: float = 0.0  # total time the car spent off the road
    first_off_cm: float | None = None  # distance driven when the car first left the road
    checkpoints_passed: int = 0
    checkpoints_total: int = 0  # how many checkpoints the track has (printed as passed/total)
    full_lap: bool = False
    lap_time_s: float | None = None
    line_found_frames: int = 0  # frames where the pilot saw the line
    departures: int = 0  # times the car went from on the road to off the road (D38: checked with Track.on_road)

    def as_dict(self) -> dict:
        return asdict(self)


def offroad_spans(track, path: list[tuple[float, float, float]], hz: int) -> list[tuple[float, float | None]]:
    """When the car was off the road: (time it left, time it came back or None), in seconds.
    path[i] is the car position after i control steps (Simulator.path)."""
    spans: list[tuple[float, float | None]] = []
    off = False
    for i, (x, y, _) in enumerate(path):
        if track.on_road(x, y):
            if off:
                spans[-1] = (spans[-1][0], i / hz)
            off = False
        elif not off:
            spans.append((i / hz, None))
            off = True
    return spans


def drive(
    sim: Simulator,
    pilot: Pilot,
    max_frames: int = 2000,
    stop_off_road_s: float = 0.75,
    on_step: Callable[[Frame, PilotOutput, Simulator], None] | None = None,
) -> RunScore:
    """Run until max_frames, a full lap, or the car has been off the road for stop_off_road_s.

    on_step (optional) is called after each step, e.g. to record a demo video. It does not change the score.
    """
    hz = sim.p.control_hz
    source, sink = SimFrameSource(sim), SimCommandSink(sim)
    lap = LapTracker(sim.track)
    score = RunScore(checkpoints_total=len(sim.track.checkpoints))
    off_run = 0  # frames in a row off the road
    pilot.reset()
    for _ in range(max_frames):
        # One step: camera frame in, pilot decides, command goes to the simulated car.
        frame = source.latest()
        if frame is None:
            break
        out = pilot.process(frame)
        px, py, _ = sim.path[-1]
        sink.send(out.command, frame)
        if on_step is not None:
            on_step(frame, out, sim)
        x, y, _ = sim.path[-1]
        # Score this step: time, distance, lap progress.
        score.frames += 1
        score.time_s = score.frames / hz
        score.distance_cm += math.hypot(x - px, y - py)
        score.line_found_frames += bool(out.line_found)
        lap.update(x, y, score.time_s)
        if lap.done:
            break
        # Off-road check: count departures and time off the road, stop the run if it lasts too long.
        if sim.track.on_road(x, y):
            off_run = 0
        else:
            off_run += 1
            if off_run == 1:  # first frame off the road = one departure
                score.departures += 1
            score.offroad_s += 1 / hz
            if score.first_off_cm is None:
                score.first_off_cm = score.distance_cm
            if off_run >= stop_off_road_s * hz:
                break
    sink.close()
    score.checkpoints_passed, score.full_lap, score.lap_time_s = lap.passed, lap.done, lap.lap_time_s
    return score
