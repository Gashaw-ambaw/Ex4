"""Drive loop for tests and benchmarks: a pilot drives the simulator and the run is scored."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Callable

import cv2
import numpy as np

from src.common import Frame, Pilot, PilotOutput

from .lap import LapTracker
from .simulator import SimCommandSink, SimFrameSource, Simulator

# The car body seen from its rear axle, cm (the point the simulator moves).
BODY_BACK_CM = 1.6  # ESTIMATE, waits for a ruler measurement
BODY_FRONT_CM = 5.6  # ESTIMATE, waits for a ruler measurement
BODY_HALF_WIDTH_CM = 1.5  # MEASURED with a ruler 2026-12-19: width 3.0 cm (docs/world/car_day.md)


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


def body_over_cm(track, path: list[tuple[float, float, float]]) -> list[float]:
    """For every car position: how far (cm) the worst of its four corners is outside the road; 0 = all inside.
    This sees the light touches that offroad_spans misses, because that one looks at the rear axle only."""
    scale = track.p.px_per_cm
    pad = 20 * scale  # a margin around the mat, so a corner beyond the mat counts as off the road
    road = np.pad(track.road, pad)
    outside = cv2.distanceTransform(1 - road, cv2.DIST_L2, 5)  # pixels to the nearest road pixel, 0 on the road
    height, width = road.shape
    over = []
    for x, y, th in path:
        c, s = math.cos(th), math.sin(th)
        worst = 0.0
        for forward in (-BODY_BACK_CM, BODY_FRONT_CM):
            for right in (-BODY_HALF_WIDTH_CM, BODY_HALF_WIDTH_CM):
                col = int((x + forward * c - right * s) * scale) + pad
                row = int((y + forward * s + right * c) * scale) + pad
                worst = max(worst, float(outside[min(max(row, 0), height - 1), min(max(col, 0), width - 1)]))
        over.append(worst / scale)
    return over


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
