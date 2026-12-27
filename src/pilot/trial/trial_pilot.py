"""Trial pilots. TrialPilot: the trial detector, pure pursuit with the values read from the recording, dash memory
and recovery states. TrialEyesPilot: the trial detector with our current controller, to compare the vision alone."""

from __future__ import annotations

import math

import numpy as np

from src.common import Command, Frame, Pilot, PilotOutput
from src.pilot.controller import LaneController
from src.pilot.ground import CameraModel
from src.pilot.lane_pilot import REAL_CAR_CONTROL, real_car_config
from src.pilot.trial.dash_memory import DashMemory
from src.pilot.trial.lab_detector import LabConfig, LabDetector

SCAN, TRACK, MEMORY, RECOVER, STOPPED = "SCAN", "TRACK", "MEMORY", "RECOVER", "STOPPED"

# Look-ahead on straights / in tight bends, cm. Longer than the recording's 9 / 6.3: with those, a car a little inside
# a bend turned hard the other way and left the road (runs back4-back6). Chosen in the simulator (ESTIMATE).
LOOK_CM, LOOK_TIGHT_CM = 12.0, 8.4
SPEED_TRACK, SPEED_TURN = 40, 56  # % at straight / full lock: bytes 0x95 / 0x98 with --throttle-max 0xA0
WHEEL_RATE = 500.0  # wheel points per second (ESTIMATE; the recording's wheel moves about twice as fast as ours)
LATENCY_S = 0.20  # MEASURED 2026-12-23: 0.12-0.21 s on d1-d3 after the decoder fix
RECOVER_S, RESTART_S = 2.0, 0.5  # ESTIMATE: search this long, then stop; restart after this much line
RECONFIRM_S = 0.2  # a line found again after it was lost must stay this long (one frame may be a shoe; ESTIMATE)
SIDE_DEAD_CM = 2.0  # a line that ends this close to straight ahead has no side: stop instead of turning (ESTIMATE)
TRIM, DEAD_BAND, CURV_PER_POINT = 4.5, 3.7, 0.00153  # the measured steering (src/world/sim/measured_car.py)
LEFT_POINT_SCALE, LEFT_FULL_CURV = 1.25, 1 / 13.6  # full left is byte 0x30 (measured_car.py, same numbers)
_AT_0X40, _AT_FULL = 50 - TRIM - DEAD_BAND, 50 * LEFT_POINT_SCALE - TRIM - DEAD_BAND
_LEFT_POINTS = (0.0, _AT_0X40, _AT_FULL)
_LEFT_CURVS = (0.0, CURV_PER_POINT * _AT_0X40, LEFT_FULL_CURV)


def _speed_cm_s(percent: float) -> float:
    table = REAL_CAR_CONTROL["speed_table_cm_s"]
    return float(np.interp(percent, [p for p, _ in table], [v for _, v in table]))


def _curvature(wheel: float) -> float:
    """1/cm the car drives at this wheel (+ = right)."""
    e = TRIM + (wheel - 50) * (LEFT_POINT_SCALE if wheel < 50 else 1.0)
    points = max(0.0, abs(e) - DEAD_BAND)
    if e >= 0:
        return CURV_PER_POINT * points
    return -float(np.interp(points, _LEFT_POINTS, _LEFT_CURVS))


def _wheel_for(curvature: float) -> float:
    if curvature < 0:
        points = float(np.interp(-curvature, _LEFT_CURVS, _LEFT_POINTS))
    else:
        points = curvature / CURV_PER_POINT
    # The dead band is added gradually over the first 2 points: added at once, a tiny error jumps the wheel by 3.7.
    e = math.copysign(points + DEAD_BAND * min(1.0, points / 2.0), curvature)
    wheel = 50.0 + (e - TRIM) / (LEFT_POINT_SCALE if e < TRIM else 1.0)
    return min(100.0, max(0.0, wheel))


def _ahead(path, distance: float, curvature: float):
    """The path seen from where the car will be after `distance` cm on the given curvature."""
    a = curvature * distance
    if abs(curvature) < 1e-6:
        pf, pr = distance, 0.0
    else:
        pf, pr = math.sin(a) / curvature, (1.0 - math.cos(a)) / curvature
    c, s = math.cos(a), math.sin(a)
    out = [((f - pf) * c + (r - pr) * s, -(f - pf) * s + (r - pr) * c) for f, r in path]
    return [p for p in out if p[0] > 0]


def _extend(path, reach: float):
    """The path continued straight along its last step to `reach` cm, so a short end is not steered at from close by."""
    f, r = path[-1]
    df, dr = (f - path[-2][0], r - path[-2][1]) if len(path) >= 2 else (1.0, 0.0)
    norm = math.hypot(df, dr)
    if norm < 1e-6 or df <= 0:  # no direction, or pointing back: straight ahead
        df, dr, norm = 1.0, 0.0, 1.0
    steps = math.ceil(max(0.0, reach - math.hypot(f, r)))
    return list(path) + [(f + df / norm * i, r + dr / norm * i) for i in range(1, steps + 1)]


def _target(path):
    """The point to steer at: the first point of the path that is the look-ahead distance away."""
    look = LOOK_CM
    if len(path) >= 3:  # a path that turns: look nearer, so the wheel moves earlier and more
        headings = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(path, path[1:])]
        turn = max(abs(math.remainder(h - headings[0], 2 * math.pi)) for h in headings)
        look = LOOK_CM - (LOOK_CM - LOOK_TIGHT_CM) * min(1.0, turn / math.radians(45))
    previous = None
    for f, r in path:
        d = math.hypot(f, r)
        if d >= look:
            if previous is None:
                return f, r
            pf, pr, pd = previous
            s = (look - pd) / max(d - pd, 1e-6)
            return pf + (f - pf) * s, pr + (r - pr) * s
        previous = (f, r, d)
    return path[-1]


class TrialPilot(Pilot):
    def __init__(self, camera: CameraModel | None = None, detector: LabConfig | None = None) -> None:
        self.detector = LabDetector(detector or LabConfig(), camera or CameraModel())
        self.memory = DashMemory(self.detector.spacing_cm)
        self.max_speed = float(SPEED_TURN)
        self.reset()

    def reset(self) -> None:
        self.detector.reset()
        self.memory.reset()
        self.state = SCAN
        self._wheel = 50.0
        self._speed = 0.0
        self._side = 0  # +1 the line went right, -1 left, 0 never seen
        self._last_t: float | None = None
        self._recover_since = 0.0
        self._seen_since: float | None = None
        self._sent: list[tuple[float, float]] = []  # (time, curvature) of the commands still on their way to the car

    def set_max_speed(self, percent: float) -> None:
        self.max_speed = min(100.0, max(0.0, float(percent)))

    def process(self, frame: Frame) -> PilotOutput:
        t = frame.timestamp
        self._sent = [c for c in self._sent if t - c[0] <= LATENCY_S]
        dt = 0.04 if self._last_t is None else min(max(t - self._last_t, 1e-3), 0.2)
        self._last_t = t
        est = self.detector.detect(frame.image)
        self.memory.spacing_cm = self.detector.spacing_cm
        chain = self.detector.chain_ground if est.found else None
        self.memory.update(self.detector.dashes_ground, t, chain=chain)
        self._seen_since = (self._seen_since if self._seen_since is not None else t) if est.found else None

        if not self.detector.calibrated:
            self.state = SCAN
            return self._out(50.0, 0.0, est, dt)
        needed = {STOPPED: RESTART_S, RECOVER: RECONFIRM_S}.get(self.state, 0.0)
        if est.found and t - self._seen_since >= needed:
            self.state = TRACK
            return self._follow(chain, SPEED_TURN, est, dt)
        if self.state == STOPPED:
            return self._out(50.0, 0.0, est, dt)
        remembered = self.memory.path()
        if remembered and self.state in (TRACK, MEMORY):
            self.state = MEMORY
            return self._follow(remembered, SPEED_TRACK, est, dt)
        if self.state != RECOVER:
            self.state, self._recover_since = RECOVER, t
        if self._side == 0 or t - self._recover_since >= RECOVER_S:
            self.state = STOPPED
            return self._out(50.0, 0.0, est, dt)
        return self._out(100.0 if self._side > 0 else 0.0, SPEED_TURN, est, dt)

    def _follow(self, path, speed_limit: int, est, dt: float) -> PilotOutput:
        # Where the car will be after the delay: driven by the commands already sent, not only by the newest one
        # (with only the newest, each command undoes the one before and the wheel flickers).
        flying = [k for _, k in self._sent] or [_curvature(self._wheel)]
        distance = _speed_cm_s(self._speed) * LATENCY_S
        long_enough = _extend(path, LOOK_CM + distance)
        ahead = _ahead(long_enough, distance, sum(flying) / len(flying)) or long_enough
        f, r = _target(ahead)
        self._side = 0 if abs(path[-1][1]) < SIDE_DEAD_CM else (1 if path[-1][1] > 0 else -1)
        wheel = _wheel_for(2.0 * r / max(f * f + r * r, 1e-6))  # the circle through the car and the target
        speed = min(speed_limit, SPEED_TRACK + (SPEED_TURN - SPEED_TRACK) * abs(wheel - (50.0 - TRIM)) / 50.0)  # from the real straight
        return self._out(wheel, speed, est, dt)

    def _out(self, wheel: float, speed: float, est, dt: float) -> PilotOutput:
        step = WHEEL_RATE * dt
        self._wheel = min(self._wheel + step, max(self._wheel - step, wheel))
        self._speed = min(speed, self.max_speed)
        command = Command(wheel=int(round(self._wheel)), speed=int(round(self._speed)))
        self._sent.append((self._last_t, _curvature(command.wheel)))
        return PilotOutput(command, est.points, est.found)


class TrialEyesPilot(Pilot):
    """The trial detector with the current real-car controller, unchanged."""

    def __init__(self, camera: CameraModel | None = None, detector: LabConfig | None = None) -> None:
        camera = camera or CameraModel()
        self.detector = LabDetector(detector or LabConfig(), camera)
        self.controller = LaneController(real_car_config(camera).controller)

    def reset(self) -> None:
        self.detector.reset()
        self.controller.reset()

    def set_max_speed(self, percent: float) -> None:
        self.controller.set_max_speed(percent)

    def process(self, frame: Frame) -> PilotOutput:
        h, w = frame.image.shape[:2]
        est = self.detector.detect(frame.image)
        return PilotOutput(self.controller.update(est, frame.timestamp, w, h), est.points, est.found)
