"""Steering and speed controller: lane estimate -> Command (D17, D18, D13).

KISS, in image space (no camera calibration needed):

* **Target point.** Walk along the detected path (yellow line) from the car (bottom of the image)
  for ``lookahead`` x image height pixels: that point is the target, like pure pursuit. A longer
  path walk "sees" the curve earlier. With latency (video lag), the look-ahead grows with the speed:
  the car keeps moving while the old image is processed, so we aim further ahead.
* **Steering (D17).** ``steer = kp * e + kh * heading + kd * de/dt`` where ``e`` is the horizontal
  offset of the target point (-1 = left edge, +1 = right edge) and ``heading`` the direction of the
  path at the target point (-1 = going horizontally left, 0 = straight up, +1 = right).
  ``wheel = 50 + 50 * steer``, clamped, then a small deadband, exponential smoothing and a maximum
  change per SECOND (D18): it uses the frame timestamps, so it behaves the same at 10 or 30 fps.
* **Speed (D17).** ``max_speed`` (can be changed at runtime by the web app, D5) reduced when the wheel
  is turned, when the path bends ahead (curvature) and when the detection is not sure (confidence);
  never below ``min_speed`` while following, never negative (R15). Speeding up is gradual, slowing
  down is fast.
* **Line lost (D13, as validated by Ron 2026-12-02).** State machine FOLLOW -> SEARCH -> STOPPED -> FOLLOW.
  The controller remembers on which side the line was going (sign of the last steering). When the
  line is lost it SEARCHes: wheel turned clearly towards that side, slow ``search_speed``, for
  ``search_s``. Line back during the search -> FOLLOW again, smoothly. Still lost after ``search_s``
  -> STOPPED (speed 0, never reverse). Restart only when the line has been seen continuously for
  ``resume_s`` (one or two lucky frames are not enough), from ``restart_speed`` with the normal gentle
  acceleration. With ``latch_stop`` it stays stopped until :meth:`LaneController.reset` (= Start).
  The emergency stop of the web app is NOT handled here: it is WORLD's job (latched, needs Start).

Every number lives in :class:`ControllerConfig` (one place to tune, D3/D20).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from src.common import Command
from src.pilot.lane_detector import LaneEstimate

FOLLOW = "FOLLOW"  # line seen, normal driving
SEARCH = "SEARCH"  # line lost for a short time: turn towards the side where it went, slowly
STOPPED = "STOPPED"  # line lost for too long: speed 0 (automatic stop)


@dataclass
class ControllerConfig:
    """Tunable controller parameters (defaults chosen on the lecturer's videos; tuned later in the sim, D20)."""

    # --- target point on the path ---
    lookahead: float = 0.45  # path length walked from the car to the target, in image heights
    lookahead_latency_gain: float = 1.0  # extra look-ahead (image heights) per second of latency at 100 % speed
    latency_s: float = 0.10  # measured end-to-end latency (frame captured -> command applied), seconds
    camera_center: float = 0.5  # image column (fraction of width) under the car's centre: the car drives
    #                             ON the dashed line (D1). Only change it to correct an off-centre camera.
    heading_rows: float = 0.15  # the path direction is measured over this length (image heights) at the target

    # --- steering (D17): steer = kp*e + kh*heading + kd*de/dt, wheel = 50 + 50*steer ---
    kp: float = 1.0  # gain on the horizontal offset of the target point
    kh: float = 0.5  # gain on the direction of the path at the target point
    kd: float = 0.02  # gain on the rate of change of the offset (per second); damps oscillations
    deadband: float = 1.0  # wheel points around 50 that are treated as "straight" (avoid jitter)
    wheel_min: int = 0  # steering limits (narrow them if the real car's servo needs it)
    wheel_max: int = 100
    smoothing_tau: float = 0.06  # s; time constant of the exponential smoothing of the wheel (0 = none)
    max_wheel_rate: float = 250.0  # wheel points per second (10 points per frame at 25 fps, D18)

    # --- speed (D17) ---
    max_speed: float = 60.0  # % ; also settable at runtime (web app, D5)
    min_speed: float = 20.0  # % ; slowest speed while following the line (the car must keep moving)
    k_steer_slow: float = 0.6  # speed reduction per unit of |wheel - 50| / 50
    k_curve_slow: float = 0.4  # speed reduction per unit of path bend ahead (90 degrees = 1)
    low_confidence_speed: float = 0.6  # speed factor when confidence -> 0 (1.0 at full confidence)
    accel: float = 60.0  # max speed increase, % per second (gradual start, D18)
    decel: float = 250.0  # max speed decrease, % per second (slowing down is allowed to be fast)

    # --- line lost: SEARCH then STOPPED (D13) ---
    search_s: float = 1.0  # search for the line this long, then stop
    search_speed: float = 20.0  # % ; slow speed while searching (never faster than when the line was lost)
    search_turn: float = 30.0  # wheel points from 50 towards the side of the line (30 -> wheel 20 or 80)...
    search_push: float = 10.0  # ...or the last wheel pushed this much further, whichever turns more
    side_deadband: float = 3.0  # |raw wheel - 50| below this does not change the remembered side
    search_reset_s: float = 0.2  # the line must be seen this long before a new loss starts a fresh search
    #                              and before it may change the remembered side (one false detection
    #                              neither gives another full search_s nor flips the search side)
    # --- restart after an automatic stop ---
    resume_s: float = 0.5  # line seen continuously this long before moving again
    restart_speed: float = 15.0  # % ; speed to start from, then the normal accel ramp
    latch_stop: bool = False  # True: after an automatic stop stay stopped until reset() (Start again)

    # --- timing ---
    nominal_dt: float = 0.04  # s; used for the first frame and when timestamps do not advance
    max_dt: float = 0.2  # s; longer gaps are clipped (no huge jumps after a pause)

    def __post_init__(self) -> None:
        if not 0 <= self.wheel_min < 50 < self.wheel_max <= 100:
            raise ValueError("need 0 <= wheel_min < 50 < wheel_max <= 100")
        if not 0 <= self.min_speed <= self.max_speed <= 100:
            raise ValueError("need 0 <= min_speed <= max_speed <= 100")
        if self.lookahead <= 0 or self.search_s < 0 or self.resume_s < 0:
            raise ValueError("need lookahead > 0, search_s >= 0 and resume_s >= 0")
        if not 0 <= self.search_speed <= 100 or not 0 <= self.restart_speed <= 100:
            raise ValueError("search_speed and restart_speed must be in 0..100")


@dataclass(frozen=True)
class ControlDebug:
    """What the controller computed for the last frame (overlay status line, CSV, tests)."""

    state: str
    offset: float = 0.0  # e, horizontal offset of the target point (-1..1)
    heading: float = 0.0  # path direction at the target (-1..1)
    bend: float = 0.0  # path bend ahead (0 = straight, 1 = 90 degrees)
    raw_wheel: float = 50.0  # wheel before smoothing / rate limit
    target: tuple[int, int] | None = None  # target point in the image


def _clip(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def _point_at_length(pts: list[tuple[float, float]], length: float) -> tuple[tuple[float, float], int]:
    """Point at path length ``length`` from the first point (last point if the path is shorter)."""
    walked = 0.0
    for i, ((x0, y0), (x1, y1)) in enumerate(zip(pts, pts[1:])):
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg > 0 and walked + seg >= length:
            t = (length - walked) / seg
            return (x0 + t * (x1 - x0), y0 + t * (y1 - y0)), i + 1
        walked += seg
    return pts[-1], len(pts) - 1


def _direction(p: tuple[float, float], q: tuple[float, float]) -> float:
    """Angle of p->q from 'straight up' in the image, radians (+ = towards the right)."""
    dx, dy = q[0] - p[0], q[1] - p[1]
    if dx == 0 and dy == 0:
        return 0.0
    return math.atan2(dx, -dy)


class LaneController:
    """Stateful controller: call :meth:`update` once per frame, :meth:`reset` before each run."""

    def __init__(self, config: ControllerConfig | None = None) -> None:
        self.config = config or ControllerConfig()
        self.max_speed = float(self.config.max_speed)
        self.reset()

    # ------------------------------------------------------------------ public API
    def reset(self) -> None:
        """Forget everything: wheel straight, car stopped, no history."""
        self.state = FOLLOW
        self.debug = ControlDebug(FOLLOW)
        self._wheel = 50.0  # smoothed wheel (float, rounded only for the Command)
        self._speed = 0.0  # current speed (starts stopped, ramps up)
        self._last_t: float | None = None
        self._last_e: float | None = None
        self._lost_since: float | None = None  # start of the current search (None = no pending loss)
        self._seen_since: float | None = None  # first frame of the current run of frames with the line
        self._speed_at_loss = 0.0
        self._side = 0  # -1 = line went to the left, +1 = right, 0 = unknown

    def set_max_speed(self, percent: float) -> None:
        """Change the speed cap at runtime (web app, D5). Clamped to 0..100."""
        self.max_speed = _clip(float(percent), 0.0, 100.0)

    def update(self, estimate: LaneEstimate, timestamp: float, width: int, height: int) -> Command:
        """Command for one frame. ``timestamp`` in seconds, ``width``/``height`` of the original image."""
        cfg = self.config
        dt = cfg.nominal_dt if self._last_t is None else timestamp - self._last_t
        if dt <= 0:
            dt = cfg.nominal_dt
        dt = min(dt, cfg.max_dt)
        self._last_t = timestamp

        usable = estimate.found and len(estimate.points) >= 2
        if usable:
            if self._seen_since is None:
                self._seen_since = timestamp
            self._follow(estimate, timestamp, dt, width, height)
        else:
            self._seen_since = None
            self._lost(timestamp, dt)
        return Command(int(round(_clip(self._wheel, 0, 100))), int(round(_clip(self._speed, 0, 100))))

    # ------------------------------------------------------------------ line seen
    def _follow(self, est: LaneEstimate, t: float, dt: float, width: int, height: int) -> None:
        cfg = self.config
        seen_for = t - (self._seen_since if self._seen_since is not None else t)
        restarting = False
        if self.state == STOPPED:
            if cfg.latch_stop or seen_for < cfg.resume_s:
                # Stopped: keep the speed at 0 but already aim the wheel, so the restart is clean.
                raw = self._steering(est, width, height)[0]
                self._steer_towards(raw, dt)
                self._speed = 0.0
                self.debug = replace(self.debug, state=STOPPED, raw_wheel=raw)
                return
            restarting = True
        recovering = self.state != FOLLOW
        self.state = FOLLOW
        if seen_for >= cfg.search_reset_s or restarting:
            self._lost_since = None  # the line is back for good: a new loss starts a fresh search

        raw, e, heading, bend, target = self._steering(est, width, height)
        if recovering:
            self._last_e = None
        de = 0.0 if self._last_e is None else (e - self._last_e) / dt
        self._last_e = e
        raw = _clip(raw + 50.0 * cfg.kd * de, cfg.wheel_min, cfg.wheel_max)
        if abs(raw - 50.0) >= cfg.side_deadband and (seen_for >= cfg.search_reset_s or self._side == 0):
            # Where the line is going: searched there if it is lost. Only a line seen for a while counts,
            # so one false detection just before a loss cannot send the search the wrong way.
            self._side = 1 if raw > 50.0 else -1
        self._steer_towards(raw, dt)

        turn = abs(self._wheel - 50.0) / 50.0
        factor = max(0.0, 1.0 - cfg.k_steer_slow * turn - cfg.k_curve_slow * bend)
        conf = _clip(est.confidence, 0.0, 1.0)
        factor *= cfg.low_confidence_speed + (1.0 - cfg.low_confidence_speed) * conf
        cap = self.max_speed
        target_speed = _clip(cap * factor, min(cfg.min_speed, cap), cap)
        if restarting:
            self._speed = min(cfg.restart_speed, target_speed)  # restart from a low speed, then ramp up
        self._ramp_speed(target_speed, dt)
        self.debug = ControlDebug(FOLLOW, e, heading, bend, raw, (int(round(target[0])), int(round(target[1]))))

    def _steering(
        self, est: LaneEstimate, width: int, height: int
    ) -> tuple[float, float, float, float, tuple[float, float]]:
        """Raw wheel (without the derivative term), offset e, heading, bend and target point."""
        cfg = self.config
        pts = [(float(x), float(y)) for x, y in est.points]
        speed_frac = self._speed / 100.0
        look = (cfg.lookahead + cfg.lookahead_latency_gain * cfg.latency_s * speed_frac) * height
        target, idx = _point_at_length(pts, look)
        before, _ = _point_at_length(pts, max(0.0, look - cfg.heading_rows * height))

        half = width / 2.0
        e = (target[0] - cfg.camera_center * width) / half
        heading = _direction(before, target) / (math.pi / 2)
        heading = _clip(heading, -1.0, 1.0)
        bend = abs(_direction(pts[0], pts[min(1, len(pts) - 1)]) - _direction(pts[max(0, len(pts) - 2)], pts[-1]))
        bend = _clip(bend / (math.pi / 2), 0.0, 1.0)

        steer = cfg.kp * e + cfg.kh * heading
        raw = _clip(50.0 + 50.0 * steer, cfg.wheel_min, cfg.wheel_max)
        if abs(raw - 50.0) < cfg.deadband:
            raw = 50.0
        return raw, e, heading, bend, target

    def _steer_towards(self, raw: float, dt: float) -> None:
        cfg = self.config
        alpha = 1.0 if cfg.smoothing_tau <= 0 else 1.0 - math.exp(-dt / cfg.smoothing_tau)
        smoothed = self._wheel + alpha * (raw - self._wheel)
        step = cfg.max_wheel_rate * dt
        self._wheel = _clip(smoothed, self._wheel - step, self._wheel + step)

    # ------------------------------------------------------------------ line lost
    def _lost(self, t: float, dt: float) -> None:
        cfg = self.config
        self._last_e = None
        if self.state == FOLLOW:
            self.state = SEARCH
            self._speed_at_loss = self._speed
            if self._lost_since is None:  # else: line seen only briefly, the previous search goes on
                self._lost_since = t - dt  # the line disappeared at some point since the previous frame
        if self.state == SEARCH:
            lost_for = t - (self._lost_since if self._lost_since is not None else t)
            if lost_for >= cfg.search_s:
                self.state = STOPPED
                self._speed = 0.0  # automatic stop: always a real stop, whatever the decel limit
            else:
                # Turn clearly towards the side where the line went, slowly (never faster than before).
                if self._side != 0:
                    turn = max(cfg.search_turn, abs(self._wheel - 50.0) + cfg.search_push)
                    self._steer_towards(_clip(50.0 + self._side * turn, cfg.wheel_min, cfg.wheel_max), dt)
                self._ramp_speed(min(cfg.search_speed, self._speed_at_loss, self.max_speed), dt)
        else:  # STOPPED
            self._speed = 0.0
        self.debug = ControlDebug(self.state, raw_wheel=self._wheel)

    def _ramp_speed(self, target: float, dt: float) -> None:
        cfg = self.config
        if target > self._speed:
            self._speed = min(target, self._speed + cfg.accel * dt)
        else:
            self._speed = max(target, self._speed - cfg.decel * dt)
