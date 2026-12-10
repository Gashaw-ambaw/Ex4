"""Steering and speed controller: lane estimate -> Command (see docs/pilot/controller_notes.md).

KISS pure pursuit on the floor (the textbook path follower for car-like robots):

* **Floor coordinates.** Each point of the detected path (yellow line) is projected from the image onto
  the floor with the camera height, pitch, field of view and lens values of D37 (``ground.py``), in cm
  ahead of / to the right of the car. Steering in image space does not work with a camera only 3.3 cm
  above the floor: a line parallel to the car but beside it looks tilted in the image, and the old
  ``kp*offset + kh*heading`` law balanced the two and drove parallel to the line, 6 cm beside it.
* **Target point.** The first point of the path at ``lookahead_cm`` from the car (plus the distance
  driven during ``latency_s``: the car keeps moving while the old image is processed).
* **Steering.** The circle through the car and the target, tangent to the car's heading, has the
  curvature ``k = 2 * right / distance^2``; a car with wheelbase L drives it with the steering angle
  ``atan(L * k)``; ``wheel = 50 + 50 * angle / max_steer_deg``. Then clamped, a small deadband,
  exponential smoothing and a maximum change per SECOND (frame timestamps: same at 10 or 30 fps).
* **Jump check.** The line on the floor cannot move sideways fast. A target that jumped more than
  ``jump_cm`` since the last accepted frame is ignored (the detector switched to a kerb, an arrow or
  another road): the wheel is held for at most ``jump_hold_s``, then the frame counts as "line lost".
  A path with no point closer than ``max_range_cm`` is not a usable line either (= lost).
* **Finding the line again** (no accepted line for ``jump_hold_s``): a new line must stay at the same
  place for ``reacquire_s``; a *suspicious* one (asking to turn the other way than the side where the
  line was lost) for ``reacquire_against_s``. A blob or a kerb seen in a few frames is not followed,
  a real line that stays is.
* **Speed.** ``max_speed`` (can be changed at runtime by the web app, D5) reduced when the wheel
  is turned, when the path bends ahead (curvature) and when the detection is not sure (confidence);
  never below ``min_speed`` while following, never negative (R15). Speeding up is gradual, slowing
  down is fast.
* **Slowing down early (2026-12-10, real car).** The real car has no brake (speed 0 only coasts), about
  0.25 s between an image and its effect, and sees the line only ~25-35 cm ahead. So the speed also looks
  at the WHOLE visible path: when some part of it points far from the car's heading (a curve is coming),
  the speed is brought down towards ``ahead_max_speed`` before the car gets there, and it may not grow
  faster than ``accel_turning``. With ``predict_pose`` the latency is compensated by aiming from where
  the car will be after ``latency_s`` (it keeps its wheel meanwhile). All off by default (the simulated
  car brakes at once); ``REAL_CAR_CONTROL`` in ``lane_pilot.py`` holds the real-car values.
* **Line lost (2026-12-09, after the first real races).** FOLLOW -> SEARCH -> STOPPED <-> RETRY.
  The controller remembers on which side the line was going (sign of the last steering; straight on
  when the wheel was near 50). When the line is lost it SEARCHes: wheel turned clearly towards that
  side, slow ``search_speed``, for up to ``search_s``. Line back -> FOLLOW again, smoothly. Still lost
  after ``search_s`` -> STOPPED (speed 0, never reverse) for ``retry_pause_s``, then a short RETRY
  step (``retry_step_s`` at ``search_speed``, same wheel), then stopped again, and so on: a stopped
  car sees the same image forever, so it must move a little to find the line. Line back during a
  RETRY step -> FOLLOW at once; while stopped -> after ``resume_s`` of line. The restart is from
  ``restart_speed`` with the normal gentle acceleration. With ``latch_stop`` it stays stopped (no
  retry) until :meth:`LaneController.reset` (= Start).
  The emergency stop of the web app is NOT handled here: it is WORLD's job (latched, needs Start).

Every number lives in :class:`ControllerConfig` (one place to tune, D3).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

from src.common import Command
from src.pilot.ground import CameraModel
from src.pilot.lane_detector import LaneEstimate

FOLLOW = "FOLLOW"  # line seen, normal driving
SEARCH = "SEARCH"  # line lost for a short time: turn towards the side where it went, slowly
STOPPED = "STOPPED"  # line lost for too long: speed 0 (automatic stop)
RETRY = "RETRY"  # stopped after a long search: short step at search speed to see something else
HOLD = "HOLD"  # debug only: a jump of the line is being ignored, wheel held (still FOLLOW)


@dataclass
class ControllerConfig:
    """Tunable controller parameters (defaults chosen on the lecturer's videos; tuned later in the sim, D3)."""

    # --- target point on the floor (pure pursuit, see docs/pilot/controller_notes.md) ---
    camera: CameraModel = field(default_factory=CameraModel)  # pixel -> floor (D37 camera values)
    lookahead_cm: float = 12.0  # distance from the car to the target point on the line, at low speed
    #                            (sim sweep: 8 / 10 / 12 / 15 / 20 cm; 20 turns too late in the hairpins)
    latency_s: float = 0.10  # measured end-to-end latency (frame captured -> command applied), seconds:
    #                          the car keeps moving during the lag, so the target is that much further ahead
    predict_pose: bool = False  # True: compensate latency_s by predicting where the car will be (it keeps
    #                            driving the current wheel for latency_s) and aiming from there, instead of
    #                            only aiming further ahead
    max_range_cm: float = 60.0  # floor points further than this are ignored (too few pixels per cm there)
    camera_center: float = 0.5  # image column (fraction of width) of the camera axis: the car drives
    #                             ON the dashed line (D1). Only change it to correct an off-centre camera.

    # --- car geometry used to turn a curvature into a wheel % (D37 ESTIMATES until measured) ---
    wheelbase_cm: float = 6.0
    max_steer_deg: float = 30.0  # wheel 0 / 100 = this steering angle to the left / right
    top_speed_cm_s: float = 60.0  # speed at 100 %, used to add the distance driven during latency_s

    jump_cm: float = 8.0  # a target point that moved more than this sideways since the previous accepted
    jump_hold_s: float = 0.25  # frame is ignored (handled like a lost line) for at most this long: the line on
    #                            the floor cannot move that fast; a jump is usually a kerb or another road
    deadband: float = 1.0  # wheel points around 50 that are treated as "straight" (avoid jitter)
    wheel_min: int = 0  # steering limits (narrow them if the real car's servo needs it)
    wheel_max: int = 100
    smoothing_tau: float = 0.06  # s; time constant of the exponential smoothing of the wheel (0 = none)
    max_wheel_rate: float = 250.0  # wheel points per second (10 points per frame at 25 fps)

    # --- speed ---
    max_speed: float = 60.0  # % ; also settable at runtime (web app, D5)
    min_speed: float = 20.0  # % ; slowest speed while following the line (the car must keep moving)
    k_steer_slow: float = 0.6  # speed reduction per unit of |wheel - 50| / 50
    k_curve_slow: float = 0.4  # speed reduction per unit of path bend ahead (90 degrees = 1)
    # Slow down EARLY (2026-12-10, real car: no brake, ~0.25 s lag, line seen only ~25-35 cm ahead): look at the
    # whole visible path on the floor, not only at the target point. Off by default (the simulated car brakes at
    # once); see REAL_CAR_CONTROL in lane_pilot.py for the values used on the real car.
    ahead_max_speed: float = 100.0  # % ; speed cap when some part of the visible path turns turn_ahead_full_deg
    turn_ahead_full_deg: float = 60.0  # away from the car's heading (linear from max_speed when it runs straight
    #                                    ahead). An absolute cap: a low max_speed is not slowed down any further
    low_confidence_speed: float = 0.6  # speed factor when confidence -> 0 (1.0 at full confidence)
    accel: float = 60.0  # max speed increase, % per second (gradual start)
    accel_turning: float | None = None  # % per second while the path ahead turns (more than half of
    #                                     turn_ahead_full_deg): no speeding up just before a curve (None = accel)
    decel: float = 250.0  # max speed decrease, % per second (slowing down is allowed to be fast)

    reacquire_s: float = 0.05  # after a loss a new line must stay at the same place this long (2-3 frames)...
    reacquire_against_s: float = 0.4  # ...or this long if it asks to turn the other way than the search
    #                                  (a blob or a kerb seen after a loss is not followed)

    # --- line lost: SEARCH, then STOPPED with short RETRY steps (see docs/pilot/controller_notes.md) ---
    search_s: float = 8.0  # search for the line this long (slowly, wheel turned), then the safety stop
    search_speed: float = 20.0  # % ; slow speed while searching and in retry steps (never faster than when
    #                             the line was lost); on the real car: the slowest value that still moves it
    search_turn: float = 50.0  # wheel points from 50 towards the side of the line (50 -> wheel 0 or 100)...
    search_push: float = 10.0  # ...or the last wheel pushed this much further, whichever turns more
    side_deadband: float = 10.0  # |raw wheel - 50| below this = line going straight: search straight on
    search_reset_s: float = 0.2  # the line must be seen this long before a new loss starts a fresh search
    #                              and before it may change the remembered side (one false detection
    #                              neither gives another full search_s nor flips the search side)
    retry_pause_s: float = 2.0  # stopped: wait this long (speed 0)...
    retry_step_s: float = 0.5  # ...then move this long at search_speed (wheel as in the search), and repeat
    # --- restart after an automatic stop ---
    resume_s: float = 0.3  # stopped (not in a retry step): line seen continuously this long before moving again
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
        if self.lookahead_cm <= 0 or self.wheelbase_cm <= 0 or not 0 < self.max_steer_deg < 90:
            raise ValueError("need lookahead_cm > 0, wheelbase_cm > 0 and 0 < max_steer_deg < 90")
        if self.search_s < 0 or self.resume_s < 0 or self.jump_cm <= 0 or self.jump_hold_s < 0:
            raise ValueError("need search_s >= 0, resume_s >= 0, jump_cm > 0 and jump_hold_s >= 0")
        if min(self.reacquire_s, self.reacquire_against_s, self.retry_step_s) < 0 or self.retry_pause_s <= 0:
            raise ValueError("need reacquire_s, reacquire_against_s, retry_step_s >= 0 and retry_pause_s > 0")
        if not 0 <= self.search_speed <= 100 or not 0 <= self.restart_speed <= 100:
            raise ValueError("search_speed and restart_speed must be in 0..100")


@dataclass(frozen=True)
class ControlDebug:
    """What the controller computed for the last frame (overlay status line, CSV, tests)."""

    state: str
    offset: float = 0.0  # target point: cm to the right of the car (- = left)
    heading: float = 0.0  # curvature the car is asked to drive, 1/cm (+ = turn right)
    bend: float = 0.0  # how sharply the line bends further ahead (0 = straight, 1 = tightest turn)
    raw_wheel: float = 50.0  # wheel before smoothing / rate limit
    target: tuple[int, int] | None = None  # target point in the image
    ahead: float = 0.0  # largest angle between the visible path and the car's heading (1 = turn_ahead_full_deg)
    visible_cm: float = 0.0  # how far ahead the line is seen on the floor


def _clip(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def _point_at_distance(pts: list[tuple[float, float]], dist: float) -> tuple[tuple[float, float], int]:
    """First point of the polyline at ``dist`` from the origin (the car); the last point if all are closer."""
    if math.hypot(*pts[0]) >= dist:
        return pts[0], 0
    for i, (p, q) in enumerate(zip(pts, pts[1:])):
        dp, dq = math.hypot(*p), math.hypot(*q)
        if dq >= dist:
            t = (dist - dp) / (dq - dp) if dq > dp else 1.0
            return (p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])), i + 1
    return pts[-1], len(pts) - 1


def _direction(p: tuple[float, float], q: tuple[float, float]) -> float:
    """Angle of p->q from 'straight up' in the image, radians (+ = towards the right)."""
    dx, dy = q[0] - p[0], q[1] - p[1]
    if dx == 0 and dy == 0:
        return 0.0
    return math.atan2(dx, -dy)


def _max_angle(ground: list[tuple[float, float]], step_cm: float = 3.0) -> float:
    """Largest angle (radians) between a piece of the floor path and the car's heading.

    The path is cut into pieces of at least ``step_cm`` (single far points are noisy). 0 = the line runs straight
    ahead of the car; about 90 degrees = it turns sharply ahead, or the car points far away from it."""
    best, anchor = 0.0, ground[0]
    for p in ground[1:]:
        df, dr = p[0] - anchor[0], p[1] - anchor[1]
        if df * df + dr * dr >= step_cm * step_cm:
            best = max(best, abs(math.atan2(dr, df)))
            anchor = p
    return best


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
        self._ref_offset = 0.0  # target offset (cm) of the last accepted frame (jump check)
        self._ref_t: float | None = None
        self._last_raw = 50.0  # raw wheel of the last accepted frame (kept while a jump is ignored)
        self._cand = 0.0  # target offset (cm) of the previous frame with a line (accepted or not)
        self._cand_t: float | None = None
        self._cand_since = 0.0  # start of the run of frames with the line at the same place
        self._lost_since: float | None = None  # start of the current search (None = no pending loss)
        self._seen_since: float | None = None  # first frame of the current run of frames with the line
        self._speed_at_loss = 0.0
        self._stopped_since = 0.0  # time of the automatic stop (retry steps are timed from it)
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

        steer = self._steering(estimate, width, height) if estimate.found and len(estimate.points) >= 2 else None
        if steer is not None and self._is_jump(steer[0], steer[1], timestamp):
            # The line jumped sideways: most likely another feature (kerb, arrow, other road). Ignore it:
            # keep the last steering for a short time (the real line is probably still there), then search.
            steer = None
            if self.state == FOLLOW and self._ref_t is not None and timestamp - self._ref_t < cfg.jump_hold_s:
                self._steer_towards(self._last_raw, dt)
                self.debug = ControlDebug(HOLD, raw_wheel=self._last_raw)
                return Command(int(round(_clip(self._wheel, 0, 100))), int(round(_clip(self._speed, 0, 100))))
        if steer is not None:
            if self._seen_since is None:
                self._seen_since = timestamp
            self._follow(estimate, steer, timestamp, dt)
        else:
            self._seen_since = None
            self._lost(timestamp, dt)
        return Command(int(round(_clip(self._wheel, 0, 100))), int(round(_clip(self._speed, 0, 100))))

    # ------------------------------------------------------------------ line seen
    def _is_jump(self, raw: float, offset: float, t: float) -> bool:
        """Plausibility check of the line, on the sideways offset (cm) of the target point.

        Accepted: close to the line accepted less than ``jump_hold_s`` ago, or (when there is no recent line:
        after a loss or a jump held that long) seen at the same place for ``reacquire_s`` - for
        ``reacquire_against_s`` if the pilot is searching and it asks to turn against the search side.
        Anything else is a jump (detector switched to a kerb, a blob or another road): ignored for now.
        """
        cfg = self.config
        recent = self._ref_t is not None and t - self._ref_t < cfg.jump_hold_s
        consistent = (
            self._cand_t is not None and t - self._cand_t <= cfg.max_dt and abs(offset - self._cand) <= cfg.jump_cm
        )
        if not consistent:
            self._cand_since = t  # a new run of frames with the line at the same place starts here
        self._cand, self._cand_t = offset, t
        if recent:
            ok = abs(offset - self._ref_offset) <= cfg.jump_cm
        else:
            # Already searching (the line really disappeared) and this asks to turn the other way than the
            # side where the line was lost: probably a blob or a kerb. Not checked when the line only jumped
            # (still FOLLOW), nor on the distance to the last line: in a hairpin the line moves a lot sideways.
            against = (
                self.state != FOLLOW and self._side != 0 and (raw - 50.0) * self._side < -cfg.side_deadband
            )
            need = cfg.reacquire_against_s if against else cfg.reacquire_s
            ok = consistent and t - self._cand_since >= need - 1e-9
        if ok:
            self._ref_offset, self._ref_t = offset, t
        return not ok

    def _follow(self, est: LaneEstimate, steer: tuple, t: float, dt: float) -> None:
        """Line seen and plausible: pure-pursuit wheel, speed from the turn, the bend and the confidence."""
        cfg = self.config
        seen_for = t - (self._seen_since if self._seen_since is not None else t)
        restarting = self.state == RETRY  # the car is already moving a little: follow at once
        if self.state == STOPPED:
            if cfg.latch_stop or seen_for < cfg.resume_s:
                # Stopped: keep the speed at 0 but already aim the wheel, so the restart is clean.
                raw = steer[0]
                self._steer_towards(raw, dt)
                self._speed = 0.0
                self.debug = replace(self.debug, state=STOPPED, raw_wheel=raw)
                return
            restarting = True
        self.state = FOLLOW
        if seen_for >= cfg.search_reset_s or restarting:
            self._lost_since = None  # the line is back for good: a new loss starts a fresh search

        raw, e, heading, bend, target, ahead, visible = steer
        self._last_raw = raw
        if seen_for >= cfg.search_reset_s or self._side == 0:
            # Where the line is going: searched there if it is lost (0 = straight on: no turn). Only a line
            # seen for a while counts, so one false detection just before a loss cannot send the search astray.
            self._side = 0 if abs(raw - 50.0) < cfg.side_deadband else (1 if raw > 50.0 else -1)
        self._steer_towards(raw, dt)

        turn = abs(self._wheel - 50.0) / 50.0
        factor = max(0.0, 1.0 - cfg.k_steer_slow * turn - cfg.k_curve_slow * bend)
        conf = _clip(est.confidence, 0.0, 1.0)
        factor *= cfg.low_confidence_speed + (1.0 - cfg.low_confidence_speed) * conf
        cap = self.max_speed
        if cap > cfg.ahead_max_speed:  # a turn is coming: come down towards the safe speed before it
            cap -= ahead * (cap - cfg.ahead_max_speed)
        target_speed = max(cap * factor, min(cfg.min_speed, self.max_speed))  # never below min_speed while following
        if restarting:
            self._speed = min(cfg.restart_speed, target_speed)  # restart from a low speed, then ramp up
        accel = cfg.accel if cfg.accel_turning is None or ahead < 0.5 else cfg.accel_turning
        self._ramp_speed(target_speed, dt, accel)
        self.debug = ControlDebug(FOLLOW, e, heading, bend, raw, (int(round(target[0])), int(round(target[1]))),
                                  ahead=ahead, visible_cm=visible)

    def _steering(
        self, est: LaneEstimate, width: int, height: int
    ) -> tuple | None:
        """Pure pursuit on the floor: raw wheel, target offset (cm), curvature (1/cm), bend, target pixel,
        turn ahead (0..1, see :func:`_max_angle`) and how far the line is seen (cm).

        None when no point of the path is on the floor closer than ``max_range_cm``."""
        cfg = self.config
        shift = (0.5 - cfg.camera_center) * width  # off-centre camera: move the image so the axis is centred
        ground, pixels = [], []
        for x, y in est.points:
            g = cfg.camera.to_ground(x + shift, y, width, height)
            if g is not None and g[0] <= cfg.max_range_cm:
                ground.append(g)
                pixels.append((float(x), float(y)))
        if not ground:  # the line is only seen near the horizon (or it is a blob there): not usable = lost
            return None
        v_cm_s = self._speed / 100.0 * cfg.top_speed_cm_s
        look = cfg.lookahead_cm + cfg.latency_s * v_cm_s
        aim = ground
        if cfg.predict_pose:
            aim = self._from_predicted_pose(ground, cfg.latency_s * v_cm_s)
            look = cfg.lookahead_cm
            if not aim:
                return None
        (fwd, right), k = _point_at_distance(aim, look)
        target = pixels[min(k, len(pixels) - 1)]
        curvature = 2.0 * right / max(fwd * fwd + right * right, 1e-6)  # circle through the car and the target
        angle = math.atan(cfg.wheelbase_cm * curvature)  # bicycle model: steering angle for that circle
        raw = _clip(50.0 + 50.0 * math.degrees(angle) / cfg.max_steer_deg, cfg.wheel_min, cfg.wheel_max)
        if abs(raw - 50.0) < cfg.deadband:
            raw = 50.0
        bend = _clip(abs(_direction(pixels[0], pixels[min(1, len(pixels) - 1)])
                         - _direction(pixels[max(0, len(pixels) - 2)], pixels[-1])) / (math.pi / 2), 0.0, 1.0)
        ahead = _clip(_max_angle(ground) / math.radians(cfg.turn_ahead_full_deg), 0.0, 1.0)
        visible = max(math.hypot(*g) for g in ground)
        return raw, right, curvature, bend, target, ahead, visible

    def _from_predicted_pose(self, ground: list[tuple[float, float]], dist: float) -> list[tuple[float, float]]:
        """Path points seen from where the car will be after driving ``dist`` cm on its current wheel."""
        cfg = self.config
        angle = math.radians((self._wheel - 50.0) / 50.0 * cfg.max_steer_deg)
        k = math.tan(angle) / cfg.wheelbase_cm  # curvature driven now (+ = right)
        th = k * dist
        if abs(k) < 1e-6:
            pf, pr = dist, 0.0
        else:
            pf, pr = math.sin(th) / k, (1.0 - math.cos(th)) / k
        c, s = math.cos(th), math.sin(th)
        out = []
        for f, r in ground:
            df, dr = f - pf, r - pr
            f2, r2 = df * c + dr * s, -df * s + dr * c
            if f2 > 0:
                out.append((f2, r2))
        return out

    def _steer_towards(self, raw: float, dt: float) -> None:
        cfg = self.config
        alpha = 1.0 if cfg.smoothing_tau <= 0 else 1.0 - math.exp(-dt / cfg.smoothing_tau)
        smoothed = self._wheel + alpha * (raw - self._wheel)
        step = cfg.max_wheel_rate * dt
        self._wheel = _clip(smoothed, self._wheel - step, self._wheel + step)

    # ------------------------------------------------------------------ line lost
    def _lost(self, t: float, dt: float) -> None:
        cfg = self.config
        if self.state == FOLLOW:
            self.state = SEARCH
            self._speed_at_loss = self._speed
            if self._lost_since is None:  # else: line seen only briefly, the previous search goes on
                self._lost_since = t - dt  # the line disappeared at some point since the previous frame
        if self.state == SEARCH:
            lost_for = t - (self._lost_since if self._lost_since is not None else t)
            if lost_for >= cfg.search_s:
                self.state = STOPPED
                self._stopped_since = t
                self._speed = 0.0  # automatic stop: always a real stop, whatever the decel limit
            else:
                self._search_wheel(dt)
                self._ramp_speed(min(cfg.search_speed, self._speed_at_loss, self.max_speed), dt)
        if self.state in (STOPPED, RETRY):
            # A stopped car sees the same image forever: every retry_pause_s, move a little (retry_step_s).
            phase = (t - self._stopped_since) % (cfg.retry_pause_s + cfg.retry_step_s)
            if cfg.latch_stop or phase < cfg.retry_pause_s:
                self.state = STOPPED
                self._speed = 0.0
            else:
                self.state = RETRY
                self._search_wheel(dt)
                self._speed = min(cfg.search_speed, self.max_speed)
        self.debug = ControlDebug(self.state, raw_wheel=self._wheel)

    def _search_wheel(self, dt: float) -> None:
        """Turn clearly towards the side where the line went (straight on if it was going straight)."""
        cfg = self.config
        if self._side != 0:
            turn = max(cfg.search_turn, abs(self._wheel - 50.0) + cfg.search_push)
            self._steer_towards(_clip(50.0 + self._side * turn, cfg.wheel_min, cfg.wheel_max), dt)

    def _ramp_speed(self, target: float, dt: float, accel: float | None = None) -> None:
        cfg = self.config
        if target > self._speed:
            self._speed = min(target, self._speed + (cfg.accel if accel is None else accel) * dt)
        else:
            self._speed = max(target, self._speed - cfg.decel * dt)
