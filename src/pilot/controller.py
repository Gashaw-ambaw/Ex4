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
* **Real steering (2026-12-10, measured on the car; all off by default, on in ``REAL_CAR_CONTROL``).**
  ``min_radius_left_cm`` / ``min_radius_right_cm``: wheel linear in curvature, full lock = 1/radius per side, and
  slowing down towards the turn floor when the path asks for (nearly) more than the car can turn;
  ``dead_zone_left`` / ``dead_zone_right``: :func:`compensate_dead_zone` on the Command sent; ``turn_min_speed``:
  higher speed floor at full lock (the turning car crawls); ``racing_shift``: racing line (outside before a
  bend, inside at the apex, bounded by a fraction of half the road width; off in the profile too).
* **Turn throttle boost (2026-12-11, measured on the car; off by default AND in ``REAL_CAR_CONTROL``).**
  ``turn_boost_speed``: at low throttle and full lock the real car's front wheels scrub and it turns wide (0x96:
  7.3 s per circle, ~15 % wider; 0x9A: 4.0 s, as tight as the phone app). So while FOLLOWing a seen line with the
  wheel near full lock (``|wheel - 50|`` from ``turn_boost_from`` to ``turn_boost_full``, linear ramp) the speed
  target is raised towards ``turn_boost_speed``, quickly (``turn_boost_accel``), and NOT capped by the speed cap
  (``set_max_speed`` / ``--speed``): the cap keeps the straights and the corner approach slow (more throttle on the
  approach made the car turn in too late, race 20). Never while the line is lost (SEARCH / RETRY / STOPPED).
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
    speed_table_cm_s: tuple = ()  # ((speed %, cm/s), ...) measured on the car, increasing %: replaces the linear
    #                               speed % x top_speed_cm_s above (the real car is far from linear in %); () = off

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

    # --- real steering and racing line (2026-12-10 car measurements). ALL OFF BY DEFAULT; values for the real car
    # are in REAL_CAR_CONTROL (lane_pilot.py). See docs/pilot/controller_notes.md "Real steering, 2026-12-10". ---
    min_radius_left_cm: float | None = None  # tightest circle the car drives at full left (wheel 0), cm. Set: the
    min_radius_right_cm: float | None = None  # wheel is linear in curvature, full lock = 1 / radius on each side
    #                                          (None = the wheelbase / max_steer_deg bicycle model above)
    dead_zone_left: float = 0.0  # wheel points around 50 that do not turn the real car, per side: a requested
    dead_zone_right: float = 0.0  # turn is sent as 50 +- (dead_zone + rest) (see compensate_dead_zone); 0 = off
    dead_zone_ramp: float = 2.0  # wheel points of request over which the jump past the dead zone is spread (no chatter)
    tight_slow_from: float = 0.7  # (only with the radii) the path asks for more than this fraction of the car's
    #                               tightest curvature: the speed cap goes down towards the turn floor (1.0 = at it)
    turn_min_speed: float | None = None  # % ; speed floor while following at FULL lock (linear from min_speed when
    #                                      straight): with the wheels turned the real car crawls (None = min_speed)
    racing_shift: float = 0.0  # racing line: fraction of half the road width the target may move to the outside of
    #                            a turn (0 = off; follows the middle line exactly as before)
    road_width_cm: float = 17.0  # road width used for that bound (K6 measured 17 cm; the detector does not measure it)
    racing_full_radius_cm: float = 30.0  # path radius at (or below) which the full shift is used (linear from straight)
    racing_window_cm: float = 15.0  # the path bend is measured on this much path from the target onwards
    # Corner turn-in (2026-12-10, races 10-11: pure pursuit reached full lock only ~10 cm before a 90-degree corner;
    # a car with a 12 cm radius plus 0.25 s of lag must start turning ~20 cm before it). Off by default.
    corner_turn_in_cm: float | None = None  # a corner (path piece turned > corner_deg from the heading) closer than
    #                                         this: ask at least part of the car's tightest curvature towards it
    corner_deg: float = 40.0  # how sharply the path must turn away from the heading to count as a corner
    corner_ramp_cm: float = 6.0  # the asked part goes 0 -> 1 (full lock) over this many cm closer to the corner
    # Turn throttle boost (2026-12-11, real car: at low throttle and full lock the front wheels scrub and the car turns
    # WIDE; more throttle at full lock = tighter circle). OFF by default; see controller_notes.md "Turn throttle boost".
    turn_boost_speed: float | None = None  # % ; speed target at full lock while following a seen line, NOT capped by
    #                                        the speed cap (set_max_speed / --speed) (None = off)
    turn_boost_from: float = 35.0  # |wheel - 50| where the boost starts (linear ramp)...
    turn_boost_full: float = 45.0  # ...and where it is complete (wheel 5 / 95)
    turn_boost_accel: float = 300.0  # % per second while boosting (e.g. 30 -> 65 % in ~0.12 s); slowing down uses decel
    search_min_speed: float | None = None  # % ; SEARCH / RETRY never slower than this (capped by the speed cap):
    #                                        on the real car 20 % at full lock does not move it (None = off)
    # S bends (2026-12-11, races 15/17/19/21b; controller_notes.md "S-bend failures"). ALL OFF BY DEFAULT.
    s_anticipation: float = 0.0  # the path beyond the target bends the OTHER way than the pure-pursuit request (an S):
    #                              add this fraction of that far bend to the request (0 = off; needs the radii or
    #                              racing_shift, which compute the bend). The car unwinds and turns into the next bend
    #                              earlier instead of first chasing the near part of the line
    s_no_boost: bool = False  # no turn throttle boost while the path beyond the target bends the other way than the
    #                           wheel (the full lock is then a correction, not a turn: more gas = over-rotation)
    s_no_boost_k: float = 0.02  # 1/cm; how strong that opposite bend must be (radius 50 cm)
    side_after_jump: bool = False  # True: frames ignored as a jump (HOLD) end the run of "line seen", so ONE frame
    #                                accepted after a hold cannot flip the search side (bug seen in race 17)
    search_boost: bool = False  # True (needs turn_boost_speed): the turn throttle boost also applies while SEARCHING
    #                             at full lock. At the slow search throttle the real car scrubs and circles wide (race
    #                             23: ~17 cm instead of ~12 cm), so it could not turn back towards a line lost in a bend

    # Road edges (2026-12-11; needs LaneDetectorConfig.edge_detection, which fills LaneEstimate.edges_ground). OFF by
    # default; see docs/pilot/controller_notes.md "Road edges". The dashes stay the main target: the edge only nudges.
    edge_margin_cm: float | None = None  # a solid edge closer than this sideways (cm, from the camera axis, edge points
    #                                      at most edge_near_cm ahead): nudge the wheel away from it (None = off)
    edge_near_cm: float = 15.0  # only edge points this close ahead count for the margin
    edge_push_max: float = 12.0  # wheel points at most (reached when the car is ON the edge; 0 at the margin)
    edge_push_rate: float = 40.0  # wheel points per second: the nudge never jumps from one frame to the next
    edge_follow_offset_cm: float | None = None  # line lost but an edge seen: follow a path this far from the edge,
    #                                             on the car's side of it, instead of the blind search (None = off)
    edge_follow_range_cm: float = 30.0  # ...only an edge with a point this close to the car

    # Corner cutting (2026-12-14, lecturer track #1 at its real size in the measured simulator). OFF by default. The car
    # follows the dashed line moved sideways towards the INSIDE of the bend it sees ahead (left bend: to the left; right
    # bend: to the right; the same rule on both sides and on every track): a tight bend is then driven on a wider circle,
    # which a car with a wide turning circle (left 15.6 cm) can follow. See docs/pilot/controller_notes.md.
    corner_cut_cm: float = 0.0  # cm at most (0 = off)
    corner_cut_full_radius_cm: float = 25.0  # the full shift for a bend this tight or tighter (linear from straight)
    corner_cut_window_cm: float = 25.0  # the bend is measured on this much of the visible path
    corner_cut_rate: float = 15.0  # cm per second: the shift never jumps from one frame to the next
    # Wide entry for LEFT bends (2026-12-14, lab runs essai1/5/6 on lecturer track #1: the car turns less tightly to the
    # left, 15.6 cm, than the dashed line of a hairpin asks, so following the line it runs late and off the outer edge).
    # When a left bend is seen ahead, the dashed line is followed moved to the RIGHT (the outside of that bend) by up to
    # left_wide_cm: the car arrives on the outer half of the road and has room for its wide left circle. 0 = off.
    # Uses the same bend measure and rate limit as corner cutting (corner_cut_full_radius_cm, _window_cm, _rate).
    left_wide_cm: float = 0.0
    # Switch throttle cut (2026-12-14, lab run essai2 on lecturer track #1, overhead video): at full lock the front
    # wheels scrub and the car crawls (2-11 cm/s), but while the wheel swings from one full lock to the other it passes
    # straight, the car speeds up (15-20 cm/s), enters the next bend fast and understeers off the road. When the wheel
    # was near full lock on one side recently and the line now asks for the OTHER side, cut the throttle until the
    # wheel has reached the new side (or a timeout), then resume the normal speed logic AT ONCE at the turn floor.
    # Symmetric (both directions). OFF by default.
    switch_cut: bool = False
    switch_cut_from: float = 30.0  # |wheel - 50| that counts as "near full lock" (smoothed requested wheel)...
    switch_cut_recent_s: float = 0.5  # ...within this many seconds before the switch request
    switch_cut_to: float = 20.0  # raw wheel this many points from 50 on the OTHER side = a switch request
    switch_cut_until: float = 35.0  # the cut ends when the wheel is this many points from 50 on the new side...
    switch_cut_s_max: float = 1.0  # ...or after this many seconds, whichever comes first
    switch_cut_speed: float = 0.0  # % commanded during the cut (0 = no throttle)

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
        for r in (self.min_radius_left_cm, self.min_radius_right_cm):
            if r is not None and r <= 0:
                raise ValueError("min_radius_left_cm / min_radius_right_cm must be > 0 (or None)")
        if not (0 <= self.dead_zone_left < 50 and 0 <= self.dead_zone_right < 50 and self.dead_zone_ramp > 0):
            raise ValueError("need 0 <= dead_zone_left/right < 50 and dead_zone_ramp > 0")
        if self.turn_min_speed is not None and not 0 <= self.turn_min_speed <= 100:
            raise ValueError("turn_min_speed must be in 0..100 (or None)")
        if not 0 <= self.racing_shift <= 1 or self.road_width_cm <= 0 or self.racing_full_radius_cm <= 0:
            raise ValueError("need 0 <= racing_shift <= 1, road_width_cm > 0 and racing_full_radius_cm > 0")
        if self.corner_turn_in_cm is not None and (self.corner_turn_in_cm <= 0 or self.corner_ramp_cm <= 0
                                                   or not 0 < self.corner_deg < 180):
            raise ValueError("need corner_turn_in_cm > 0, corner_ramp_cm > 0 and 0 < corner_deg < 180")
        if self.search_min_speed is not None and not 0 <= self.search_min_speed <= 100:
            raise ValueError("search_min_speed must be in 0..100 (or None)")
        if (self.edge_margin_cm is not None and self.edge_margin_cm <= 0) or self.edge_near_cm <= 0 \
                or self.edge_push_max < 0 or self.edge_push_rate <= 0 or self.edge_follow_range_cm <= 0 \
                or (self.edge_follow_offset_cm is not None and self.edge_follow_offset_cm <= 0):
            raise ValueError("need edge_margin_cm > 0 (or None), edge_near_cm > 0, edge_push_max >= 0, edge_push_rate > 0, "
                             "edge_follow_offset_cm > 0 (or None) and edge_follow_range_cm > 0")
        if self.turn_boost_speed is not None and not 0 <= self.turn_boost_speed <= 100:
            raise ValueError("turn_boost_speed must be in 0..100 (or None)")
        if not 0 <= self.turn_boost_from < self.turn_boost_full <= 50 or self.turn_boost_accel <= 0:
            raise ValueError("need 0 <= turn_boost_from < turn_boost_full <= 50 and turn_boost_accel > 0")
        if self.left_wide_cm < 0 or self.corner_cut_cm < 0 or self.corner_cut_full_radius_cm <= 0 or self.corner_cut_window_cm <= 0 \
                or self.corner_cut_rate <= 0:
            raise ValueError("need corner_cut_cm >= 0 and corner_cut_full_radius_cm, _window_cm, _rate > 0")
        if not 0 <= self.s_anticipation <= 2 or self.s_no_boost_k < 0:
            raise ValueError("need 0 <= s_anticipation <= 2 and s_no_boost_k >= 0")
        if not (0 < self.switch_cut_from <= 50 and 0 < self.switch_cut_to <= 50 and 0 < self.switch_cut_until <= 50
                and self.switch_cut_recent_s > 0 and self.switch_cut_s_max > 0 and 0 <= self.switch_cut_speed <= 100):
            raise ValueError("need 0 < switch_cut_from/_to/_until <= 50, switch_cut_recent_s > 0, switch_cut_s_max > 0 "
                             "and 0 <= switch_cut_speed <= 100")
        if self.racing_window_cm <= 0 or not 0 < self.tight_slow_from < 1:
            raise ValueError("need racing_window_cm > 0 and 0 < tight_slow_from < 1")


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
    path_curvature: float = 0.0  # bend of the path from the target on, 1/cm (+ = right); only with racing / radii
    racing_cm: float = 0.0  # racing line: how far the target was moved sideways, cm (+ = right)
    tight: float = 0.0  # asked curvature / tightest curvature of the car on that side (only with the radii)
    corner_cm: float = 0.0  # distance to the first corner of the path (0 = none seen; only with the corner turn-in)
    edge_cm: float = 0.0  # sideways distance to the nearest edge (+ = on the right, 0 = none; only with edge_margin_cm)
    edge_push: float = 0.0  # wheel points added by the edge nudge (- = left)
    edge_follow: bool = False  # line lost, steering along an edge (edge_follow_offset_cm)
    boost: float = 0.0  # turn throttle boost share, 0 (none) .. 1 (full turn_boost_speed); only with turn_boost_speed
    far_k: float = 0.0  # bend of the path beyond the target, 1/cm (+ = right); only with racing / radii (S-bend options)
    switch_cut: bool = False  # throttle cut while the wheel swings from one full lock to the other (switch_cut option)


def _clip(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def compensate_dead_zone(wheel: float, dead_left: float, dead_right: float, ramp: float = 2.0) -> float:
    """Requested wheel % -> wheel % to send, so that a small request really turns a car with a steering dead zone.

    ``dead_left`` / ``dead_right``: wheel points on each side of 50 that do not turn the real car. A request
    ``d = wheel - 50`` (|d| >= ``ramp``) is sent as ``50 + sign(d) * (dead + (50 - dead) * |d| / 50)``: just past
    the dead zone for a small request, unchanged at full lock (0 -> 0, 100 -> 100). Below ``ramp`` points the
    output goes linearly from 50 to that value, so a request jittering around 50 does not make the wheel jump
    from side to side. 50 stays exactly 50; the mapping is continuous and increasing. Pure function (tests)."""
    d = wheel - 50.0
    if d == 0.0:
        return 50.0
    dead = dead_right if d > 0 else dead_left
    if dead <= 0.0:
        return wheel
    a = abs(d)
    out = dead + (50.0 - dead) * max(a, ramp) / 50.0  # the command at |d| (or at the end of the ramp)
    if a < ramp:
        out *= a / ramp
    return 50.0 + math.copysign(out, d)


def _arc_point(pts: list[tuple[float, float]], cum: list[float], s: float) -> tuple[float, float]:
    """Point of the polyline at arc length ``s`` (clamped to its ends)."""
    if s <= 0.0:
        return pts[0]
    for i in range(1, len(pts)):
        if cum[i] >= s:
            seg = cum[i] - cum[i - 1]
            t = (s - cum[i - 1]) / seg if seg > 0 else 1.0
            return pts[i - 1][0] + t * (pts[i][0] - pts[i - 1][0]), pts[i - 1][1] + t * (pts[i][1] - pts[i - 1][1])
    return pts[-1]


def path_bend(pts: list[tuple[float, float]], start: int, window_cm: float, chunk_cm: float = 3.0) -> float:
    """Mean signed curvature (1/cm, + = turning right) of the floor path over ``window_cm`` from point ``start``.

    Heading of the first ``chunk_cm`` of the window vs heading of its last ``chunk_cm``, divided by the arc between
    them (chunks smooth the detector noise). 0 when less than two chunks of path are visible after ``start``."""
    sub = pts[max(0, start):]
    if len(sub) < 2:
        return 0.0
    cum = [0.0]
    for p, q in zip(sub, sub[1:]):
        cum.append(cum[-1] + math.hypot(q[0] - p[0], q[1] - p[1]))
    end = min(window_cm, cum[-1])
    if end < 2.0 * chunk_cm:
        return 0.0
    a0, a1 = _arc_point(sub, cum, 0.0), _arc_point(sub, cum, chunk_cm)
    b0, b1 = _arc_point(sub, cum, end - chunk_cm), _arc_point(sub, cum, end)
    h0 = math.atan2(a1[1] - a0[1], a1[0] - a0[0])
    h1 = math.atan2(b1[1] - b0[1], b1[0] - b0[0])
    dh = (h1 - h0 + math.pi) % (2.0 * math.pi) - math.pi
    return dh / (end - chunk_cm)


def racing_shift_cm(bend: float, fraction: float, road_width_cm: float, full_radius_cm: float) -> float:
    """Size of the racing-line shift, cm, signed like the bend (+ = right turn); the target moves by MINUS this.

    Linear in the bend from 0 (straight) to ``fraction`` x half the road width at a radius of ``full_radius_cm`` or
    tighter, never more: the target stays well inside the road whatever the detector reports."""
    return fraction * road_width_cm / 2.0 * _clip(bend * full_radius_cm, -1.0, 1.0)


def _folded(path: list[tuple[float, float]], window: float) -> bool:
    """True if the first ``window`` cm of the path zig-zags: its length is more than twice the straight distance
    between its ends (a half circle seen whole gives 1.6). Then its bend cannot be measured."""
    length = 0.0
    end = path[0]
    for a, b in zip(path, path[1:]):
        length += math.hypot(b[0] - a[0], b[1] - a[1])
        end = b
        if length >= window:
            break
    chord = math.hypot(end[0] - path[0][0], end[1] - path[0][1])
    return length > 2.0 * chord


def _normal_right(pts: list[tuple[float, float]], i: int) -> tuple[float, float]:
    """Unit vector to the right of the path direction at point i (floor coordinates: forward, right)."""
    a, b = pts[max(0, i - 1)], pts[min(len(pts) - 1, i + 1)]
    df, dr = b[0] - a[0], b[1] - a[1]
    n = math.hypot(df, dr)
    if n < 1e-9:
        return 0.0, 1.0
    return -dr / n, df / n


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


def first_corner(ground: list[tuple[float, float]], corner_deg: float, step_cm: float = 3.0) -> tuple[float, int] | None:
    """Distance (cm from the car) and side (-1 left, +1 right) of the first corner of the floor path, or None.

    The path is cut into pieces of at least ``step_cm`` (as in :func:`_max_angle`); the corner is the start of the
    first piece that points more than ``corner_deg`` away from the car's heading. Pure function (tests)."""
    limit = math.radians(corner_deg)
    anchor = ground[0]
    for p in ground[1:]:
        df, dr = p[0] - anchor[0], p[1] - anchor[1]
        if df * df + dr * dr >= step_cm * step_cm:
            a = math.atan2(dr, df)
            if abs(a) > limit:
                return math.hypot(*anchor), (1 if a > 0 else -1)
            anchor = p
    return None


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


def nearest_edge(edges: tuple, near_cm: float) -> float | None:
    """Signed sideways distance (cm, + = right) of the nearest edge point at most ``near_cm`` ahead, or None."""
    best = None
    for line in edges:
        for f, r in line:
            if 0.0 < f <= near_cm and (best is None or abs(r) < abs(best)):
                best = r
    return best


def edge_follow_path(edges: tuple, offset_cm: float, range_cm: float) -> list[tuple[float, float]]:
    """Floor path ``offset_cm`` from the edge nearest the car (a point within ``range_cm``), on the car's side of it.

    Assumes the car is on the road, so the road is on the car's side of the edge. [] when no edge is close enough.
    Pure function (tests)."""
    lines = [line for line in edges if len(line) >= 2]
    if not lines:
        return []
    line = min(lines, key=lambda ln: min(math.hypot(*p) for p in ln))
    i0 = min(range(len(line)), key=lambda i: math.hypot(*line[i]))
    if math.hypot(*line[i0]) > range_cm:
        return []
    nf, nr = _normal_right(list(line), i0)
    side = 1.0 if (-line[i0][0]) * nf + (-line[i0][1]) * nr > 0 else -1.0  # normal pointing towards the car
    out = []
    for i, (f, r) in enumerate(line):
        nf, nr = _normal_right(list(line), i)
        q = (f + side * offset_cm * nf, r + side * offset_cm * nr)
        if q[0] > 0:
            out.append(q)
    out.sort(key=lambda q: math.hypot(*q))
    return out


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
        self._corner_cm = 0.0  # distance to the first corner seen in the last frame (debug)
        self._far_k = 0.0  # bend of the path beyond the target in the last frame, 1/cm (+ = right; S-bend options)
        self._edge_push = 0.0  # current edge nudge, wheel points (rate-limited)
        self._edge_cm = 0.0  # signed sideways distance to the nearest edge in the last frame (debug)
        self._edge_following = False  # line lost, steering along an edge (debug)
        self._edges: tuple = ()  # floor edges of the current frame (edge follow while lost)
        self._cut = 0.0  # current corner-cutting shift, cm (+ = right), rate-limited
        self._dt = self.config.nominal_dt  # time since the previous frame (corner cutting rate)
        self._lock_side = 0  # switch cut: side (-1 left, +1 right) of the last near-full-lock wheel...
        self._lock_t: float | None = None  # ...and the last time it was there
        self._cut_side = 0  # switch cut in progress towards this side (0 = none)
        self._cut_t0 = 0.0  # start of the switch cut in progress
        self._cut_from_speed = 0.0  # speed just before it (restored if the line is lost during the cut)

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
        self._dt = dt
        self._last_t = timestamp

        steer = self._steering(estimate, width, height) if estimate.found and len(estimate.points) >= 2 else None
        if steer is not None and self._is_jump(steer[0], steer[1], timestamp):
            # The line jumped sideways: most likely another feature (kerb, arrow, other road). Ignore it:
            # keep the last steering for a short time (the real line is probably still there), then search.
            steer = None
            if cfg.side_after_jump:
                self._seen_since = None  # an ignored frame is not "line seen": the run of seen frames starts again
            if self.state == FOLLOW and self._ref_t is not None and timestamp - self._ref_t < cfg.jump_hold_s:
                self._steer_towards(self._last_raw, dt)
                self.debug = ControlDebug(HOLD, raw_wheel=self._last_raw)
                return self._command()
        self._edges = getattr(estimate, "edges_ground", ())
        if steer is not None:
            if self._seen_since is None:
                self._seen_since = timestamp
            if cfg.edge_margin_cm is not None:
                steer = self._edge_nudge(steer, dt)
            self._follow(estimate, steer, timestamp, dt)
            if cfg.edge_margin_cm is not None:
                self.debug = replace(self.debug, edge_cm=self._edge_cm, edge_push=self._edge_push)
        else:
            self._seen_since = None
            if self._cut_side != 0:  # line lost during a switch cut: the search starts from the speed before it
                self._speed = max(self._speed, self._cut_from_speed)
            self._cut_side, self._lock_t = 0, None  # line lost: no switch cut (the search sets the speed)
            self._edge_push = self._towards(self._edge_push, 0.0, cfg.edge_push_rate * dt)
            self._lost(timestamp, dt)
        return self._command()

    @staticmethod
    def _towards(v: float, goal: float, step: float) -> float:
        return goal if abs(goal - v) <= step else v + math.copysign(step, goal - v)

    def _edge_nudge(self, steer: tuple, dt: float) -> tuple:
        """Gentle push away from a road edge that is closer than edge_margin_cm (dashes seen).

        Proportional to how far inside the margin the car is (0 at the margin, edge_push_max on the edge),
        rate-limited, and only towards the side where the dashes (target point) are: it never steers the car past
        the dashes, and it stops by itself once the car is back inside the margin."""
        cfg = self.config
        goal, self._edge_cm = 0.0, 0.0
        r = nearest_edge(self._edges, cfg.edge_near_cm)
        if r is not None:
            self._edge_cm = r
            inside = cfg.edge_margin_cm - abs(r)
            push_side = -1.0 if r > 0 else 1.0  # away from the edge
            if inside > 0 and steer[1] * push_side >= -0.5:  # the dashes are not on the edge's side
                goal = push_side * cfg.edge_push_max * min(inside / cfg.edge_margin_cm, 1.0)
        self._edge_push = self._towards(self._edge_push, goal, cfg.edge_push_rate * dt)
        if self._edge_push == 0.0:
            return steer
        raw = _clip(steer[0] + self._edge_push, cfg.wheel_min, cfg.wheel_max)
        return (raw,) + tuple(steer[1:])

    def _command(self) -> Command:
        """The Command of the current wheel and speed; the dead-zone compensation (if any) is applied here only,
        so smoothing, the rate limit and the pose prediction all work on the requested (linear) wheel."""
        cfg = self.config
        wheel = self._wheel
        if cfg.dead_zone_left > 0 or cfg.dead_zone_right > 0:
            wheel = _clip(compensate_dead_zone(wheel, cfg.dead_zone_left, cfg.dead_zone_right, cfg.dead_zone_ramp),
                          cfg.wheel_min, cfg.wheel_max)
        return Command(int(round(_clip(wheel, 0, 100))), int(round(_clip(self._speed, 0, 100))))

    # ------------------------------------------------------------------ steering model
    def _max_curvature(self, side: float) -> float | None:
        """Tightest curvature (1/cm) of the car on that side (side < 0 = left), or None without measured radii."""
        r = self.config.min_radius_left_cm if side < 0 else self.config.min_radius_right_cm
        return None if r is None else 1.0 / r

    def _curvature_to_wheel(self, curvature: float) -> float:
        """Wheel % (unclamped by wheel_min/max) that drives this curvature (1/cm, + = right)."""
        cfg = self.config
        kmax = self._max_curvature(curvature)
        if kmax is not None:  # measured car: linear in curvature, full lock = 1 / min radius (clamped at full lock)
            return 50.0 + math.copysign(50.0 * min(abs(curvature) / kmax, 1.0), curvature)
        angle = math.atan(cfg.wheelbase_cm * curvature)  # bicycle model: steering angle for that circle
        return 50.0 + 50.0 * math.degrees(angle) / cfg.max_steer_deg

    def _wheel_to_curvature(self, wheel: float) -> float:
        """Curvature (1/cm, + = right) the car drives with this (requested, linear) wheel %."""
        cfg = self.config
        kmax = self._max_curvature(wheel - 50.0)
        if kmax is not None:
            return (wheel - 50.0) / 50.0 * kmax
        return math.tan(math.radians((wheel - 50.0) / 50.0 * cfg.max_steer_deg)) / cfg.wheelbase_cm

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

        raw, e, heading, bend, target, ahead, visible, path_k, racing = steer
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
        floor = cfg.min_speed
        if cfg.turn_min_speed is not None:  # wheels turned: the real car needs more throttle to keep moving
            floor += (cfg.turn_min_speed - cfg.min_speed) * min(turn, 1.0)
        floor = min(floor, self.max_speed)
        # Measured steering limits: the path asks for (nearly) the tightest circle of the car on that side, or more.
        # The car cannot do better at any speed, but every cm driven during the lag and the servo travel is lost:
        # come down towards the turn floor before the wheel is at full lock.
        kmax = self._max_curvature(heading if abs(heading) >= abs(path_k) else path_k)
        tight = 0.0 if kmax is None else max(abs(heading), abs(path_k)) / kmax
        if tight > cfg.tight_slow_from and cap > floor:
            cap -= min((tight - cfg.tight_slow_from) / (1.0 - cfg.tight_slow_from), 1.0) * (cap - floor)
        target_speed = max(cap * factor, floor)  # never below the floor (min_speed, more in turns) while following
        if restarting:
            self._speed = min(cfg.restart_speed, target_speed)  # restart from a low speed, then ramp up
        accel = cfg.accel if cfg.accel_turning is None or ahead < 0.5 else cfg.accel_turning
        boost = self.turn_boost(self._wheel)
        if cfg.s_no_boost and self._far_k * (self._wheel - 50.0) < 0 and abs(self._far_k) >= cfg.s_no_boost_k:
            boost = 0.0  # the line ahead turns the other way: this lock is a correction, more gas would over-rotate
        if boost > 0.0 and cfg.turn_boost_speed > target_speed:
            # Near full lock: more throttle makes the real car turn TIGHTER (front wheels no longer scrub). Raised
            # quickly and above the speed cap on purpose; the cap still holds on straights and on the approach.
            target_speed += boost * (cfg.turn_boost_speed - target_speed)
            accel = max(accel, cfg.turn_boost_accel)
        cut = self._switch_cut(raw, t, seen_for) if cfg.switch_cut and not restarting else None
        if cut:
            self._speed = cfg.switch_cut_speed  # no throttle while the wheel swings across
        else:
            if cut is False:  # the cut just ended: back at once to the turn floor, not a slow ramp from 0 (stall)
                self._speed = max(self._speed, min(floor, target_speed))
            self._ramp_speed(target_speed, dt, accel)
        self.debug = ControlDebug(FOLLOW, e, heading, bend, raw, (int(round(target[0])), int(round(target[1]))),
                                  ahead=ahead, visible_cm=visible, path_curvature=path_k, racing_cm=racing,
                                  tight=tight, corner_cm=self._corner_cm, boost=boost, far_k=self._far_k,
                                  switch_cut=bool(cut))

    def _switch_cut(self, raw: float, t: float, seen_for: float) -> bool | None:
        """Switch throttle cut state for this frame: True = cutting, False = the cut ended on this frame,
        None = no cut. Symmetric: the same rule from full right to left and from full left to right."""
        cfg = self.config
        w = self._wheel - 50.0
        if self._cut_side != 0:
            if (w * self._cut_side >= cfg.switch_cut_until or t - self._cut_t0 >= cfg.switch_cut_s_max - 1e-9
                    or (raw - 50.0) * self._cut_side <= -cfg.switch_cut_to):  # new side reached, timeout, or the
                self._cut_side, self._lock_t = 0, None  # line asks for the old side again. A new cut needs a new lock
                return False
            return True
        # Only a full lock seen on an EARLIER frame, with the line seen for search_reset_s (the memory is cleared while
        # the line is lost): the full-lock search wheel still unwinding after a SEARCH does not trigger a cut.
        if (self._lock_t is not None and t - self._lock_t <= cfg.switch_cut_recent_s + 1e-9
                and (raw - 50.0) * -self._lock_side >= cfg.switch_cut_to):
            self._cut_side, self._cut_t0, self._cut_from_speed = -self._lock_side, t, self._speed
            return True
        if abs(w) >= cfg.switch_cut_from and seen_for >= cfg.search_reset_s:  # a lock while really following (not
            self._lock_side, self._lock_t = (1 if w > 0 else -1), t  # the search wheel still unwinding)
        return None

    def turn_boost(self, wheel: float) -> float:
        """Share of the turn throttle boost (0..1) for this requested wheel %: 0 below turn_boost_from points from 50,
        1 from turn_boost_full on, linear between (no step). Always 0 when turn_boost_speed is None."""
        cfg = self.config
        if cfg.turn_boost_speed is None:
            return 0.0
        return _clip((abs(wheel - 50.0) - cfg.turn_boost_from) / (cfg.turn_boost_full - cfg.turn_boost_from), 0.0, 1.0)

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
        v_cm_s = self.speed_cm_s(self._speed)
        look = cfg.lookahead_cm + cfg.latency_s * v_cm_s
        aim = ground
        if cfg.predict_pose:
            aim = self._from_predicted_pose(ground, cfg.latency_s * v_cm_s)
            look = cfg.lookahead_cm
            if not aim:
                return None
        if cfg.corner_cut_cm > 0 or cfg.left_wide_cm > 0:
            aim = self._cut_corner(aim)
            if not aim:
                return None
        (fwd, right), k = _point_at_distance(aim, look)
        target = pixels[min(k, len(pixels) - 1)]
        centre_right = right  # the jump check always uses the middle line, never the racing line
        path_k, racing, far_k = 0.0, 0.0, 0.0
        radii = cfg.min_radius_left_cm is not None or cfg.min_radius_right_cm is not None
        if cfg.racing_shift > 0 or radii:
            far_k = path_bend(aim, max(0, k - 1), cfg.racing_window_cm)  # bend from the target on
            near_k = path_bend(aim[: k + 1], 0, cfg.racing_window_cm)  # bend between the car and the target
            path_k = far_k if abs(far_k) >= abs(near_k) else near_k
            if cfg.racing_shift > 0:
                # Racing line: OUTSIDE before the bend, INSIDE at the apex. A bend beyond the target pushes the target
                # towards the outside (left for a right turn); a bend between the car and the target (the car is in
                # it) pulls it towards the inside. Approach: only the far bend -> wide entry. Apex/exit: only the near
                # bend (the far path is straight or out of sight) -> aim at the inside, against the drift of a car
                # at full lock. In a long bend both cancel: the middle line. Always within racing_shift x half road.
                size = cfg.racing_shift * cfg.road_width_cm / 2.0
                racing = _clip(racing_shift_cm(near_k, cfg.racing_shift, cfg.road_width_cm, cfg.racing_full_radius_cm)
                               - racing_shift_cm(far_k, cfg.racing_shift, cfg.road_width_cm, cfg.racing_full_radius_cm),
                               -size, size)
                nf, nr = _normal_right(aim, k)
                fwd, right = fwd + racing * nf, right + racing * nr
        curvature = 2.0 * right / max(fwd * fwd + right * right, 1e-6)  # circle through the car and the target
        self._far_k = far_k
        if cfg.s_anticipation > 0 and far_k * curvature < 0:
            # S bend: the line beyond the target turns the other way than the car is asked to. Pure pursuit alone keeps
            # chasing the near part of the line (0.3-0.6 s too long in races 15/19/21b) and the car enters the next,
            # opposite bend late, on the outside or over-rotated. Part of that far bend is added to the request.
            curvature += cfg.s_anticipation * far_k
        self._corner_cm = 0.0
        if cfg.corner_turn_in_cm is not None:
            # Corner turn-in: pure pursuit asks for 2*lateral/distance^2, so it reaches full lock only when the corner
            # is very close. A car that cannot turn tighter than its radius, with a lag, must start before: when the
            # corner is within corner_turn_in_cm, ask at least f x its tightest curvature towards it (f: 0 -> 1 over
            # corner_ramp_cm); a pure-pursuit request the other way (a small correction) is dropped.
            corner = first_corner(aim, cfg.corner_deg)
            if corner is not None:
                dist, side = corner
                self._corner_cm = dist
                f = _clip((cfg.corner_turn_in_cm - dist) / cfg.corner_ramp_cm, 0.0, 1.0)
                if f > 0:
                    kmax = self._max_curvature(side)
                    if kmax is None:
                        kmax = math.tan(math.radians(cfg.max_steer_deg)) / cfg.wheelbase_cm
                    curvature = side * max(f * kmax, side * curvature)
        raw = _clip(self._curvature_to_wheel(curvature), cfg.wheel_min, cfg.wheel_max)
        if abs(raw - 50.0) < cfg.deadband:
            raw = 50.0
        bend = _clip(abs(_direction(pixels[0], pixels[min(1, len(pixels) - 1)])
                         - _direction(pixels[max(0, len(pixels) - 2)], pixels[-1])) / (math.pi / 2), 0.0, 1.0)
        ahead = _clip(_max_angle(ground) / math.radians(cfg.turn_ahead_full_deg), 0.0, 1.0)
        visible = max(math.hypot(*g) for g in ground)
        return raw, centre_right, curvature, bend, target, ahead, visible, path_k, racing

    def _cut_corner(self, path: list[tuple[float, float]]) -> list[tuple[float, float]]:
        """The floor path moved sideways towards the inside of the bend seen ahead (corner_cut_cm, rate-limited)."""
        cfg = self.config
        goal = 0.0
        if len(path) >= 2:
            k = path_bend(path, 0, cfg.corner_cut_window_cm)  # 1/cm, + = bend to the right
            if _folded(path, cfg.corner_cut_window_cm):  # the line curls round (far tighter than the car): no cut
                k = 0.0
            share = min(abs(k) * cfg.corner_cut_full_radius_cm, 1.0)
            if k < 0 and cfg.left_wide_cm > 0:  # left bend ahead: wide entry, to the right (outside)
                # only BEFORE the bend (the first 10 cm still straight): once the car is in it, it follows the line
                # again and turns at full lock (lab essai7: kept wide in the first corner, it left the sheet)
                near = path_bend(path, 0, 10.0)
                goal = cfg.left_wide_cm * share if abs(near) < 1.0 / 40.0 else 0.0
            elif cfg.corner_cut_cm > 0 and k:
                goal = math.copysign(cfg.corner_cut_cm * share, k)
        self._cut = self._towards(self._cut, goal, cfg.corner_cut_rate * self._dt)
        if self._cut == 0.0 or len(path) < 2:
            return path
        out = []
        for i, (f, r) in enumerate(path):
            nf, nr = _normal_right(path, i)
            q = (f + self._cut * nf, r + self._cut * nr)
            if q[0] > 0:
                out.append(q)
        out.sort(key=lambda q: math.hypot(*q))
        return out

    def speed_cm_s(self, percent: float) -> float:
        """Car speed (cm/s) for a speed %: linear interpolation in speed_table_cm_s, else percent x top_speed_cm_s."""
        table = self.config.speed_table_cm_s
        if not table:
            return percent / 100.0 * self.config.top_speed_cm_s
        if percent <= table[0][0]:
            return float(table[0][1])
        for (p0, v0), (p1, v1) in zip(table, table[1:]):
            if percent <= p1:
                return v0 + (v1 - v0) * (percent - p0) / (p1 - p0)
        return float(table[-1][1])

    def _from_predicted_pose(self, ground: list[tuple[float, float]], dist: float) -> list[tuple[float, float]]:
        """Path points seen from where the car will be after driving ``dist`` cm on its current wheel."""
        k = self._wheel_to_curvature(self._wheel)  # curvature driven now (+ = right)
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
        self._edge_following = False
        boost = 0.0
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
                if not self._follow_edge(dt):
                    self._search_wheel(dt)
                target, accel, boost = self._search_target(), None, 0.0
                if cfg.search_boost:
                    boost = self.turn_boost(self._wheel)
                    if boost > 0.0 and cfg.turn_boost_speed > target:
                        # Full lock while searching is a turn too: same throttle as when following (tighter circle).
                        target += boost * (cfg.turn_boost_speed - target)
                        accel = max(cfg.accel, cfg.turn_boost_accel)
                self._ramp_speed(target, dt, accel)
        if self.state in (STOPPED, RETRY):
            # A stopped car sees the same image forever: every retry_pause_s, move a little (retry_step_s).
            phase = (t - self._stopped_since) % (cfg.retry_pause_s + cfg.retry_step_s)
            if cfg.latch_stop or phase < cfg.retry_pause_s:
                self.state = STOPPED
                self._speed = 0.0
            else:
                self.state = RETRY
                self._search_wheel(dt)
                self._speed = self._search_target(retry=True)
        self.debug = ControlDebug(self.state, raw_wheel=self._wheel, edge_follow=self._edge_following,
                                  boost=boost if self.state == SEARCH else 0.0)

    def _follow_edge(self, dt: float) -> bool:
        """Line lost, an edge close to the car: steer (pure pursuit) along a path edge_follow_offset_cm from it."""
        cfg = self.config
        self._edge_following = False
        if cfg.edge_follow_offset_cm is None or not self._edges:
            return False
        path = edge_follow_path(self._edges, cfg.edge_follow_offset_cm, cfg.edge_follow_range_cm)
        if len(path) < 2:
            return False
        (fwd, right), _ = _point_at_distance(path, cfg.lookahead_cm)
        raw = _clip(self._curvature_to_wheel(2.0 * right / max(fwd * fwd + right * right, 1e-6)),
                    cfg.wheel_min, cfg.wheel_max)
        self._steer_towards(raw, dt)
        self._edge_following = True
        return True

    def _search_target(self, retry: bool = False) -> float:
        """Speed while searching (never faster than at the loss) or in a retry step; search_min_speed is a floor."""
        cfg = self.config
        speed = min(cfg.search_speed, self.max_speed) if retry else min(cfg.search_speed, self._speed_at_loss,
                                                                         self.max_speed)
        if cfg.search_min_speed is not None:
            speed = max(speed, min(cfg.search_min_speed, self.max_speed))
        return speed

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
