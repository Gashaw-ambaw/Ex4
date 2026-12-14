"""Real-car steering options (2026-12-10): radii, dead zone, turn speed floor, racing line. Deterministic, no images.

The paths are drawn ON THE FLOOR (cm ahead / to the right of the car) and projected into the image with the
same camera model the controller uses, so a "20 cm radius bend" really is one for the controller.
"""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

from src.pilot.controller import (
    FOLLOW,
    ControllerConfig,
    LaneController,
    compensate_dead_zone,
    path_bend,
    racing_shift_cm,
)
from src.pilot.ground import CameraModel
from src.pilot.lane_detector import LaneEstimate
from src.pilot.lane_pilot import REAL_CAR_CONTROL, real_car_config

W, H = 848, 478
DT = 0.04
CAM = CameraModel()
NEW_KEYS = ("min_radius_left_cm", "min_radius_right_cm", "dead_zone_left", "dead_zone_right", "turn_min_speed",
            "racing_shift", "road_width_cm")


def floor_arc(radius: float | None, side: int = 1, start: float = 6.0, end: float = 40.0,
              straight: float = 0.0) -> list[tuple[float, float]]:
    """Floor points: ``straight`` cm straight ahead, then a bend of ``radius`` cm to the right (side +1) or left."""
    pts = []
    for s in np.linspace(start, end, 40):
        if radius is None or s <= straight:
            pts.append((s, 0.0))
        else:
            phi = (s - straight) / radius
            pts.append((straight + radius * math.sin(phi), side * radius * (1.0 - math.cos(phi))))
    return pts


def estimate(floor: list[tuple[float, float]]) -> LaneEstimate:
    pix = []
    for f, r in floor:
        p = CAM.to_pixel(f, r, W, H)
        if p is not None and 0 <= p[0] < W and 0 <= p[1] < H:
            pix.append((int(round(p[0])), int(round(p[1]))))
    pix.sort(key=lambda q: -q[1])  # from the bottom of the image forward
    return LaneEstimate(True, tuple(pix), 1.0)


def settle(est: LaneEstimate, n: int = 75, max_speed: float | None = None, **cfg):
    ctrl = LaneController(ControllerConfig(**cfg))
    if max_speed is not None:
        ctrl.set_max_speed(max_speed)
    cmd = None
    for i in range(n):
        cmd = ctrl.update(est, i * DT, W, H)
    return cmd, ctrl


# ---------------------------------------------------------------- dead zone (pure function)
def test_dead_zone_keeps_straight_and_full_lock_exact() -> None:
    for left, right in ((10.0, 10.0), (12.0, 6.0), (0.0, 0.0)):
        assert compensate_dead_zone(50.0, left, right) == 50.0
        assert compensate_dead_zone(0.0, left, right) == pytest.approx(0.0)
        assert compensate_dead_zone(100.0, left, right) == pytest.approx(100.0)


def test_dead_zone_small_request_jumps_past_it_on_each_side() -> None:
    assert compensate_dead_zone(53.0, 12.0, 6.0) >= 50.0 + 6.0  # right side: its own dead zone
    assert compensate_dead_zone(47.0, 12.0, 6.0) <= 50.0 - 12.0  # left side: the larger one
    assert compensate_dead_zone(75.0, 10.0, 10.0) == pytest.approx(50.0 + 10.0 + 40.0 * 25.0 / 50.0)


def test_dead_zone_zero_is_identity() -> None:
    for w in np.linspace(0, 100, 41):
        assert compensate_dead_zone(float(w), 0.0, 0.0) == pytest.approx(float(w))


def test_dead_zone_mapping_is_continuous_and_increasing() -> None:
    xs = np.linspace(0.0, 100.0, 4001)
    ys = [compensate_dead_zone(float(x), 11.0, 7.0, ramp=2.0) for x in xs]
    steps = np.diff(ys)
    assert (steps >= 0).all()  # increasing
    assert steps.max() < 0.2  # no jump anywhere (grid 0.025 points; slope <= (dead + 50*ramp/50)/ramp ~ 6.5)


# ---------------------------------------------------------------- path bend and racing shift (pure functions)
@pytest.mark.parametrize(("radius", "side"), [(15.0, 1), (25.0, -1), (40.0, 1)])
def test_path_bend_measures_signed_curvature(radius: float, side: int) -> None:
    k = path_bend(floor_arc(radius, side), 0, 15.0)
    assert k == pytest.approx(side / radius, rel=0.1)


def test_path_bend_is_zero_on_a_straight_or_a_tiny_path() -> None:
    assert path_bend(floor_arc(None), 0, 15.0) == pytest.approx(0.0, abs=1e-9)
    assert path_bend([(10.0, 0.0), (12.0, 0.5)], 0, 15.0) == 0.0


def test_racing_shift_is_bounded_and_signed() -> None:
    assert racing_shift_cm(0.0, 0.5, 13.0, 30.0) == 0.0
    assert racing_shift_cm(1 / 60, 0.5, 13.0, 30.0) == pytest.approx(0.5 * 6.5 * 0.5)
    for k in (1 / 30, 1 / 10, 1.0, 10.0):  # at the full radius or tighter: never more than the bound
        assert racing_shift_cm(k, 0.5, 13.0, 30.0) == pytest.approx(3.25)
        assert racing_shift_cm(-k, 0.5, 13.0, 30.0) == pytest.approx(-3.25)


# ---------------------------------------------------------------- defaults unchanged, profile enables them
def test_new_options_are_off_by_default_and_on_in_the_real_car_profile() -> None:
    cfg = ControllerConfig()
    assert cfg.min_radius_left_cm is None and cfg.min_radius_right_cm is None
    assert cfg.dead_zone_left == cfg.dead_zone_right == 0.0
    assert cfg.turn_min_speed is None and cfg.racing_shift == 0.0
    real = real_car_config(CameraModel(pitch_deg=-2.3)).controller
    for key in NEW_KEYS:
        assert key in REAL_CAR_CONTROL
        assert getattr(real, key) == REAL_CAR_CONTROL[key]
    assert real.min_radius_left_cm == 15.6 and real.min_radius_right_cm == 12.9  # measured from above 2026-12-13
    assert real.turn_min_speed == 50.0  # 0x97 with --throttle-max 0xA0
    assert real.search_min_speed == real.turn_min_speed  # a lost car searches at the turn floor (races 10-11)
    assert real.corner_turn_in_cm is None  # corner turn-in: worse in the simulator, not used
    assert real.dead_zone_left == 8.2 and real.dead_zone_right == 0.0  # trim 4.5 + band 3.7: only the left side is dead
    assert real.turn_min_speed > real.min_speed
    assert real.racing_shift == 0.0  # racing line: implemented, but off in the profile (no gain in the simulator)


def test_speed_table_gives_the_real_speed_for_the_latency_distance() -> None:
    plain = LaneController(ControllerConfig(top_speed_cm_s=60.0))
    assert plain.speed_cm_s(50.0) == pytest.approx(30.0)  # no table: linear, as before
    real = LaneController(real_car_config(CameraModel(pitch_deg=-2.3)).controller)
    assert real.speed_cm_s(30.0) == pytest.approx(16.3 + (21.2 - 16.3) * 4 / 14)
    assert real.speed_cm_s(65.0) == pytest.approx(31.3)
    assert real.speed_cm_s(100.0) == pytest.approx(32.8)  # flat above the last point
    assert real.speed_cm_s(0.0) == 0.0


@pytest.mark.parametrize("bad", [dict(min_radius_left_cm=0.0), dict(dead_zone_right=50.0), dict(racing_shift=1.5),
                                 dict(turn_min_speed=120.0), dict(dead_zone_ramp=0.0)])
def test_invalid_values_are_rejected(bad: dict) -> None:
    with pytest.raises(ValueError):
        ControllerConfig(**bad)


# ---------------------------------------------------------------- in the controller
def test_straight_line_stays_exactly_50_with_everything_on() -> None:
    cmd, ctrl = settle(estimate(floor_arc(None)), **{**REAL_CAR_CONTROL, "racing_shift": 0.5})
    assert cmd.wheel == 50
    assert ctrl.debug.racing_cm == 0.0


@pytest.mark.parametrize("side", [-1, 1])
def test_dead_zone_turns_a_gentle_bend_clearly(side: int) -> None:
    est = estimate(floor_arc(150.0, side))
    plain, _ = settle(est)
    comp, _ = settle(est, dead_zone_left=10.0, dead_zone_right=10.0)
    assert 0 < side * (plain.wheel - 50) < 10  # without: the request is inside the car's dead zone
    assert side * (comp.wheel - 50) >= 10  # with: it is sent past it


def test_radii_full_lock_matches_each_side() -> None:
    radii = dict(min_radius_left_cm=20.0, min_radius_right_cm=14.0)
    ctrl = LaneController(ControllerConfig(**radii))
    assert ctrl._curvature_to_wheel(-1 / 20.0) == pytest.approx(0.0)
    assert ctrl._curvature_to_wheel(1 / 14.0) == pytest.approx(100.0)
    assert ctrl._curvature_to_wheel(-1 / 40.0) == pytest.approx(25.0)
    assert ctrl._curvature_to_wheel(1 / 5.0) == pytest.approx(100.0)  # tighter than possible: clamped at lock
    assert ctrl._wheel_to_curvature(0.0) == pytest.approx(-1 / 20.0)
    assert ctrl._wheel_to_curvature(75.0) == pytest.approx(0.5 / 14.0)


def test_radii_steer_the_weaker_side_harder() -> None:
    radii = dict(min_radius_left_cm=20.0, min_radius_right_cm=14.0)
    right, _ = settle(estimate(floor_arc(30.0, 1)), **radii)
    left, _ = settle(estimate(floor_arc(30.0, -1)), **radii)
    assert 50 - left.wheel > right.wheel - 50 + 5  # same bend: more wheel to the left (20 cm vs 14 cm lock)


def test_bend_tighter_than_the_car_slows_down_to_the_turn_floor() -> None:
    base = dict(min_radius_left_cm=20.0, min_radius_right_cm=14.0, turn_min_speed=30.0)
    est = estimate(floor_arc(12.0, -1, straight=10.0))
    fast, _ = settle(estimate(floor_arc(60.0, -1)), max_speed=100, **base)
    tight, ctrl = settle(est, max_speed=100, **base)
    assert ctrl.debug.tight > 1.0  # the bend ahead is tighter than the car can drive
    assert tight.speed < fast.speed
    assert tight.speed >= ControllerConfig().min_speed - 1  # down to the floor of the current lock, not below


def test_turn_floor_raises_the_slowest_speed_in_a_sharp_turn() -> None:
    est = estimate(floor_arc(8.0, 1, straight=8.0))
    slow = dict(ahead_max_speed=5.0)  # a strong slow-down before curves: the floor decides the speed
    low, _ = settle(est, max_speed=100, **slow)
    high, ctrl = settle(est, max_speed=100, turn_min_speed=40.0, **slow)
    lock = abs(high.wheel - 50) / 50
    assert low.speed == pytest.approx(ControllerConfig().min_speed, abs=1)
    assert high.speed > low.speed + 3
    assert high.speed == pytest.approx(20 + 20 * lock, abs=1.5)  # floor linear from min_speed to turn_min_speed
    capped, _ = settle(est, max_speed=15, turn_min_speed=40.0, **slow)
    assert capped.speed <= 15  # the speed cap (web app) still wins


def test_racing_line_moves_target_outside_and_widens_the_turn() -> None:
    est = estimate(floor_arc(20.0, 1, straight=12.0))  # right bend starting ahead
    plain, c0 = settle(est)
    wide, c1 = settle(est, racing_shift=0.5, road_width_cm=13.0)
    assert -3.25 - 1e-9 <= c1.debug.racing_cm < -0.5  # moved to the LEFT (outside), within the bound
    assert c1.debug.heading < c0.debug.heading  # a smaller curvature asked = a larger radius driven
    assert wide.wheel < plain.wheel
    assert abs(c1.debug.offset) < 1.0  # the jump check still sees the middle line (target 3 cm aside)


def bend_then_straight(radius: float, side: int, bend_cm: float) -> list[tuple[float, float]]:
    """The car is in a bend of ``radius`` for ``bend_cm`` more cm, then the path runs straight (corner exit)."""
    phi_end = bend_cm / radius
    pts = []
    for s in np.linspace(6.0, 40.0, 40):
        if s <= bend_cm:
            phi = s / radius
            pts.append((radius * math.sin(phi), side * radius * (1.0 - math.cos(phi))))
        else:
            f0, r0 = radius * math.sin(phi_end), side * radius * (1.0 - math.cos(phi_end))
            d = s - bend_cm
            pts.append((f0 + d * math.cos(phi_end), r0 + side * d * math.sin(phi_end)))
    return pts


@pytest.mark.parametrize("side", [-1, 1])
def test_racing_line_aims_inside_at_the_apex(side: int) -> None:
    est = estimate(bend_then_straight(20.0, side, 14.0))  # in the bend, the exit straight beyond the target
    _, ctrl = settle(est, max_speed=20, racing_shift=0.5, road_width_cm=13.0)
    assert side * ctrl.debug.racing_cm > 0.5  # towards the inside of the bend (right for a right bend)
    assert abs(ctrl.debug.racing_cm) <= 3.25 + 1e-9


def test_racing_line_does_not_trigger_the_jump_check() -> None:
    cfg = dict(racing_shift=1.0, road_width_cm=20.0)  # largest shift: 10 cm (> jump_cm 8)
    ctrl = LaneController(ControllerConfig(**cfg))
    t = 0.0
    for i, straight in enumerate(np.linspace(40.0, 0.0, 60)):  # the bend comes closer frame by frame
        ctrl.update(estimate(floor_arc(15.0, -1, straight=float(straight))), t, W, H)
        t += DT
        if i >= 2:  # the first two frames are the normal reacquire_s of a new line
            assert ctrl.state == FOLLOW and ctrl.debug.state == FOLLOW


def test_all_options_stay_fast() -> None:
    est = estimate(floor_arc(15.0, 1, straight=10.0))
    ctrl = LaneController(ControllerConfig(**REAL_CAR_CONTROL))
    t0 = time.perf_counter()
    for i in range(500):
        ctrl.update(est, i * DT, W, H)
    assert (time.perf_counter() - t0) / 500 < 0.005  # << the 50 ms frame budget (D8)


def test_profile_turn_floor_at_full_lock_and_never_above_the_cap() -> None:
    est = estimate(floor_arc(6.0, 1, straight=6.0))  # far tighter than the car: full lock
    fast, ctrl = settle(est, n=150, max_speed=100, **REAL_CAR_CONTROL)
    assert fast.wheel == 100
    assert fast.speed >= REAL_CAR_CONTROL["turn_min_speed"] - 1  # the crawling car gets the high floor at full lock
    capped, _ = settle(est, n=150, max_speed=30, **REAL_CAR_CONTROL)
    assert capped.wheel == 100 and capped.speed <= 30  # floor above the cap: the cap wins (--speed / web app)


# ---------------------------------------------------------------- corner turn-in and search floor (races 10-11)
def corner_path(dist: float, side: int) -> list[tuple[float, float]]:
    """Straight ahead up to ``dist`` cm, then a sharp 90-degree corner to one side."""
    pts = [(float(f), 0.0) for f in np.linspace(5.0, dist, 20)]
    pts += [(dist, side * float(r)) for r in np.linspace(1.0, 15.0, 15)]
    return pts


def test_first_corner_finds_distance_and_side() -> None:
    from src.pilot.controller import first_corner

    for side in (-1, 1):
        d, s = first_corner(corner_path(20.0, side), 40.0)
        assert s == side and d == pytest.approx(20.0, abs=3.5)
    assert first_corner(floor_arc(None), 40.0) is None  # straight: no corner
    assert first_corner(floor_arc(60.0, 1), 40.0) is None  # gentle bend: no corner


def test_corner_turn_in_is_off_by_default() -> None:
    cfg = ControllerConfig()
    assert cfg.corner_turn_in_cm is None and cfg.search_min_speed is None


@pytest.mark.parametrize("side", [-1, 1])
def test_corner_turn_in_turns_early_towards_the_corner(side: int) -> None:
    radii = dict(min_radius_left_cm=12.0, min_radius_right_cm=12.0)
    est = estimate(corner_path(19.0, side))  # corner 19 cm ahead: pure pursuit barely turns yet
    plain, _ = settle(est, max_speed=30, **radii)
    early, ctrl = settle(est, max_speed=30, corner_turn_in_cm=24.0, **radii)
    assert side * (plain.wheel - 50) < 25
    assert side * (early.wheel - 50) >= 40  # (24 - 19) / 6 = 0.83 of full lock, or more
    assert ctrl.debug.corner_cm == pytest.approx(19.0, abs=3.5)
    far, _ = settle(estimate(corner_path(35.0, side)), max_speed=30, corner_turn_in_cm=24.0, **radii)
    far_plain, _ = settle(estimate(corner_path(35.0, side)), max_speed=30, **radii)
    assert far.wheel == far_plain.wheel  # a corner further than corner_turn_in_cm changes nothing


def test_corner_turn_in_drops_a_small_correction_the_other_way() -> None:
    radii = dict(min_radius_left_cm=12.0, min_radius_right_cm=12.0)
    pts = [(f, r + 1.5) for f, r in corner_path(16.0, -1)]  # line 1.5 cm to the right, corner to the left
    cmd, _ = settle(estimate(pts), max_speed=30, corner_turn_in_cm=24.0, **radii)
    assert cmd.wheel < 50


def test_search_min_speed_keeps_the_car_moving_when_lost() -> None:
    from src.pilot.lane_detector import LaneEstimate as LE

    def lost_speeds(**cfg):
        ctrl = LaneController(ControllerConfig(**cfg))
        ctrl.set_max_speed(60)
        t = 0.0
        for _ in range(75):  # follow a slight left curve, ramp up
            ctrl.update(estimate(floor_arc(40.0, -1)), t, W, H)
            t += DT
        out = []
        for _ in range(40):
            out.append(ctrl.update(LE(False), t, W, H).speed)
            t += DT
        return out, ctrl.state

    plain, _ = lost_speeds()
    floor, state = lost_speeds(search_min_speed=50.0)
    assert state == "SEARCH"
    assert plain[-1] <= 20  # default: slow search_speed
    assert floor[-1] >= 49  # with the floor: about 50 %
    ctrl = LaneController(ControllerConfig(search_min_speed=50.0))
    ctrl.set_max_speed(30)
    ctrl._speed_at_loss = 30.0
    assert ctrl._search_target() == 30.0 and ctrl._search_target(retry=True) == 30.0  # the speed cap still wins
