"""Turn throttle boost (2026-12-11, real car): more throttle ONLY near full lock, above the --speed cap.

Deterministic, no images: floor paths projected with the controller's camera model (see test_real_steering.py).
"""

from __future__ import annotations

import dataclasses

import pytest

from src.pilot.controller import FOLLOW, ControllerConfig, LaneController
from src.pilot.lane_detector import LaneEstimate
from src.pilot.lane_pilot import REAL_CAR_CONTROL

from tests.pilot.test_real_steering import DT, H, W, estimate, floor_arc

FULL_LOCK = estimate(floor_arc(6.0, 1, straight=6.0))  # far tighter than the car: full right lock
STRAIGHT = estimate(floor_arc(None))
BOOST = dict(REAL_CAR_CONTROL, turn_boost_speed=65.0)


def run(est: LaneEstimate, n: int, cap: float = 30.0, **cfg) -> tuple[list, LaneController]:
    ctrl = LaneController(ControllerConfig(**cfg))
    ctrl.set_max_speed(cap)
    cmds = [ctrl.update(est, i * DT, W, H) for i in range(n)]
    return cmds, ctrl


def test_boost_is_off_by_default_and_in_the_real_car_profile() -> None:
    assert ControllerConfig().turn_boost_speed is None
    assert REAL_CAR_CONTROL["turn_boost_speed"] is None
    ctrl = LaneController(ControllerConfig(**REAL_CAR_CONTROL))
    assert ctrl.turn_boost(100.0) == 0.0 and ctrl.turn_boost(0.0) == 0.0


@pytest.mark.parametrize("cfg", [{}, REAL_CAR_CONTROL])
@pytest.mark.parametrize("est", [FULL_LOCK, STRAIGHT])
def test_off_gives_identical_commands(cfg: dict, est: LaneEstimate) -> None:
    """turn_boost_speed=None (with any from/full/accel values) = exactly the behaviour without the option."""
    plain, _ = run(est, 120, **cfg)
    other = dict(cfg, turn_boost_speed=None, turn_boost_from=10.0, turn_boost_full=20.0, turn_boost_accel=999.0)
    same, _ = run(est, 120, **other)
    assert plain == same


def test_boost_ramp_is_linear_between_from_and_full() -> None:
    ctrl = LaneController(ControllerConfig(turn_boost_speed=65.0, turn_boost_from=35.0, turn_boost_full=45.0))
    assert ctrl.turn_boost(50.0) == 0.0
    assert ctrl.turn_boost(84.0) == 0.0 and ctrl.turn_boost(16.0) == 0.0  # 34 points: not yet
    assert ctrl.turn_boost(90.0) == pytest.approx(0.5) and ctrl.turn_boost(10.0) == pytest.approx(0.5)
    assert ctrl.turn_boost(95.0) == 1.0 and ctrl.turn_boost(0.0) == 1.0 and ctrl.turn_boost(100.0) == 1.0


def test_boost_at_full_lock_escapes_the_speed_cap() -> None:
    cmds, ctrl = run(FULL_LOCK, 150, cap=30.0, **BOOST)
    assert cmds[-1].wheel == 100 and ctrl.state == FOLLOW
    assert cmds[-1].speed == 65  # above --speed 30
    assert ctrl.debug.boost == 1.0
    plain, _ = run(FULL_LOCK, 150, cap=30.0, **REAL_CAR_CONTROL)
    assert plain[-1].speed <= 30  # without the boost the cap wins


@pytest.mark.parametrize("side", [-1, 1])
def test_boost_works_on_both_sides(side: int) -> None:
    cmds, _ = run(estimate(floor_arc(6.0, side, straight=6.0)), 150, **BOOST)
    assert cmds[-1].wheel == (100 if side > 0 else 0) and cmds[-1].speed == 65


def test_no_boost_on_a_straight_or_a_gentle_bend() -> None:
    for est in (STRAIGHT, estimate(floor_arc(60.0, 1))):
        boosted, _ = run(est, 150, **BOOST)
        plain, _ = run(est, 150, **REAL_CAR_CONTROL)
        assert boosted == plain
        assert abs(boosted[-1].wheel - 50) < 35 and boosted[-1].speed <= 30


def test_boost_is_applied_quickly_and_dropped_quickly() -> None:
    ctrl = LaneController(ControllerConfig(**BOOST))
    ctrl.set_max_speed(30)
    t = 0.0
    for _ in range(100):  # straight at the cap
        ctrl.update(STRAIGHT, t, W, H)
        t += DT
    assert ctrl._speed == pytest.approx(30.0)
    # The corner: the wheel goes to full lock, then the speed reaches the boost within ~0.2 s more.
    speeds, wheels = [], []
    for _ in range(25):
        c = ctrl.update(FULL_LOCK, t, W, H)
        speeds.append(c.speed)
        wheels.append(c.wheel)
        t += DT
    # (the first frames are a HOLD: the test path teleports, the jump check ignores it for jump_hold_s)
    near = next(i for i, w in enumerate(wheels) if w >= 90)
    assert max(speeds[:near]) <= 30  # no boost before the wheel is near full lock
    assert speeds[near + 4] == 65  # <= 4 frames (0.16 s) after the wheel reaches the boost zone
    steps = [b - a for a, b in zip(speeds, speeds[1:])]
    assert max(steps) <= 300 * DT + 1  # no step: turn_boost_accel per frame at most
    # Back on a straight: the wheel comes back and the speed drops to the cap again.
    for _ in range(25):
        c = ctrl.update(STRAIGHT, t, W, H)
        t += DT
    assert abs(c.wheel - 50) < 5 and c.speed <= 30


def test_no_boost_while_the_line_is_lost() -> None:
    """search_boost off (the controller default): the search keeps the capped search floor. The real-car profile turns
    search_boost on since race 23 (tests/pilot/test_essai23.py)."""
    ctrl = LaneController(ControllerConfig(**dict(BOOST, search_boost=False)))
    ctrl.set_max_speed(30)
    t = 0.0
    for _ in range(150):
        ctrl.update(FULL_LOCK, t, W, H)
        t += DT
    assert ctrl._speed == pytest.approx(65.0)
    out = []
    for _ in range(25):  # line lost: SEARCH at full lock, at the capped search floor, not at the boost
        out.append(ctrl.update(LaneEstimate(False), t, W, H))
        t += DT
    assert ctrl.state == "SEARCH" and out[-1].wheel == 100
    assert out[-1].speed <= 30
    assert ctrl.debug.boost == 0.0


def test_boost_never_lowers_the_speed() -> None:
    """A boost below the normal target (e.g. cap 100 and a high turn floor) changes nothing."""
    low = dict(REAL_CAR_CONTROL, turn_boost_speed=10.0)
    boosted, _ = run(FULL_LOCK, 150, cap=100.0, **low)
    plain, _ = run(FULL_LOCK, 150, cap=100.0, **REAL_CAR_CONTROL)
    assert boosted == plain


@pytest.mark.parametrize("bad", [dict(turn_boost_speed=120.0), dict(turn_boost_speed=-1.0),
                                 dict(turn_boost_from=45.0, turn_boost_full=35.0), dict(turn_boost_full=60.0),
                                 dict(turn_boost_accel=0.0)])
def test_invalid_boost_values_are_rejected(bad: dict) -> None:
    with pytest.raises(ValueError):
        ControllerConfig(**bad)


def test_profile_copy_is_not_mutated() -> None:
    cfg = ControllerConfig(**BOOST)
    assert dataclasses.replace(cfg).turn_boost_speed == 65.0 and REAL_CAR_CONTROL["turn_boost_speed"] is None
