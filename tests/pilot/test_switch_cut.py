"""Switch throttle cut (2026-12-14, lab run essai2 on lecturer track #1): no throttle while the wheel swings from one
full lock to the other, then straight back to the normal speed logic. Deterministic, no images."""

from __future__ import annotations

import pytest

from src.pilot.controller import ControllerConfig, LaneController
from src.pilot.lane_pilot import REAL_CAR_CONTROL

from tests.pilot.test_real_steering import DT, H, W, estimate, floor_arc

RIGHT = estimate(floor_arc(6.0, 1, straight=6.0))  # far tighter than the car: full right lock
LEFT = estimate(floor_arc(6.0, -1, straight=6.0))  # full left lock
STRAIGHT = estimate(floor_arc(None))
CUT = dict(switch_cut=True, jump_cm=100.0, min_speed=26.0, turn_min_speed=50.0)  # no jump check: tests the cut only


def drive(ctrl: LaneController, seq: list) -> list:
    """seq = [(estimate, frames), ...]; returns (command, debug) per frame."""
    out, i = [], 0
    for est, n in seq:
        for _ in range(n):
            cmd = ctrl.update(est, i * DT, W, H)
            out.append((cmd, ctrl.debug))
            i += 1
    return out


def make(**cfg) -> LaneController:
    ctrl = LaneController(ControllerConfig(**cfg))
    ctrl.set_max_speed(60.0)
    return ctrl


@pytest.mark.parametrize("first, second, side", [(RIGHT, LEFT, -1), (LEFT, RIGHT, 1)])
def test_cut_triggers_on_a_full_lock_switch_and_ends_on_the_new_side(first, second, side) -> None:
    out = drive(make(**CUT), [(first, 75), (second, 40)])
    before = out[74][0]
    assert abs(before.wheel - 50) >= 45 and before.speed >= 45  # full lock (wheel_max 95), turn floor ~47
    cut = [k for k, (_, d) in enumerate(out) if d.switch_cut]
    assert cut and cut[0] == 75  # fires on the first frame asking for the other side
    assert all(out[k][0].speed == 0 for k in cut)
    end = cut[-1] + 1
    assert cut == list(range(75, end))  # one single cut
    assert (out[end][0].wheel - 50) * side >= 30  # ended because the wheel reached the new side (well before 1 s)
    assert (end - 75) * DT < 1.0
    assert out[end][0].speed >= 40  # resumed at once at the turn floor, no stall
    assert not any(d.switch_cut for _, d in out[end:])


def test_cut_ends_on_the_timeout_when_the_wheel_is_slow() -> None:
    out = drive(make(**CUT, max_wheel_rate=30.0, switch_cut_s_max=0.6), [(RIGHT, 100), (LEFT, 60)])
    cut = [k for k, (_, d) in enumerate(out) if d.switch_cut]
    assert cut[0] == 100 and len(cut) == round(0.6 / DT)  # 0.6 s of cut, then over (wheel still not on the left)
    end = cut[-1] + 1
    assert out[end][0].wheel > 15 and out[end][0].speed >= 26
    assert not any(d.switch_cut for _, d in out[end:])  # no new cut without a new full lock


def test_off_by_default_and_no_cut_on_straight_or_from_a_small_turn() -> None:
    assert ControllerConfig().switch_cut is False and REAL_CAR_CONTROL["switch_cut"] is False
    plain = drive(make(jump_cm=100.0), [(RIGHT, 75), (LEFT, 40)])
    assert not any(d.switch_cut for _, d in plain) and min(c.speed for c, _ in plain[75:]) > 0
    straight = drive(make(**CUT), [(STRAIGHT, 75), (LEFT, 40), (STRAIGHT, 40), (RIGHT, 40)])
    assert not any(d.switch_cut for _, d in straight[:115])  # straight -> left: no previous full lock


def test_bad_values_are_rejected() -> None:
    with pytest.raises(ValueError):
        ControllerConfig(switch_cut_s_max=0.0)
    with pytest.raises(ValueError):
        ControllerConfig(switch_cut_speed=120.0)
