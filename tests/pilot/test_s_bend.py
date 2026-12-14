"""S-bend options (2026-12-11, races 15/17/19/21b): search side after a jump (in the real-car profile); S anticipation
and no boost against the bend (off everywhere: slightly worse in the simulator).

Deterministic, no images: floor paths projected with the controller's camera model (see test_real_steering.py).
"""

from __future__ import annotations

import math

import pytest

from src.pilot.controller import SEARCH, ControllerConfig, LaneController
from src.pilot.lane_detector import LaneEstimate
from src.pilot.lane_pilot import REAL_CAR_CONTROL

from tests.pilot.test_real_steering import DT, H, W, estimate, floor_arc

S_KEYS = ("s_anticipation", "s_no_boost", "side_after_jump")


def floor_path(start: tuple[float, float], heading_deg: float, pieces: list[tuple[float, float]],
               step: float = 0.5) -> list[tuple[float, float]]:
    """Floor points (forward, right) from ``start``, heading in degrees (+ = right), then pieces of
    (length cm, curvature 1/cm, + = turning right)."""
    f, r = start
    th = math.radians(heading_deg)
    pts = [(f, r)]
    for length, k in pieces:
        for _ in range(int(length / step)):
            th += k * step
            f, r = f + step * math.cos(th), r + step * math.sin(th)
            pts.append((f, r))
    return [p for p in pts if p[0] > 0]


# Near part of the line to the right of the car and running to the right, then a tight LEFT bend: an S seen from the
# outside of the first (right) bend, as in race 21b at 8.6 s and race 19 at 17.3 s (mirrored).
S_RIGHT_THEN_LEFT = estimate(floor_path((4.0, 2.0), 25.0, [(10.0, 0.0), (25.0, -0.10)]))
SHARP_RIGHT_THEN_LEFT = estimate(floor_path((4.0, 3.0), 50.0, [(6.0, 0.0), (25.0, -0.12)]))
ONE_BEND = estimate(floor_arc(20.0, 1, straight=10.0))  # a single right bend: no S


def run(est: LaneEstimate, n: int, cap: float = 30.0, **cfg) -> tuple[list, LaneController]:
    ctrl = LaneController(ControllerConfig(**cfg))
    ctrl.set_max_speed(cap)
    cmds = [ctrl.update(est, i * DT, W, H) for i in range(n)]
    return cmds, ctrl


def test_options_are_off_by_default_and_only_the_side_fix_is_in_the_real_car_profile() -> None:
    cfg = ControllerConfig()
    assert cfg.s_anticipation == 0.0 and cfg.s_no_boost is False and cfg.side_after_jump is False
    assert REAL_CAR_CONTROL["side_after_jump"] is True
    assert "s_anticipation" not in REAL_CAR_CONTROL and "s_no_boost" not in REAL_CAR_CONTROL  # rejected in the simulator


@pytest.mark.parametrize("bad", [dict(s_anticipation=-0.1), dict(s_anticipation=2.5), dict(s_no_boost_k=-1.0)])
def test_invalid_values_are_rejected(bad: dict) -> None:
    with pytest.raises(ValueError):
        ControllerConfig(**bad)


@pytest.mark.parametrize("est", [S_RIGHT_THEN_LEFT, ONE_BEND, estimate(floor_arc(None))])
def test_off_gives_identical_commands(est: LaneEstimate) -> None:
    base = dict(REAL_CAR_CONTROL, side_after_jump=False)
    plain, _ = run(est, 80, **base)
    off, _ = run(est, 80, **dict(base, s_anticipation=0.0, s_no_boost=False, s_no_boost_k=0.5))
    assert plain == off
    on, _ = run(est, 80, **REAL_CAR_CONTROL)  # the side fix changes nothing while the line is seen without jumps
    assert on == plain


def test_far_bend_is_seen_against_the_request_in_an_s() -> None:
    _, ctrl = run(S_RIGHT_THEN_LEFT, 40, **REAL_CAR_CONTROL)
    assert ctrl.debug.heading > 0  # pure pursuit asks for a right turn (near part of the line)...
    assert ctrl.debug.far_k < -0.02  # ...while the line beyond the target turns left


def test_anticipation_unwinds_earlier_in_an_s() -> None:
    plain, _ = run(S_RIGHT_THEN_LEFT, 40, **REAL_CAR_CONTROL)
    anti, _ = run(S_RIGHT_THEN_LEFT, 40, **dict(REAL_CAR_CONTROL, s_anticipation=0.5))
    assert plain[-1].wheel > 55  # without: still steering right, towards the near part of the line
    assert anti[-1].wheel < plain[-1].wheel - 5  # with: clearly less right (towards the coming left bend)


@pytest.mark.parametrize("est", [ONE_BEND, estimate(floor_arc(15.0, -1, straight=8.0)), estimate(floor_arc(None))])
def test_anticipation_changes_nothing_without_an_s(est: LaneEstimate) -> None:
    plain, _ = run(est, 80, **REAL_CAR_CONTROL)
    anti, _ = run(est, 80, **dict(REAL_CAR_CONTROL, s_anticipation=1.0))
    assert anti == plain


def test_no_boost_while_the_line_ahead_turns_the_other_way() -> None:
    boost = dict(REAL_CAR_CONTROL, turn_boost_speed=65.0, lookahead_cm=12.0)  # the synthetic S is built for 12 cm
    cmds, ctrl = run(SHARP_RIGHT_THEN_LEFT, 80, **boost)
    assert cmds[-1].wheel >= 85 and cmds[-1].speed > 30  # near full right lock: the boost lifts the speed above the cap
    gated, gctrl = run(SHARP_RIGHT_THEN_LEFT, 80, **dict(boost, s_no_boost=True))
    assert gated[-1].wheel >= 85 and gated[-1].speed <= 30 and gctrl.debug.boost == 0.0
    # a real (single) tight bend keeps its boost
    tight = estimate(floor_arc(5.0, 1, straight=6.0, end=14.0))  # a quarter circle tighter than the car
    a, _ = run(tight, 150, **boost)
    b, _ = run(tight, 150, **dict(boost, s_no_boost=True))
    assert a == b and b[-1].speed > 30  # boosted above the cap in both


def _jump_then_loss(**cfg) -> tuple[list, LaneController]:
    """Follow a left bend for 1 s, then the line jumps far to the right (held, then accepted for 3 frames), then lost."""
    ctrl = LaneController(ControllerConfig(**cfg))
    ctrl.set_max_speed(30)
    left = estimate(floor_arc(15.0, -1, straight=4.0))
    across = estimate(floor_path((6.0, 4.0), 80.0, [(12.0, 0.0)]))  # a line just ahead, far to the right
    lost = LaneEstimate(False, (), 0.0)
    seq = [left] * 25 + [across] * 12 + [lost] * 20
    cmds = [ctrl.update(e, i * DT, W, H) for i, e in enumerate(seq)]
    return cmds, ctrl


def test_one_frame_after_a_jump_cannot_flip_the_search_side() -> None:
    cmds, ctrl = _jump_then_loss(**dict(REAL_CAR_CONTROL, side_after_jump=False))
    assert ctrl.state == SEARCH and cmds[-1].wheel > 50  # the bug (race 17, 9.53 s): searches to the RIGHT
    fixed, fctrl = _jump_then_loss(**REAL_CAR_CONTROL)
    assert fctrl.state == SEARCH and fixed[-1].wheel < 10  # searches to the left, where the line went
