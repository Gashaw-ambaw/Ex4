"""Race 23 (2026-12-12, track1, left the road at the start of the S): search at full lock with the turn throttle, and
edge follow only along an edge close to the car. See docs/pilot/controller_notes.md "essai23 analysis, 2026-12-12".

Deterministic, no images: floor paths projected with the controller's camera model.
"""

from __future__ import annotations

import numpy as np
import pytest

from src.pilot.controller import SEARCH, ControllerConfig, LaneController, edge_follow_path
from src.pilot.lane_detector import LaneEstimate
from src.pilot.lane_pilot import REAL_CAR_CONTROL

from tests.pilot.test_real_steering import DT, H, W, estimate, floor_arc

FULL_LOCK = estimate(floor_arc(6.0, -1, straight=6.0))  # far tighter than the car: full LEFT lock
STRAIGHT = estimate(floor_arc(None))
BOOST = dict(REAL_CAR_CONTROL, turn_boost_speed=70.0)


def _corner_then_lost(n_lost: int = 25, **cfg) -> tuple[list, LaneController]:
    """Follow a sharp left corner at full lock, then the line disappears (out of view, as in race 23 at 6.85 s)."""
    ctrl = LaneController(ControllerConfig(**cfg))
    ctrl.set_max_speed(30)
    t = 0.0
    for _ in range(150):
        ctrl.update(FULL_LOCK, t, W, H)
        t += DT
    out = []
    for _ in range(n_lost):
        out.append(ctrl.update(LaneEstimate(False), t, W, H))
        t += DT
    return out, ctrl


# ---------------------------------------------------------------- search_boost
def test_search_boost_is_off_by_default() -> None:
    assert ControllerConfig().search_boost is False


def test_without_search_boost_the_search_is_slow() -> None:
    out, ctrl = _corner_then_lost(**dict(BOOST, search_boost=False))
    assert ctrl.state == SEARCH and out[-1].wheel == 0 and out[-1].speed <= 30 and ctrl.debug.boost == 0.0


def test_search_boost_keeps_the_turn_throttle_at_full_lock() -> None:
    out, ctrl = _corner_then_lost(**dict(BOOST, search_boost=True))
    assert ctrl.state == SEARCH and out[-1].wheel == 0
    assert all(c.speed == 70 for c in out)  # no drop to the scrubbing 0x93 while turning blind
    assert ctrl.debug.boost == 1.0


def test_search_boost_needs_the_turn_boost() -> None:
    """search_boost alone (turn_boost_speed None) changes nothing."""
    plain, _ = _corner_then_lost(**dict(REAL_CAR_CONTROL, search_boost=False))
    same, _ = _corner_then_lost(**dict(REAL_CAR_CONTROL, search_boost=True))
    assert plain == same


def test_search_boost_not_when_searching_straight_on() -> None:
    """Lost on a straight: the search goes straight on, no full lock, so no boost: slow as before."""
    for flag in (False, True):
        ctrl = LaneController(ControllerConfig(**dict(BOOST, search_boost=flag)))
        ctrl.set_max_speed(30)
        t = 0.0
        for _ in range(100):
            ctrl.update(STRAIGHT, t, W, H)
            t += DT
        for _ in range(25):
            c = ctrl.update(LaneEstimate(False), t, W, H)
            t += DT
        assert ctrl.state == SEARCH and abs(c.wheel - 50) < 5 and c.speed <= 30 and ctrl.debug.boost == 0.0


def test_search_boost_stops_at_the_search_timeout() -> None:
    out, ctrl = _corner_then_lost(n_lost=int(8.5 / DT), **dict(BOOST, search_boost=True))
    assert ctrl.state != SEARCH and out[-1].speed == 0  # the safety stop is unchanged


# ---------------------------------------------------------------- edge follow range
def _line(r: float, f0: float, f1: float) -> tuple[tuple[float, float], ...]:
    return tuple((float(f), r) for f in np.linspace(f0, f1, 30))


def test_edge_follow_ignores_an_edge_beyond_the_range() -> None:
    """Race 23, 8.0-8.9 s: the only edge seen was 20-30 cm ahead, across the off-road pocket of the S. With the
    range at one road width (13 cm) it is not followed; an edge beside the car still is."""
    far = (_line(-12.0, 18.0, 40.0),)
    assert edge_follow_path(far, 6.5, 30.0)  # the old range takes it
    assert edge_follow_path(far, 6.5, 13.0) == []
    near = (_line(-8.0, 5.0, 40.0),)
    assert edge_follow_path(near, 6.5, 13.0)


def test_far_edge_does_not_unwind_the_search() -> None:
    far = LaneEstimate(False, edges_ground=(_line(-12.0, 18.0, 40.0),))

    def lost_wheels(**cfg) -> list[int]:
        ctrl = LaneController(ControllerConfig(**cfg))
        ctrl.set_max_speed(30)
        t = 0.0
        for _ in range(150):
            ctrl.update(FULL_LOCK, t, W, H)
            t += DT
        out = []
        for _ in range(25):
            out.append(ctrl.update(far, t, W, H).wheel)
            t += DT
        return out

    assert lost_wheels(**dict(REAL_CAR_CONTROL, edge_follow_range_cm=30.0))[-1] > 10  # the far edge unwinds the lock
    assert all(w == 0 for w in lost_wheels(**dict(REAL_CAR_CONTROL, edge_follow_range_cm=13.0)))  # keeps searching left


@pytest.mark.parametrize("cfg", [{}, REAL_CAR_CONTROL])
def test_default_pilot_unchanged(cfg: dict) -> None:
    """The default controller keeps the old values (search without boost, edge follow range 30)."""
    c = ControllerConfig()
    assert c.search_boost is False and c.edge_follow_range_cm == 30.0
    a, _ = _corner_then_lost(**cfg)
    b, _ = _corner_then_lost(**dict(cfg, search_boost=False))
    assert a == b


def test_profile_has_both_race23_options() -> None:
    """REAL_CAR_CONTROL: search boost on (it only acts with --turn-gas) and edge follow within one road width."""
    assert REAL_CAR_CONTROL["search_boost"] is True and REAL_CAR_CONTROL["turn_boost_speed"] is None
    assert REAL_CAR_CONTROL["edge_follow_range_cm"] == REAL_CAR_CONTROL["road_width_cm"] == 13.0
