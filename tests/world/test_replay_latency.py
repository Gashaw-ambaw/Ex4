"""Tests for src/world/replay_latency.py: the pilot's latency_s changes in memory only, and the turn-in summary is right."""

import pytest

from src.world import replay_latency as rl
from src.world.locate_failure import Row


def row(i, wheel, state="FOLLOW", found=True):
    return Row(index=i, t=i / 25, state=state, line_found=found, wheel=wheel, speed=26, tight=0.0)


def test_the_pilot_gets_the_asked_latency_and_the_default_is_untouched():
    from src.pilot.lane_pilot import REAL_CAR_CONTROL

    pilot = rl.make_pilot(0.9, turn_gas=50)
    assert pilot.controller.config.latency_s == pytest.approx(0.9)
    assert REAL_CAR_CONTROL["latency_s"] == pytest.approx(0.42)  # A's setting is not changed by the tool
    assert rl.make_pilot(0.42, turn_gas=50).controller.config.latency_s == pytest.approx(0.42)


def test_summary_finds_the_first_frame_at_or_below_the_wheel_limit_after_the_start():
    wheels = [50] * 60 + [40, 30, 20, 5, 0, 0]
    rows = [row(i, w) for i, w in enumerate(wheels)]
    result = rl.summarize(rows, first=0, last=len(rows))
    assert result["first_30"] == 61 and result["first_10"] == 63  # frame 61 has wheel 30, frame 63 has wheel 5


def test_summary_ignores_the_first_40_frames_where_the_car_starts():
    rows = [row(i, 0 if i < 10 else 50) for i in range(80)]  # a low wheel at the very start is not a turn-in
    assert rl.summarize(rows, first=0, last=80)["first_30"] is None


def test_summary_counts_search_frames_and_line_seen_in_the_window_only():
    rows = [row(i, 50) for i in range(100)]
    rows[70] = row(70, 50, state="SEARCH", found=False)
    rows[71] = row(71, 50, state="SEARCH", found=False)
    rows[5] = row(5, 50, state="SEARCH", found=False)  # outside the window: not counted
    result = rl.summarize(rows, first=60, last=100)
    assert result["search"] == 2 and result["seen"] == pytest.approx(38 / 40)


def test_summary_of_an_empty_window_does_not_divide_by_zero():
    assert rl.summarize([row(0, 50)], first=60, last=118)["seen"] == 0.0
