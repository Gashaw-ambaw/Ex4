"""Tests for the dash memory: the car's motion from the dashes themselves, and the remembered line."""

import math

import pytest

from src.pilot.trial.dash_memory import DashMemory

LINE = [(7.0 + 4.0 * i, 0.3 * i) for i in range(5)]  # (forward, right) cm


def moved(points, forward_cm, turn_deg):
    """The same floor points after the car drove forward_cm and then turned turn_deg to the right."""
    a = math.radians(turn_deg)
    c, s = math.cos(a), math.sin(a)
    return [((f - forward_cm) * c + r * s, -(f - forward_cm) * s + r * c) for f, r in points]


def test_motion_is_recovered():
    m = DashMemory(4.0)
    m.update(LINE, 0.0, chain=LINE)
    now = moved(LINE, 0.7, 2.0)
    m.update(now, 0.04)
    for got, want in zip(m.path(), now):
        assert math.dist(got, want) < 0.1
    assert m.turn_deg == pytest.approx(2.0, abs=0.3)


def test_one_wrong_dash_does_not_bend_the_motion():
    m = DashMemory(4.0)
    m.update(LINE, 0.0, chain=LINE)
    now = moved(LINE, 0.7, 0.0)
    now[2] = (now[2][0] + 0.9, now[2][1] - 0.9)  # a badly measured dash
    m.update(now, 0.04)
    assert math.dist(m.path()[4], moved(LINE, 0.7, 0.0)[4]) < 0.3


def test_the_line_moves_on_with_no_dash_in_sight():
    m = DashMemory(4.0)
    m.update(LINE, 0.0, chain=LINE)
    m.update(moved(LINE, 0.7, 0.0), 0.04)
    m.update([], 0.08)  # nothing seen: keep the last motion
    assert m.path()[0][0] == pytest.approx(moved(LINE, 1.4, 0.0)[0][0], abs=0.15)
    assert m.age_s == pytest.approx(0.08)


def test_standing_car_keeps_the_dashes_still():
    m = DashMemory(4.0)
    m.update(LINE, 0.0, chain=LINE)
    for i in range(1, 10):
        m.update(LINE, 0.04 * i)
    assert all(math.dist(a, b) < 0.05 for a, b in zip(m.path(), LINE))


def test_memory_expires_after_0_6_s():
    m = DashMemory(4.0)
    m.update(LINE, 0.0, chain=LINE)
    m.update([], 0.5)
    assert m.path()
    m.update([], 0.65)
    assert m.path() == []


def test_a_big_jump_clears_the_memory():
    m = DashMemory(4.0)
    m.update(LINE, 0.0, chain=LINE)
    m.update([(f + 2.0, r + 9.0) for f, r in LINE], 0.04)  # the car was lifted and put somewhere else
    assert m.path() == []


def test_points_behind_the_car_are_dropped():
    m = DashMemory(4.0)
    m.update(LINE, 0.0, chain=LINE)
    for i in range(1, 9):
        m.update(moved(LINE, 1.0 * i, 0.0), 0.04 * i)
    assert all(f > 0 for f, _ in m.path()) and len(m.path()) == 4  # the dash at 7 cm is behind after 8 cm


def test_a_late_frame_moves_the_line_by_the_time_that_passed():
    m = DashMemory(4.0)
    m.update(LINE, 0.0, chain=LINE)
    m.update(moved(LINE, 0.7, 0.0), 0.04)
    m.update([], 0.34)  # a WiFi gap: 0.3 s at 17.5 cm/s
    assert m.path()[0][0] == pytest.approx(7.0 - 0.7 - 5.25, abs=0.2)
