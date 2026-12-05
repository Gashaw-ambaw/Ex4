"""Tests for the car motion model: straight line, turning circle, command delay."""

import math

from src.world.sim.params import SimParams
from src.world.sim.vehicle import Vehicle

P = SimParams()
DT = 1 / P.control_hz
DELAY_STEPS = round(P.cmd_delay_ms / 1000 * P.control_hz)


def run(vehicle, wheel, speed, steps):
    for _ in range(steps):
        vehicle.step(wheel, speed)


def test_straight_line_distance_is_speed_times_time():
    v = Vehicle(P)
    v.reset(10.0, 20.0, 0.0)
    run(v, 50, 100, DELAY_STEPS + 20)  # the first DELAY_STEPS steps still run the old command (stopped)
    assert math.isclose(v.x, 10.0 + P.speed_max_cm_s * 20 * DT, rel_tol=1e-9)
    assert math.isclose(v.y, 20.0, abs_tol=1e-9)


def test_speed_zero_does_not_move():
    v = Vehicle(P)
    v.reset(5.0, 5.0, 0.7)
    run(v, 100, 0, 50)
    assert (v.x, v.y, v.th) == (5.0, 5.0, 0.7)


def test_command_acts_exactly_the_delay_later():
    v = Vehicle(P)
    v.reset(0.0, 0.0, 0.0)
    v.step(50, 100)  # command sent at step 0; no motion yet
    assert v.x == 0.0
    moved = []
    for _ in range(DELAY_STEPS + 1):
        v.step(50, 0)
        moved.append(v.x)
    assert moved[: DELAY_STEPS - 1] == [0.0] * (DELAY_STEPS - 1)  # still waiting
    assert moved[DELAY_STEPS - 1] > 0.0                             # acts at step DELAY_STEPS = delay_ms later


def test_full_right_wheel_turns_on_the_expected_circle():
    v = Vehicle(P)
    v.reset(0.0, 0.0, 0.0)
    run(v, 100, 50, DELAY_STEPS)  # fill the delay queue
    th0, x0, y0 = v.th, v.x, v.y
    run(v, 100, 50, 200)
    arc = P.speed_max_cm_s * 0.5 * 200 * DT
    radius = arc / (v.th - th0)
    expected = P.wheelbase_cm / math.tan(math.radians(P.max_steer_deg))
    assert math.isclose(radius, expected, rel_tol=0.02)
    assert v.th > th0  # wheel 100 = right = positive heading change


def test_full_left_wheel_turns_the_other_way():
    v = Vehicle(P)
    v.reset(0.0, 0.0, 0.0)
    run(v, 0, 50, DELAY_STEPS + 40)
    assert v.th < 0.0
