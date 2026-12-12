"""Tests for the car motion model: straight line, turning circle, command delay, the measured "real car"."""

import math

import pytest

from src.world.sim.params import SimParams, real_car_params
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


# --- the "real car" options (all off by default, so the normal simulator car does not change) ---


def test_the_normal_car_drives_exactly_as_before():
    # Guard: the same pose, step by step, as the plain bicycle model with a command delay.
    v = Vehicle(P)
    v.reset(1.0, 2.0, 0.3)
    commands = [(50, 100), (80, 60), (100, 30), (0, 45), (58, 20)] * 6
    x, y, th, queue = 1.0, 2.0, 0.3, []
    for wheel, speed in commands:
        queue.append((wheel, speed))
        w, sp = queue.pop(0) if len(queue) > DELAY_STEPS else (50, 0)
        cm_s = sp / 100 * P.speed_max_cm_s
        x += cm_s * DT * math.cos(th)
        y += cm_s * DT * math.sin(th)
        th += cm_s / P.wheelbase_cm * math.tan(math.radians((w - 50) / 50 * P.max_steer_deg)) * DT
        assert v.step(wheel, speed) == cm_s
        assert (v.x, v.y, v.th) == (x, y, th)


def test_real_car_turns_on_a_12_cm_circle():
    p = real_car_params()
    v = Vehicle(p)
    run(v, 100, 50, 100)  # past the delay and the speed lag
    th0, arc = v.th, 0.0
    for _ in range(100):
        arc += v.step(100, 50) / p.control_hz
    assert math.isclose(arc / (v.th - th0), 12.0, rel_tol=1e-6)


def test_real_car_acts_250_ms_after_the_command():
    v = Vehicle(real_car_params())
    xs = []
    for _ in range(8):
        v.step(50, 100)
        xs.append(v.x)
    assert xs[:5] == [0.0] * 5  # 250 ms at 20 Hz = 5 steps of waiting
    assert xs[5] > 0.0


@pytest.mark.parametrize("wheel", [42, 58])
def test_inside_the_dead_zone_the_car_drives_straight(wheel):
    v = Vehicle(SimParams(steer_dead_zone=10.0))
    run(v, wheel, 50, 40)
    assert v.th == 0.0 and v.x > 0.0


@pytest.mark.parametrize("wheel, sign", [(38, -1), (62, 1)])
def test_outside_the_dead_zone_the_car_turns(wheel, sign):
    v = Vehicle(SimParams(steer_dead_zone=10.0))
    run(v, wheel, 50, 40)
    assert v.th * sign > 0.0


def test_full_lock_is_the_same_with_a_dead_zone():
    plain, dead = Vehicle(P), Vehicle(SimParams(steer_dead_zone=10.0))
    run(plain, 100, 50, 40)
    run(dead, 100, 50, 40)
    assert math.isclose(plain.th, dead.th, rel_tol=1e-9)


def test_full_lock_loses_the_turn_speed_loss():
    p = SimParams(turn_speed_loss=0.25, cmd_delay_ms=0)
    assert Vehicle(p).step(100, 100) == 0.75 * p.speed_max_cm_s
    assert Vehicle(p).step(0, 100) == 0.75 * p.speed_max_cm_s
    assert Vehicle(p).step(50, 100) == p.speed_max_cm_s  # straight: no loss


def test_speed_rises_and_falls_gradually_with_a_speed_lag():
    p = SimParams(speed_tau_up_s=0.3, speed_tau_down_s=0.6, cmd_delay_ms=0)
    v = Vehicle(p)
    step = 1 / p.control_hz
    assert math.isclose(v.step(50, 100), p.speed_max_cm_s * (1 - math.exp(-step / 0.3)))
    run(v, 50, 100, 200)
    assert math.isclose(v.step(50, 100), p.speed_max_cm_s, rel_tol=1e-6)
    assert math.isclose(v.step(50, 0), p.speed_max_cm_s * math.exp(-step / 0.6), rel_tol=1e-6)  # no brake: it coasts
    v.reset()
    assert v.step(50, 0) == 0.0  # reset also forgets the speed


def test_real_car_params_keeps_the_other_settings():
    assert real_car_params(SimParams(seed=7)).seed == 7
