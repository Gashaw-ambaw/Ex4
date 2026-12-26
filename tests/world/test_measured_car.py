"""Tests for the measured car: turning circle, speed per throttle byte, speed lag and delay (A's videos 2026-12-13)."""

import math

import pytest

from src.world.car import CAR_CAMERA_PITCH_DEG, THROTTLE_MAX
from src.world.sim.loop import offroad_spans
from src.world.sim.measured_car import MeasuredParams, MeasuredVehicle
from src.world.sim.params import SimParams
from src.world.sim.simulator import Simulator
from src.world.sim.vehicle import Vehicle

STRAIGHT = 46  # wheel inside the measured dead band, so the car does not turn at all


def car(**changes) -> MeasuredVehicle:
    return MeasuredVehicle(MeasuredParams(**{"cmd_delay_ms": 0, **changes}))


def run(v, wheel, speed, steps) -> float:
    for _ in range(steps):
        cm_s = v.step(wheel, speed)
    return cm_s


def radius_cm(v, wheel) -> float:
    run(v, wheel, 100, 200)  # steady speed first
    th0, arc = v.th, 0.0
    for _ in range(100):
        arc += v.step(wheel, 100) / v.p.control_hz
    return arc / (v.th - th0)  # + = turning right


@pytest.mark.parametrize("wheel, expected", [(100, 12.87), (0, -13.6)])
def test_full_lock_radius_is_the_measured_one_and_not_the_same_on_both_sides(wheel, expected):
    assert math.isclose(radius_cm(car(), wheel), expected, rel_tol=0.02)


def test_a_left_command_up_to_byte_0x40_turns_as_it_did_before():
    # wheel 26 now sends the byte that wheel 20 sent with full left at 0x40 (about 0x5A).
    old = -0.00153 * (abs(20 - 45.5) - 3.7)
    assert car()._curvature(26) == pytest.approx(old, rel=0.01)


def test_wheel_50_drifts_right_on_a_wide_circle():
    assert 700 < radius_cm(car(), 50) < 900  # measured: the car's real straight is at wheel 45.5


def test_inside_the_dead_band_the_car_drives_straight():
    v = car()
    run(v, STRAIGHT, 100, 100)
    assert v.th == 0.0 and v.x > 0.0


@pytest.mark.parametrize("byte, cm_s", [(0x93, 16.3), (0x94, 18.77), (0x96, 23.7), (0x99, 29.3), (0x9A, 31.3),
                                        (0x9B, 32.8), (0xA0, 32.8)])
def test_steady_straight_speed_follows_the_byte_table(byte, cm_s):
    # speed 100 % sends exactly throttle_max, so the byte under test is the one that reaches the car.
    assert math.isclose(run(car(throttle_max=byte), STRAIGHT, 100, 300), cm_s, rel_tol=1e-3)


def test_speed_percent_goes_through_the_car_byte_conversion():
    # A's essais: 30 % with --throttle-max 0xA0 is byte 0x93.
    assert math.isclose(run(car(throttle_max=0xA0), STRAIGHT, 30, 300), 16.3, rel_tol=1e-3)


def test_speed_zero_does_not_move():
    v = car()
    run(v, 100, 0, 50)
    assert (v.x, v.y, v.th) == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("byte, wheel, cm_s", [(0x93, 0, 16.3 * 0.55), (0x96, 100, 23.7 * 0.8),
                                               (0x96, 75, 23.7 * (1 - 0.2 * (25.8 / 50.8) ** 2))])
def test_turning_slows_the_car_quadratically_and_more_at_low_throttle(byte, wheel, cm_s):
    assert math.isclose(run(car(throttle_max=byte), wheel, 100, 300), cm_s, rel_tol=1e-3)


@pytest.mark.parametrize("byte, cm_s, tau", [(0x93, 16.3, 0.5), (0x96, 23.7, 0.2)])
def test_speed_rises_with_the_measured_lag(byte, cm_s, tau):
    assert math.isclose(car(throttle_max=byte).step(STRAIGHT, 100), cm_s * (1 - math.exp(-0.05 / tau)), rel_tol=1e-6)


def test_stop_brakes_the_car_within_a_fifth_of_a_second():
    v = car()
    run(v, STRAIGHT, 100, 200)
    assert run(v, STRAIGHT, 0, 4) < 0.1 * 23.7


def test_less_throttle_without_stop_slows_gently():
    v = car()
    run(v, STRAIGHT, 100, 300)
    assert math.isclose(v.step(STRAIGHT, 1), 5.0 + (23.7 - 5.0) * math.exp(-0.05 / 0.3), rel_tol=1e-3)


def test_the_command_acts_400_ms_later():
    v = MeasuredVehicle(MeasuredParams())
    xs = []
    for _ in range(9):
        v.step(STRAIGHT, 100)
        xs.append(v.x)
    assert xs[:8] == [0.0] * 8 and xs[8] > 0.0  # 400 ms at 20 Hz = 8 steps of waiting


def test_measured_camera_and_default_throttle():
    p = MeasuredParams()
    assert (p.cam_height_cm, p.cam_pitch_deg, p.throttle_max) == (3.4, CAR_CAMERA_PITCH_DEG, THROTTLE_MAX)


def test_simulator_drives_the_measured_car_only_for_measured_params():
    assert type(Simulator(MeasuredParams()).vehicle) is MeasuredVehicle
    assert type(Simulator(SimParams()).vehicle) is Vehicle  # the stock car does not change


class RoadUpTo:
    """A track whose road is everything left of x = 10 cm."""

    def on_road(self, x, y):
        return x < 10


@pytest.mark.parametrize("xs, spans", [
    ([0] * 40, []),
    ([0] * 10 + [20] * 20 + [0] * 10, [(0.5, 1.5)]),  # path[i] is the position at i / 20 s
    ([0] * 10 + [20] * 5, [(0.5, None)]),  # still off at the end
])
def test_offroad_spans_say_when_the_car_left_and_came_back(xs, spans):
    assert offroad_spans(RoadUpTo(), [(x, 0.0, 0.0) for x in xs], 20) == spans


def test_speed_scale_makes_the_whole_car_faster_and_the_default_changes_nothing():
    one = run(car(throttle_max=0x96), STRAIGHT, 100, 300)
    fast = run(car(throttle_max=0x96, speed_scale=1.2), STRAIGHT, 100, 300)
    assert math.isclose(one, 23.7, rel_tol=1e-3) and math.isclose(fast, 1.2 * 23.7, rel_tol=1e-3)
