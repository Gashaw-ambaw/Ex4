"""Tests for the trial pilot: pure pursuit on the dashes, dash memory, and the SCAN/TRACK/MEMORY/RECOVER/STOPPED states."""

import math

import numpy as np
import pytest

from src.common import Frame
from src.pilot.lane_detector import LaneEstimate
from src.pilot.trial.trial_pilot import TrialEyesPilot, TrialPilot, _curvature, _target, _wheel_for
from src.world.sim.measured_car import MeasuredParams, MeasuredVehicle
from tests.pilot.trial_helpers import CAM, bend, floor_image, straight

DT = 0.04  # s between frames


class Run:
    """Feeds frames to a pilot with a running clock."""

    def __init__(self, pilot):
        self.pilot, self.i = pilot, 0

    def feed(self, image, n=1):
        for _ in range(n):
            out = self.pilot.process(Frame(image, self.i, self.i * DT))
            self.i += 1
        return out


def blank():
    return floor_image([])


def test_scan_sends_speed_0():
    run = Run(TrialPilot(CAM))
    out = run.feed(floor_image(straight()), 5)  # not calibrated yet
    assert run.pilot.state == "SCAN" and out.command.speed == 0 and out.command.wheel == 50
    out = run.feed(blank(), 20)  # a car that does not see the track never starts
    assert run.pilot.state == "SCAN" and out.command.speed == 0


def test_straight_line_gives_wheel_near_straight():
    run = Run(TrialPilot(CAM))
    out = run.feed(floor_image(straight()), 15)
    assert run.pilot.state == "TRACK" and out.line_found
    assert 40 <= out.command.wheel <= 52 and out.command.speed == 40  # the car's real straight is wheel 45.5


@pytest.mark.parametrize("side", [-1, 1], ids=["left", "right"])
def test_left_and_right_bends_steer_to_their_side(side):
    run = Run(TrialPilot(CAM))
    run.feed(floor_image(straight()), 12)
    out = run.feed(floor_image(bend(side, straight_cm=8.0, radius=10.0)), 10)
    assert out.command.wheel < 42 if side < 0 else out.command.wheel > 49  # to its side of the real straight, 45.5
    assert out.command.speed > 40  # more throttle when the wheel is turned


def test_state_order_track_memory_recover_stopped():
    run = Run(TrialPilot(CAM))
    run.feed(floor_image(bend(1, straight_cm=8.0, radius=10.0)), 15)
    seen = []
    for _ in range(80):  # 3.2 s with nothing in sight
        out = run.feed(blank())
        if not seen or seen[-1] != run.pilot.state:
            seen.append(run.pilot.state)
    assert seen == ["MEMORY", "RECOVER", "STOPPED"]
    assert out.command.speed == 0 and out.command.wheel == 50


def test_recover_turns_to_the_side_the_line_went():
    run = Run(TrialPilot(CAM))
    run.feed(floor_image(bend(1, straight_cm=8.0, radius=10.0)), 15)
    out = run.feed(blank(), 25)  # 1 s: past the memory, still searching
    assert run.pilot.state == "RECOVER" and out.command.wheel == 100


def test_restart_after_stop_needs_half_a_second():
    run = Run(TrialPilot(CAM))
    run.feed(floor_image(straight()), 15)
    run.feed(blank(), 80)
    out = run.feed(floor_image(straight()), 10)  # 0.4 s of line
    assert run.pilot.state == "STOPPED" and out.command.speed == 0
    out = run.feed(floor_image(straight()), 5)
    assert run.pilot.state == "TRACK" and out.command.speed > 0


def test_speed_never_exceeds_the_cap():
    pilot = TrialPilot(CAM)
    pilot.set_max_speed(30)
    run = Run(pilot)
    speeds = [run.feed(floor_image(bend(1, straight_cm=8.0, radius=10.0))).command.speed for _ in range(20)]
    assert max(speeds) == 30


def test_reset_goes_back_to_scan():
    run = Run(TrialPilot(CAM))
    run.feed(floor_image(straight()), 15)
    run.pilot.reset()
    assert run.feed(floor_image(straight())).command.speed == 0 and run.pilot.state == "SCAN"


def test_trial_eyes_uses_the_current_controller():
    run = Run(TrialEyesPilot(CAM))
    out = run.feed(floor_image(straight()), 30)
    assert out.line_found and out.command.speed > 0 and 35 <= out.command.wheel <= 65


def test_the_image_is_not_modified():
    image = floor_image(straight())
    copy = image.copy()
    Run(TrialPilot(CAM)).feed(image, 3)
    assert np.array_equal(image, copy)


def test_the_pilot_steers_with_the_same_model_as_the_measured_car():
    car = MeasuredVehicle(MeasuredParams())
    for wheel in range(101):
        assert _curvature(wheel) == pytest.approx(car._curvature(wheel), abs=1e-9)
    assert _curvature(0) == pytest.approx(-1 / 13.6)  # full left = byte 0x30, MEASURED 2026-12-24
    for wheel in (0, 5, 20, 35, 60, 80, 100):
        assert _wheel_for(_curvature(wheel)) == pytest.approx(wheel, abs=0.01)


@pytest.mark.parametrize("side", [-1, 1], ids=["left", "right"])
def test_a_car_a_little_inside_a_bend_keeps_turning_with_it(side):
    # Car runs back4-back6: 1.5 cm inside, a near target threw the wheel to the other side just before the bend tightens.
    radius, inside = 20.0, 1.5  # cm
    angles = [2.0 * i / radius for i in range(1, 10)]  # a dash point every 2 cm of the bend
    path = [(radius * math.sin(a), side * (radius * (1 - math.cos(a)) - inside)) for a in angles]
    _, right = _target(path)
    assert side * right > 0  # the point to steer at is still on the side of the bend


# --- found by the code review ---

def test_the_end_of_a_remembered_line_does_not_throw_the_wheel_to_full_lock():
    pilot = TrialPilot(CAM)
    pilot._last_t, pilot._speed, pilot._wheel = 0.0, 40.0, 45.5
    for path in ([(4.4, 0.5)], [(2.0, 0.3)]):  # one dash left, almost under the camera
        pilot._wheel = 45.5
        assert 30 <= pilot._follow(path, 40, LaneEstimate(False), 0.2).command.wheel <= 70


def test_single_frames_of_a_false_line_do_not_keep_the_car_searching_forever():
    run = Run(TrialPilot(CAM))
    run.feed(floor_image(bend(1, straight_cm=8.0, radius=10.0)), 15)
    for _ in range(8):
        run.feed(blank(), 60)
        out = run.feed(floor_image(straight(count=3)))
    assert run.pilot.state == "STOPPED" and out.command.speed == 0


def test_a_lost_straight_line_stops_the_car_instead_of_turning():
    run = Run(TrialPilot(CAM))
    run.feed(floor_image(straight(right=0.3)), 15)
    out = run.feed(blank(), 25)
    assert run.pilot.state == "STOPPED" and out.command.speed == 0 and out.command.wheel == 50
