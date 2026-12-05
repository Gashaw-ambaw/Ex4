"""Tests for the drive loop and the run score (distance, off-road, lap), and a smoke run with the real pilot."""

import numpy as np

from src.common import Command, Frame, Pilot, PilotOutput
from src.pilot.lane_pilot import LanePilot
from src.world.sim.loop import drive
from src.world.sim.params import SimParams
from src.world.sim.simulator import Simulator

P = SimParams()
FAST = SimParams(supersample=1)  # coarser rendering: these tests do not look at the image


class FixedPilot(Pilot):
    """Always the same command (a stand-in pilot for the tests)."""

    def __init__(self, wheel, speed):
        self.command = Command(wheel, speed)

    def process(self, frame: Frame) -> PilotOutput:
        return PilotOutput(self.command)

    def reset(self) -> None:
        pass


def test_straight_driving_distance_matches_speed_and_time():
    score = drive(Simulator(FAST), FixedPilot(50, 30), max_frames=40)
    expected = 0.30 * P.speed_max_cm_s * (40 - round(P.cmd_delay_ms / 1000 * P.control_hz)) / P.control_hz
    assert abs(score.distance_cm - expected) < 0.1 and score.frames == 40
    assert score.offroad_s == 0.0 and score.first_off_cm is None


def test_driving_straight_off_the_road_stops_the_run_and_records_where():
    score = drive(Simulator(FAST), FixedPilot(50, 100), max_frames=2000)
    assert score.frames < 2000 and score.offroad_s > 0.5
    assert score.first_off_cm is not None and not score.full_lap


def test_a_run_without_a_lap_reports_no_lap_time():
    score = drive(Simulator(FAST), FixedPilot(50, 0), max_frames=20)
    assert not score.full_lap and score.lap_time_s is None and score.checkpoints_passed == 0


def test_score_can_be_listed_as_a_plain_dict():
    d = drive(Simulator(FAST), FixedPilot(50, 0), max_frames=5).as_dict()
    assert {"frames", "distance_cm", "time_s", "offroad_s", "first_off_cm", "checkpoints_passed", "full_lap"} <= set(d)


def test_smoke_the_real_lane_pilot_follows_the_first_straight():
    pilot = LanePilot()
    pilot.set_max_speed(15)
    score = drive(Simulator(P), pilot, max_frames=60)
    assert score.frames == 60 and score.distance_cm > 10
    assert score.line_found_frames > 30  # the detector sees the dashed line on the start straight
