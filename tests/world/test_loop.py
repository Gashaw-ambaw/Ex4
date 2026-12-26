"""Tests for the drive loop and the run score (distance, off-road, lap), and a smoke run with the real pilot."""

import math

import numpy as np
import pytest

from src.common import Command, Frame, Pilot, PilotOutput
from src.pilot.lane_pilot import LanePilot
from src.world.sim.loop import BODY_FRONT_CM, BODY_HALF_WIDTH_CM, body_over_cm, drive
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
    # Speed 30% for 40 frames. The first few frames do nothing because the car has a command delay.
    score = drive(Simulator(FAST), FixedPilot(50, 30), max_frames=40)
    expected = 0.30 * P.speed_max_cm_s * (40 - round(P.cmd_delay_ms / 1000 * P.control_hz)) / P.control_hz
    assert abs(score.distance_cm - expected) < 0.1 and score.frames == 40
    assert score.offroad_s == 0.0 and score.first_off_cm is None and score.departures == 0


def test_driving_straight_off_the_road_stops_the_run_and_records_where():
    # Full speed with the wheel straight: the car leaves the road at the first corner and the run stops early.
    score = drive(Simulator(FAST), FixedPilot(50, 100), max_frames=2000)
    assert score.frames < 2000 and score.offroad_s > 0.5
    assert score.first_off_cm is not None and not score.full_lap
    assert score.departures == 1


def test_departures_count_each_change_from_road_to_off_road(monkeypatch):
    # A real pilot cannot leave and come back on cue, so we replace Track.on_road with a fixed list of answers.
    # This tests only the counting rule: every change from "on road" to "off road" adds 1.
    sim = Simulator(FAST)
    answers = iter([True, False, False, True, False, True, True, True])  # on, off, off, on, off, on, on, on
    monkeypatch.setattr(sim.track, "on_road", lambda x, y: next(answers))
    score = drive(sim, FixedPilot(50, 0), max_frames=8)
    assert score.frames == 8 and score.departures == 2


def test_on_step_is_called_once_per_frame_and_does_not_change_the_score():
    # The demo recorder hooks in here; the score must be the same with and without it.
    calls = []
    with_hook = drive(Simulator(FAST), FixedPilot(50, 30), max_frames=6, on_step=lambda f, o, s: calls.append(f.index))
    without = drive(Simulator(FAST), FixedPilot(50, 30), max_frames=6)
    assert calls == [0, 1, 2, 3, 4, 5]
    assert with_hook == without


def test_a_run_without_a_lap_reports_no_lap_time():
    # Speed 0: the car never moves, so there is no lap, no lap time and no checkpoint.
    score = drive(Simulator(FAST), FixedPilot(50, 0), max_frames=20)
    assert not score.full_lap and score.lap_time_s is None and score.checkpoints_passed == 0


def test_score_knows_how_many_checkpoints_the_track_has():
    # run.py and bench.py print "passed/total"; the total comes from the track, not a fixed number.
    sim = Simulator(FAST)
    score = drive(sim, FixedPilot(50, 0), max_frames=2)
    assert score.checkpoints_total == len(sim.track.checkpoints)


def test_score_can_be_listed_as_a_plain_dict():
    # The benchmark prints the score as a table row, so it must turn into a dict with these names.
    d = drive(Simulator(FAST), FixedPilot(50, 0), max_frames=5).as_dict()
    assert {"frames", "distance_cm", "time_s", "offroad_s", "first_off_cm", "checkpoints_passed", "full_lap", "departures"} <=set(d)


def test_smoke_the_real_lane_pilot_follows_the_first_straight():
    # Smoke test: the real pilot, the real simulator, 60 frames. Not a full lap, only "does it run and see the line".
    pilot = LanePilot()
    pilot.set_max_speed(15)
    score = drive(Simulator(P), pilot, max_frames=60)
    assert score.frames == 60 and score.distance_cm > 10
    assert score.line_found_frames > 30  # the detector sees the dashed line on the start straight


class Strip:
    """A 40 x 20 cm mat with a straight road from y = 5 to y = 15 cm (only what body_over_cm reads)."""

    p = P
    road = np.zeros((200, 400), np.uint8)
    road[50:150, :] = 1


def test_body_over_is_zero_while_all_four_corners_are_on_the_road():
    assert body_over_cm(Strip(), [(20.0, 10.0, 0.0), (20.0, 10.0, math.pi)]) == [0.0, 0.0]


def test_body_over_is_how_far_the_worst_corner_is_past_the_edge():
    # Heading +x, the sides are at y -+ BODY_HALF_WIDTH_CM. At y = 14.5 the right side is 1 cm over the edge at y = 15.
    over = body_over_cm(Strip(), [(20.0, 16.0 - BODY_HALF_WIDTH_CM, 0.0), (20.0, 4.0 + BODY_HALF_WIDTH_CM, 0.0)])
    assert over == pytest.approx([1.0, 1.0], abs=0.15)


def test_body_over_counts_the_nose_while_the_rear_axle_is_still_on_the_road():
    # Facing the edge: the axle (the point offroad_spans checks) is inside, the front corners are 2 cm past it.
    y = 17.0 - BODY_FRONT_CM
    assert Strip.road[int(y * 10), 200] == 1
    assert body_over_cm(Strip(), [(20.0, y, math.pi / 2)]) == pytest.approx([2.0], abs=0.15)


def test_body_over_counts_a_corner_outside_the_mat():
    # The road runs to the end of the mat (x = 40); a nose past the mat is off the road.
    over = body_over_cm(Strip(), [(41.0 - BODY_FRONT_CM, 10.0, 0.0)])
    assert over == pytest.approx([1.0], abs=0.15)
