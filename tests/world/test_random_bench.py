# Tests for the random-conditions benchmark: the drawn conditions, the old-picture wrapper, and one short run.
import numpy as np

from src.common import Command, Frame, Pilot, PilotOutput
from src.pilot.trial.trial_pilot import TrialEyesPilot, TrialPilot
from src.world.sim import random_bench as rb
from src.world.sim.measured_car import MeasuredParams


class SeenPilot(Pilot):
    """Remembers the picture value and frame index it was given."""

    def __init__(self):
        self.seen, self.resets = [], 0

    def process(self, frame):
        self.seen.append((int(frame.image[0, 0, 0]), frame.index))
        return PilotOutput(Command(50, 0), path=[], line_found=False)

    def reset(self):
        self.resets += 1


def frame(i):
    return Frame(np.full((4, 4, 3), i, np.uint8), i, i / 10)


def test_cases_are_the_same_for_the_same_seed_and_stay_in_their_ranges():
    a, b = rb.draw(20, seed=1), rb.draw(20, seed=1)
    assert a == b and a != rb.draw(20, seed=2)
    for c in a:
        assert rb.CMD_MS[0] <= c.cmd_delay_ms <= rb.CMD_MS[1]
        assert rb.AGE_S[0] <= c.age_s <= rb.AGE_S[1]
        assert rb.CAM_HEIGHT_CM[0] <= c.cam_height_cm <= rb.CAM_HEIGHT_CM[1]
        assert rb.STEER_TRIM[0] <= c.steer_trim <= rb.STEER_TRIM[1]
        assert rb.CAM_PITCH_DEG[0] <= c.cam_pitch_deg <= rb.CAM_PITCH_DEG[1]
        assert rb.LEFT_RADIUS_CM[0] <= c.left_radius_cm <= rb.LEFT_RADIUS_CM[1]
    assert len({c.noise_seed for c in a}) == 20  # every case has its own image noise


def test_the_pilot_gets_the_picture_from_age_seconds_ago_and_the_index_of_now():
    inner = SeenPilot()
    pilot = rb.OldPicturePilot(inner, age_s=0.2, hz=10)  # 2 frames old
    pilot.reset()
    for i in range(4):
        pilot.process(frame(i))
    assert inner.seen == [(0, 0), (0, 1), (0, 2), (1, 3)]  # before there is an old one: the first
    pilot.reset()
    pilot.process(frame(7))
    assert inner.seen[-1] == (7, 7) and inner.resets == 2  # nothing left over from the run before


def test_one_case_gives_a_result_and_leaves_the_default_car_settings_alone():
    before = MeasuredParams()
    case = rb.draw(1, seed=3)[0]
    result = rb.run_case(case, SeenPilot, track_name="track1", max_s=1.0)  # a pilot that never drives
    assert result.first_exit_s is None and result.checkpoints == 0 and not result.full_lap
    assert MeasuredParams() == before


def test_summary_counts_laps_and_the_median_first_exit():
    results = [rb.Result(5.0, 2, False), rb.Result(9.0, 3, False), rb.Result(None, 15, True)]
    line = rb.summary(results)
    assert "laps 1/3" in line and "median first exit 7.0 s" in line and "median checkpoints 3" in line


def test_the_delay_ranges_are_around_the_measured_loop():
    # MEASURED 0.21-0.23 s (loop_lag, 2026-12-25; tool removed, see docs/world/car_day.md): command delay plus picture age must cover it.
    assert rb.CMD_MS[0] / 1000 + rb.AGE_S[0] < 0.21 and rb.CMD_MS[1] / 1000 + rb.AGE_S[1] > 0.23
    assert rb.CMD_MS[1] / 1000 + rb.AGE_S[1] <= 0.35


def test_the_case_sets_up_the_car_as_it_races():
    case = rb.draw(1, seed=5)[0]
    p = rb.car_params(case)
    assert (p.cmd_delay_ms, p.cam_height_cm, p.cam_pitch_deg, p.steer_trim) == (
        case.cmd_delay_ms, case.cam_height_cm, case.cam_pitch_deg, case.steer_trim)
    assert p.left_full_radius_cm == case.left_radius_cm and p.seed == case.noise_seed
    assert p.cam_ahead_cm == 3.5 and p.throttle_max == 0xA0


def test_the_pilot_is_built_as_for_the_car():
    trial = rb.make_pilot("trial", 56)
    assert isinstance(trial, TrialPilot) and trial.max_speed == 56
    assert isinstance(rb.make_pilot("trial-eyes", 30), TrialEyesPilot)


def test_body_numbers_and_laps_are_in_the_summary():
    results = [rb.Result(None, 15, True, 14.0, 0, 0.0, 0.0), rb.Result(None, 15, True, 16.0, 0, 1.2, 0.10),
               rb.Result(5.0, 2, False, None, 1, 3.0, 0.30)]
    line = rb.summary(results)
    assert "laps 2/3" in line and "median lap 15.0 s" in line
    assert "body over the edge in 2/3" in line and "worst 3.0 cm" in line and "median time over 10%" in line


def test_both_directions_give_the_same_results_with_one_worker_and_with_two():
    cases = rb.draw(1, seed=4)
    one = rb.run_cases(cases, "trial", 56, "road1", ["fwd", "rev"], max_s=1.5, workers=1)
    two = rb.run_cases(cases, "trial", 56, "road1", ["fwd", "rev"], max_s=1.5, workers=2)
    assert one == two
    assert [(d, c) for d, c, _ in one] == [("fwd", cases[0]), ("rev", cases[0])]


def test_every_case_has_its_own_speed_and_it_reaches_the_car():
    cases = rb.draw(20, seed=1)
    for c in cases:
        assert rb.SPEED_SCALE[0] <= c.speed_scale <= rb.SPEED_SCALE[1]
        assert rb.car_params(c).speed_scale == c.speed_scale
    assert len({c.speed_scale for c in cases}) > 5


def test_adding_the_speed_left_the_other_values_of_each_seed_as_they_were():
    # So results from before and after can be compared car by car.
    old = [(1, 147, 0.057, 3.6, 1.9, -3.1, 14.4), (2, 190, 0.065, 3.59, 2.1, -3.3, 14.5), (3, 185, 0.061, 3.57, 5.7, -2.8, 14.5)]
    now = [(c.noise_seed, c.cmd_delay_ms, c.age_s, c.cam_height_cm, c.steer_trim, c.cam_pitch_deg, c.left_radius_cm)
           for c in rb.draw(3, seed=1)]
    assert now == old
