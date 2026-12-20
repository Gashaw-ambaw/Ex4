# Tests for the random-conditions benchmark: the drawn conditions, the old-picture wrapper, and one short run.
import numpy as np

from src.common import Command, Frame, Pilot, PilotOutput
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
