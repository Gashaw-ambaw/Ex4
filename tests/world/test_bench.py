"""Tests for the benchmark helper: run the fixed seeds, rank the runs, print one row of the Results table."""

import numpy as np

from src.common import Command, Frame, Pilot, PilotOutput
from src.world.sim.bench import SEEDS, results_row, run_seeds, summarize
from src.world.sim.loop import RunScore
from src.world.sim.params import SimParams

FAST = SimParams(supersample=1)  # coarser rendering: these tests only compare images with each other


class RecordingPilot(Pilot):
    """Stands still and remembers the first image it sees (to check that each seed gives its own noise)."""

    def __init__(self, seen):
        self.seen = seen

    def process(self, frame: Frame) -> PilotOutput:
        if not self.seen:
            self.seen.append(frame.image.copy())
        return PilotOutput(Command(50, 0))

    def reset(self) -> None:
        pass


def clean(**changes):
    """A run that counts as a clean lap, with some fields changed."""
    base = dict(frames=800, full_lap=True, lap_time_s=40.0, departures=0, offroad_s=0.0, checkpoints_passed=16)
    return RunScore(**{**base, **changes})


def test_the_fixed_seeds_are_1_to_5():
    assert SEEDS == (1, 2, 3, 4, 5)


def test_a_clean_lap_needs_a_full_lap_no_departures_and_under_60_seconds():
    runs = [
        clean(),
        clean(lap_time_s=60.0),  # not under 60 s
        clean(departures=1),  # left the road once
        clean(full_lap=False, lap_time_s=None),  # never finished
        clean(lap_time_s=59.9),
    ]
    assert summarize(runs)["clean_laps"] == 2


def test_summary_uses_the_median_of_each_ranking_number():
    runs = [
        clean(departures=d, offroad_s=o, checkpoints_passed=c)
        for d, o, c in [(0, 0.0, 16), (3, 1.0, 5), (1, 0.5, 8), (9, 2.0, 2), (2, 0.25, 10)]
    ]
    s = summarize(runs)
    assert (s["departures"], s["offroad_s"], s["checkpoints"]) == (2, 0.5, 8)


def test_summary_reports_how_many_runs_and_the_share_of_frames_with_the_line():
    runs = [clean(frames=100, line_found_frames=50), clean(frames=100, line_found_frames=100)]
    s = summarize(runs)
    assert s["runs"] == 2 and s["line_found"] == 0.75


def test_results_row_has_the_six_columns_of_the_results_table():
    runs = [clean(), clean(departures=1), clean()]
    row = results_row("speed 15%", summarize(runs))
    cells = [c.strip() for c in row.strip("|").split("|")]
    assert len(cells) == 6
    assert cells[0] == "speed 15%" and cells[1] == "2 / 3" and cells[5] == "-"  # real videos: not measured here


def test_run_seeds_gives_one_score_per_seed_and_each_seed_has_its_own_noise():
    seen = {}

    def make_pilot():
        seen[len(seen)] = []
        return RecordingPilot(seen[len(seen) - 1])

    scores = run_seeds(make_pilot, seeds=(1, 2), params=FAST, max_frames=3)
    assert len(scores) == 2 and all(s.frames == 3 for s in scores)
    first_images = [seen[0][0], seen[1][0]]
    assert not np.array_equal(first_images[0], first_images[1])  # different seed, different noise


def test_the_same_seed_gives_the_same_run():
    a = run_seeds(lambda: RecordingPilot([]), seeds=(3,), params=FAST, max_frames=5)[0]
    b = run_seeds(lambda: RecordingPilot([]), seeds=(3,), params=FAST, max_frames=5)[0]
    assert a == b
