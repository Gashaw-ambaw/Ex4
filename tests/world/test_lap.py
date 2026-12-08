"""Tests for lap counting: all checkpoints in order, then back into the start strip (the short loop does not count)."""

import numpy as np

from src.world.sim.lap import LapTracker
from src.world.sim.params import SimParams
from src.world.sim.track import Track

TRACK = Track(SimParams())
START = TRACK.start_pose[:2]


def densify(points, step=2.0):
    out = []
    for a, b in zip(points, points[1:]):
        n = max(1, int(np.hypot(b[0] - a[0], b[1] - a[1]) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return out + [points[-1]]


def feed(points):
    lap = LapTracker(TRACK)
    for i, (x, y) in enumerate(points):
        lap.update(x, y, t=i * 0.05)
    return lap


def test_full_route_then_start_strip_is_a_lap():
    lap = feed(densify([START, *TRACK.checkpoints, START]))
    assert lap.done and lap.passed == len(TRACK.checkpoints)
    assert lap.lap_time_s is not None and lap.lap_time_s > 0


def test_short_loop_back_to_the_start_is_not_a_lap():
    short = [START, *TRACK.checkpoints[:6], START]  # comes back to the strip after six checkpoints
    lap = feed(densify(short))
    # Six checkpoints passed, then back in the start strip: not a lap (the middle S and the left side are missing).
    assert not lap.done and lap.passed == 6 < len(TRACK.checkpoints)


def test_skipping_a_checkpoint_blocks_the_lap():
    cps = list(TRACK.checkpoints)
    del cps[5]
    lap = feed(densify([START, *cps, START]))
    assert not lap.done and lap.passed == 5


def test_standing_in_the_start_strip_at_the_start_is_not_a_lap():
    lap = feed([START] * 50)
    assert not lap.done and lap.passed == 0


def test_far_from_the_route_nothing_is_counted():
    lap = feed([(5.0, 5.0)] * 20)
    assert lap.passed == 0 and not lap.done
