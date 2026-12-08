"""Tests for the K6 track: mat image, road mask, start pose, start zone and the lap checkpoints."""

import math

import numpy as np

from src.world.sim.params import SimParams
from src.world.sim.track import Track

P = SimParams()


def test_mat_and_mask_match_the_real_mat_size():
    t = Track(P)
    shape = (int(P.track_h_cm * P.px_per_cm), int(P.track_w_cm * P.px_per_cm))
    assert t.mat.shape == (*shape, 3) and t.mat.dtype == np.uint8
    assert t.road.shape == shape and set(np.unique(t.road)) <= {0, 1}


def test_about_half_of_the_mat_is_road():
    assert 0.5 < Track(P).road.mean() < 0.7  # the spike measured 59 %


def test_start_pose_is_on_the_road_and_inside_the_start_zone():
    t = Track(P)
    x, y, th = t.start_pose
    assert t.on_road(x, y) and t.in_start_zone(x, y)
    assert th == 0.0  # facing +x (counter-clockwise lap, not confirmed with the lecturer)


def test_points_outside_the_mat_or_on_the_border_are_off_road():
    t = Track(P)
    for x, y in [(-1.0, 50.0), (50.0, -1.0), (P.track_w_cm, 50.0), (50.0, P.track_h_cm), (200.0, 200.0), (2.0, 2.0)]:
        assert not t.on_road(x, y)


def test_start_zone_is_the_checkered_strip_only():
    t = Track(P)
    assert t.in_start_zone(57.0, 88.0) and not t.in_start_zone(10.0, 10.0) and not t.in_start_zone(100.0, 88.0)


def test_checkpoints_are_ordered_along_the_road():
    t = Track(P)
    cps = t.checkpoints
    assert len(cps) >= 12
    assert all(t.on_road(x, y) for x, y in cps)
    gaps = [math.dist(a, b) for a, b in zip(cps, cps[1:])]
    assert all(10.0 < g < 80.0 for g in gaps)  # no two neighbours on top of each other, no big jumps
    assert math.dist(cps[0], t.start_pose[:2]) > 20.0  # the first checkpoint is not the start itself


def test_no_two_checkpoints_on_top_of_each_other():
    # All pairs, not only neighbours: a route that drives one side twice has two points in the same place.
    cps = Track(P).checkpoints
    pairs = [(i, j) for i in range(len(cps)) for j in range(i + 1, len(cps))]
    assert all(math.dist(cps[i], cps[j]) >= 10.0 for i, j in pairs)


def test_last_checkpoint_is_next_to_the_start():
    # The lap ends in the start strip, so the last checkpoint along the dashed line is just before it.
    t = Track(P)
    assert math.dist(t.checkpoints[-1], t.start_pose[:2]) < 15.0


def test_loading_does_not_depend_on_the_working_directory(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    assert Track(P).road.any()
