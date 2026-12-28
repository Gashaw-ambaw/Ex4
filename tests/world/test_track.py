"""Tests for the K6 track: mat image, road mask, start pose, start zone and the lap checkpoints."""

import json
import math

import cv2
import numpy as np
import pytest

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


def make_tiny_track(root, name="tiny"):
    """A 40 x 30 cm track in its own folder: a road band across the middle, 2 checkpoints, a start strip."""
    folder = root / name
    folder.mkdir()
    px = P.px_per_cm
    mat = np.full((30 * px, 40 * px, 3), 200, np.uint8)
    road = np.zeros((30 * px, 40 * px), np.uint8)
    road[10 * px:20 * px, 5 * px:35 * px] = 1  # road: x 5..35 cm, y 10..20 cm
    cv2.imwrite(str(folder / "mat.jpg"), mat)
    cv2.imwrite(str(folder / "road_mask.png"), road)
    (folder / "route_checkpoints.csv").write_text("x_cm,y_cm\n20.0,15.0\n30.0,15.0\n")
    (folder / "track.json").write_text(json.dumps({"start_pose": [10.0, 15.0, 0.0], "start_strip_cm": [8.0, 12.0, 11.0, 19.0]}))
    return folder


def test_a_track_loads_from_its_own_folder(tmp_path):
    make_tiny_track(tmp_path)
    t = Track(P, "tiny", assets_root=tmp_path)
    assert t.mat.shape == (300, 400, 3) and t.road.shape == (300, 400)
    assert (t.width_cm, t.height_cm) == (40.0, 30.0)  # the size comes from the picture, not from SimParams
    assert t.start_pose == (10.0, 15.0, 0.0)
    assert t.checkpoints == ((20.0, 15.0), (30.0, 15.0))
    assert t.on_road(20.0, 15.0) and not t.on_road(20.0, 5.0) and not t.on_road(39.0, 29.0)
    assert t.in_start_zone(10.0, 15.0) and not t.in_start_zone(57.0, 88.0)  # the strip of this track, not the K6 strip


def test_the_default_track_is_k6_and_does_not_change():
    default, named = Track(P), Track(P, "k6")
    assert default.start_pose == named.start_pose == (57.0, 88.0, 0.0)
    assert (default.width_cm, default.height_cm) == (P.track_w_cm, P.track_h_cm)
    assert default.checkpoints == named.checkpoints and len(default.checkpoints) == 15


def test_an_unknown_track_name_gives_a_clear_error(tmp_path):
    make_tiny_track(tmp_path)
    with pytest.raises(FileNotFoundError) as err:
        Track(P, "nosuch", assets_root=tmp_path)
    assert "nosuch" in str(err.value) and "tiny" in str(err.value)  # says what was asked and what exists


def test_a_track_folder_without_track_json_gives_a_clear_error(tmp_path):
    (make_tiny_track(tmp_path) / "track.json").unlink()
    with pytest.raises(FileNotFoundError, match="track.json"):
        Track(P, "tiny", assets_root=tmp_path)


def test_pinktrack2_is_built_and_is_a_closed_lap():
    # The pink sheet, 100 x 70 cm (A), road 12 cm between the solid lines (hand measured): built from its photo by build_track.
    t = Track(P, "pinktrack2")
    assert 95 < t.width_cm < 105 and 65 < t.height_cm < 75
    assert t.on_road(*t.start_pose[:2]) and t.in_start_zone(*t.start_pose[:2])
    assert len(t.checkpoints) == 12 and all(t.on_road(x, y) for x, y in t.checkpoints)
    first, last = t.checkpoints[0], t.checkpoints[-1]
    assert math.dist(first, last) < 40  # the last point is next to the first: the loop is closed
    assert 0.3 < float(t.road.mean()) < 0.7  # the road is about half of the sheet (MEASURED 0.54): the margin and the islands are off road


def test_pinktrack2_bw_is_the_black_and_white_photo_of_the_same_track():
    # Same track as pinktrack2, from the photo on white paper (sheet 70 x 100 cm, upright): the road is found without cleaning the photo.
    t = Track(P, "pinktrack2_bw")
    assert 65 < t.width_cm < 75 and 95 < t.height_cm < 105
    assert t.on_road(*t.start_pose[:2]) and t.in_start_zone(*t.start_pose[:2])
    assert len(t.checkpoints) == 12 and all(t.on_road(x, y) for x, y in t.checkpoints)
    assert math.dist(t.checkpoints[0], t.checkpoints[-1]) < 40


def test_reversed_is_the_same_track_driven_the_other_way():
    track = Track(P, name="road1")
    start, checkpoints = track.start_pose, track.checkpoints
    other = track.reversed()
    assert other.start_pose == (start[0], start[1], start[2] + math.pi)
    assert other.checkpoints == checkpoints[::-1]
    assert other.mat is track.mat and other.on_road(*start[:2])
    assert (track.start_pose, track.checkpoints) == (start, checkpoints)  # the original is not changed
