"""Tests for the track builder (src/world/sim/tools/build_track.py): a photo of a drawn track -> the files Track loads."""

import math

import cv2
import numpy as np
import pytest

from src.world.sim.params import SimParams
from src.world.sim.tools.build_track import build_track, draw_debug, find_road
from src.world.sim.track import Track

P = SimParams()
W, H = 400, 300  # the synthetic photo, in pixels


def synthetic_photo():
    """White sheet, a rectangular ring road: outer line, inner line (not closed at one corner, like a hand drawing),
    and a dashed middle line. The road is 80 px wide; the long straights (top and bottom) are 260 px, the sides 160 px."""
    im = np.full((H, W, 3), 255, np.uint8)
    cv2.rectangle(im, (30, 30), (370, 270), (0, 0, 0), 3)  # outer line
    inner = np.array([[110, 110], [290, 110], [290, 190], [110, 190]], np.int32)
    cv2.polylines(im, [inner], True, (0, 0, 0), 3)
    cv2.line(im, (110, 140), (110, 146), (255, 255, 255), 3)  # a 6 px gap in the inner line, sealed by the builder
    # dashes: 14 px long every 28 px along the middle rectangle (70, 70)-(330, 230)
    mid = [(70, 70), (330, 70), (330, 230), (70, 230)]
    for a, b in zip(mid, mid[1:] + mid[:1]):
        length = math.dist(a, b)
        for s in np.arange(0, length - 14, 28):
            p = np.array(a) + (np.array(b) - np.array(a)) * s / length
            q = np.array(a) + (np.array(b) - np.array(a)) * (s + 14) / length
            cv2.line(im, tuple(int(v) for v in p), tuple(int(v) for v in q), (0, 0, 0), 3)
    return im


@pytest.fixture
def built(tmp_path):
    photo = tmp_path / "synthetic.png"
    cv2.imwrite(str(photo), synthetic_photo())
    build_track(photo, "synth", assets_root=tmp_path)
    return Track(P, "synth", assets_root=tmp_path)


def test_the_road_is_the_band_between_the_two_lines():
    road, dashes = find_road(synthetic_photo())
    assert road.shape == (H, W)
    assert road[150, 70] and road[70, 200] and road[230, 330]  # left, top and right of the band, on the dashed line
    assert not road[150, 200]  # the inner hole
    assert not road[10, 10]  # outside the outer line
    assert len(dashes) >= 20  # the dashes are found (they show where the road is)


def test_the_size_in_cm_comes_from_the_road_width(built):
    # The road is about 77 px wide between the lines; it is set to 17 cm (K6, MEASURED), so 1 px is about 0.22 cm.
    expected_w = W * 17.0 / 77
    assert built.width_cm == pytest.approx(expected_w, rel=0.1)
    assert built.height_cm == pytest.approx(H * 17.0 / 77, rel=0.1)


def test_checkpoints_are_on_the_road_and_go_once_around_the_loop(built):
    cps = built.checkpoints
    assert len(cps) >= 12 and all(built.on_road(x, y) for x, y in cps)
    centre = (built.width_cm / 2, built.height_cm / 2)
    angles = np.unwrap([math.atan2(y - centre[1], x - centre[0]) for x, y in cps])
    assert abs(angles[-1] - angles[0]) > 1.5 * math.pi  # nearly all the way round
    assert np.all(np.diff(angles) < 0)  # one direction only: counter-clockwise on the picture (y is down)
    assert all(5 < math.dist(a, b) < 60 for a, b in zip(cps, cps[1:]))


def test_the_start_is_in_the_middle_of_a_long_straight_and_faces_counter_clockwise(built):
    x, y, heading = built.start_pose
    s = 17.0 / 77  # cm per px
    assert built.on_road(x, y) and built.in_start_zone(x, y)
    centre_x = W * s / 2
    assert abs(x - centre_x) < 0.15 * 260 * s  # middle of the straight (top or bottom)
    bottom = abs(y - 230 * s) < 3 and heading == pytest.approx(0.0, abs=0.2)  # moving right along the bottom
    top = abs(y - 70 * s) < 3 and abs(abs(heading) - math.pi) < 0.2  # moving left along the top
    assert bottom or top


def test_the_start_strip_crosses_the_whole_road_but_is_short_along_it(built):
    x, y, heading = built.start_pose
    s = 17.0 / 77  # cm per px
    along = (1.0, 0.0) if abs(math.cos(heading)) > 0.7 else (0.0, 1.0)  # the straights of this photo are horizontal
    across = (along[1], along[0])
    road_half = 38 * s  # half the road width
    assert built.in_start_zone(x + across[0] * 0.8 * road_half, y + across[1] * 0.8 * road_half)
    assert built.in_start_zone(x - across[0] * 0.8 * road_half, y - across[1] * 0.8 * road_half)
    assert not built.in_start_zone(x + along[0] * 30, y + along[1] * 30)  # 30 cm further along the road: outside


def test_a_photo_without_dashes_gives_a_clear_error(tmp_path):
    photo = tmp_path / "blank.png"
    cv2.imwrite(str(photo), np.full((H, W, 3), 255, np.uint8))
    with pytest.raises(ValueError, match="dash"):
        build_track(photo, "blank", assets_root=tmp_path)


def test_the_debug_picture_has_the_size_of_the_photo_and_marks_the_road(tmp_path):
    photo = synthetic_photo()
    path = tmp_path / "p.png"
    cv2.imwrite(str(path), photo)
    found = build_track(path, "dbg", assets_root=tmp_path)
    img = draw_debug(photo, found)
    assert img.shape == photo.shape and img.dtype == np.uint8
    assert not np.array_equal(img, photo)  # something was drawn
    assert np.array_equal(photo, synthetic_photo())  # the photo itself is not changed


def test_a_known_sheet_width_sets_the_scale(tmp_path):
    # The sheet is measured 40 cm wide: the road (77 px) is then 40 * 77 / 400 = 7.7 cm wide, not 17 cm.
    photo = tmp_path / "p.png"
    cv2.imwrite(str(photo), synthetic_photo())
    build_track(photo, "narrow", assets_root=tmp_path, sheet_width_cm=40.0)
    t = Track(P, "narrow", assets_root=tmp_path)
    assert t.width_cm == pytest.approx(40.0, abs=0.2) and t.height_cm == pytest.approx(30.0, abs=0.2)
    x, y, heading = t.start_pose
    # the start strip follows the real road width: it covers the road (+-3.85 cm) and not much more
    along_cross = (0.0, 1.0) if abs(math.cos(heading)) > 0.7 else (1.0, 0.0)
    assert t.in_start_zone(x + along_cross[0] * 3.0, y + along_cross[1] * 3.0)
    assert not t.in_start_zone(x + along_cross[0] * 6.0, y + along_cross[1] * 6.0)


def test_a_pen_line_across_the_road_does_not_cut_it():
    # A hand-drawn line across the road (like the blue start line of road1) is ink, but it is not a road edge.
    # Before the fix it cut a slit in the road, and a car that starts on it counted as off the road.
    photo = synthetic_photo()
    cv2.line(photo, (200, 35), (200, 105), (255, 0, 0), 5)  # blue pen across the top straight, from edge to edge
    road, _ = find_road(photo)
    assert road[70, 200] and road[40, 200] and road[100, 200]  # the whole line is road again
    assert not road[150, 200]  # the hole inside the loop is still not road
    assert not road[10, 10]  # and outside the outer line is still not road


def test_a_big_gap_in_the_outer_line_does_not_let_the_road_leak_to_the_edge_of_the_photo():
    # Track1 of the partner: the outer line was not closed, so the white margin of the sheet became "road".
    photo = synthetic_photo()
    cv2.line(photo, (30, 100), (30, 130), (255, 255, 255), 5)  # a 30 px hole in the left side of the outer line
    road, _ = find_road(photo)
    assert not road[0, :].any() and not road[-1, :].any() and not road[:, 0].any() and not road[:, -1].any()
    assert not road[10, 10]  # outside the outer line
    assert road[150, 70]  # the road itself is still found


def test_a_thin_margin_at_the_photo_edge_does_not_leak_into_the_road():
    # Track1 again: the outer line is only about 10 px from the edge of the photo and a start line crosses the margin.
    photo = np.ascontiguousarray(synthetic_photo()[:, 20:380])  # the sides of the outer line (x=30, x=370) are now 10 px from the edge
    cv2.line(photo, (10, 100), (10, 130), (255, 255, 255), 5)  # a 30 px gap in the left side of the outer line
    road, _ = find_road(photo)
    assert not road[0, :].any() and not road[-1, :].any() and not road[:, 0].any() and not road[:, -1].any()
    assert road[130, 50]  # the road itself is still found


def test_a_faint_part_of_a_line_still_counts_as_a_line():
    # Track1: in one corner the pen was running dry, so the outer line there is light grey (gray 150), not black.
    photo = synthetic_photo()
    cv2.line(photo, (200, 30), (370, 30), (255, 255, 255), 7)  # erase the top outer line from x=200 to the corner ...
    cv2.line(photo, (200, 30), (370, 30), (150, 150, 150), 3)  # ... and draw it again, but faint
    road, _ = find_road(photo)
    assert not road[0, :].any() and not road[:, -1].any()  # nothing leaks to the edge of the photo
    assert not road[15, 300]  # above the faint line is outside, not road
    assert road[70, 300]  # the road below the faint line is still found


def test_the_faint_ink_rule_is_used_only_when_the_road_leaks(monkeypatch):
    # Road2 broke when the faint-ink rule was always on (more ink pieces, the dash order failed). It is a fallback only.
    import src.world.sim.tools.build_track as bt
    calls = []
    real = bt.make_ink
    monkeypatch.setattr(bt, "make_ink", lambda photo, faint_diff: calls.append(faint_diff) or real(photo, faint_diff))
    find_road(synthetic_photo())  # a closed outline: no leak
    assert calls == [None]
    calls.clear()
    leaking = synthetic_photo()
    cv2.line(leaking, (200, 30), (370, 30), (255, 255, 255), 7)
    cv2.line(leaking, (200, 30), (370, 30), (150, 150, 150), 3)  # a faint part of the outer line: the strict ink misses it
    find_road(leaking)
    assert calls == [None, bt.FAINT_INK_DIFF]  # strict first, then the faint rule
