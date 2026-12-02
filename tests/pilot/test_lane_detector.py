"""Lane detector tests: synthetic tracks (both polarities) and small frozen frames from the FPV videos.

The frozen frames are 424x239 copies of frames of the lecturer's videos, with the upper part blacked
out (privacy, only the track is kept). Expected positions were measured by hand on a pixel grid.
"""

from __future__ import annotations

import cv2
import numpy as np
import pytest

from src.pilot.lane_detector import LaneDetector, LaneDetectorConfig
from tests.pilot.pilot_helpers import H, W, load, synthetic_track


@pytest.mark.parametrize("dark_on_light", [True, False])
@pytest.mark.parametrize("dash_x", [150, 212, 280])
def test_synthetic_straight_line_found_at_right_place(dark_on_light: bool, dash_x: int) -> None:
    est = LaneDetector().detect(synthetic_track(dash_x, dark_on_light=dark_on_light))
    assert est.found
    assert est.polarity == ("dark_on_light" if dark_on_light else "light_on_dark")
    assert est.x_at_row(H - 20) == pytest.approx(dash_x, abs=6)
    assert est.confidence == pytest.approx(1.0)


def test_synthetic_slanted_line() -> None:
    est = LaneDetector().detect(synthetic_track(180, slope=0.6))
    assert est.found
    y = H - 60
    assert est.x_at_row(y) == pytest.approx(180 + 0.6 * (H - 1 - y), abs=8)


def test_borders_alone_are_not_a_line() -> None:
    est = LaneDetector().detect(synthetic_track(212, dashes=False))
    assert not est.found
    assert est.points == ()
    assert est.confidence == 0.0


def test_blank_and_black_images_are_lost_not_crash() -> None:
    det = LaneDetector()
    assert not det.detect(np.full((H, W, 3), 200, np.uint8)).found
    assert not det.detect(np.zeros((H, W, 3), np.uint8)).found


def test_detect_does_not_modify_image_and_scales_points() -> None:
    small = synthetic_track(212)
    big = cv2.resize(small, (2 * W, 2 * H), interpolation=cv2.INTER_NEAREST)
    copy = big.copy()
    est = LaneDetector().detect(big)
    assert np.array_equal(big, copy)
    assert est.found
    assert est.x_at_row(2 * (H - 20)) == pytest.approx(2 * 212, abs=12)
    assert all(0 <= x < 2 * W and 0 <= y < 2 * H for x, y in est.points)


def test_forced_polarity_and_bad_config() -> None:
    est = LaneDetector(LaneDetectorConfig(polarity="dark_on_light")).detect(synthetic_track(212))
    assert est.found and est.polarity == "dark_on_light"
    with pytest.raises(ValueError):
        LaneDetectorConfig(polarity="blue")
    with pytest.raises(ValueError):
        LaneDetectorConfig(roi_top=0.9, roi_bottom=0.5)


# (fixture, row, hand-measured x of the dashed line at that row) in the 424x239 image
REAL_FRAMES = [
    ("straight_v7_f0", 190, 265),
    ("straight_v7_f0", 226, 258),
    ("curve_left_v8_f270", 190, 250),
    ("curve_left_v8_f270", 226, 292),
    ("curve_left_v4_f204", 190, 224),
    ("curve_right_v5_f1023", 185, 265),
    ("curve_right_v6_f222", 200, 332),
]


@pytest.mark.parametrize(("name", "row", "expected_x"), REAL_FRAMES)
def test_real_frames_line_position(name: str, row: int, expected_x: int) -> None:
    est = LaneDetector().detect(load(name))
    assert est.found
    assert est.x_at_row(row) == pytest.approx(expected_x, abs=12)


def test_real_frame_without_dashes_is_lost() -> None:
    assert not LaneDetector().detect(load("no_line_v5_f1076")).found


def test_inverted_real_frame_light_line_on_dark_track() -> None:
    """Same frame with inverted brightness (dark road, white dashes, like the assignment pictures)."""
    est = LaneDetector().detect(255 - load("straight_v7_f0"))
    assert est.found and est.polarity == "light_on_dark"
    assert est.x_at_row(190) == pytest.approx(265, abs=12)


def test_tracking_keeps_line_over_frames_and_reset_forgets() -> None:
    det = LaneDetector()
    for x in range(200, 240, 4):
        est = det.detect(synthetic_track(x))
        assert est.found and est.x_at_row(H - 20) == pytest.approx(x, abs=8)
    det.reset()
    assert det.detect(synthetic_track(212)).found
