"""Chaining the dashes on the floor (cm) instead of in the image (pixels).

Fixtures ``sim_s_corner_*`` are simulator frames (K6 mat, D37) at 424x239 just before the 90-degree
left corner at the top of the middle S: the dashes turn sharply left while another road (seen across
the kerb) runs straight ahead. ``sim_chevrons`` shows the dashed line between grey painted chevrons.
Expected x values come from the true dash positions on the mat projected with the simulator camera,
checked by eye on the images.
"""

from __future__ import annotations

import math

import cv2
import numpy as np
import pytest

from src.pilot.ground import CameraModel
from src.pilot.lane_detector import LaneDetector, LaneDetectorConfig
from tests.pilot.pilot_helpers import load
from tests.pilot.test_lane_detector_real_car import BEFORE_REAL_CAR  # the 2026-12-09 real-car filters, all off

# Image-space chaining as it was before the floor chaining (for the "documents the failure" tests).
IMAGE_CHAINING = LaneDetectorConfig(ground_chaining=False, min_peak_ratio=0.0, score_max_dashes=0, **BEFORE_REAL_CAR)

# (fixture, row, expected x of the middle line at that row)
S_CORNER = [
    ("sim_s_corner_a", 200, 157),  # true dashes at (196, 210) and (111, 188)
    ("sim_s_corner_b", 200, 126),  # true dashes at (211, 230) and (115, 196)
]


@pytest.mark.parametrize(("name", "row", "expected_x"), S_CORNER)
def test_s_corner_follows_the_turning_dashes(name: str, row: int, expected_x: int) -> None:
    est = LaneDetector().detect(load(name))
    assert est.found
    assert est.x_at_row(row) == pytest.approx(expected_x, abs=12)
    assert len(est.dashes) >= 3


@pytest.mark.parametrize(("name", "row", "expected_x"), S_CORNER)
def test_s_corner_image_chaining_takes_the_other_branch(name: str, row: int, expected_x: int) -> None:
    """Documents the failure fixed by the floor chaining (if this starts passing, the fixture is too easy)."""
    est = LaneDetector(IMAGE_CHAINING).detect(load(name))
    assert not est.found or abs(est.x_at_row(row) - expected_x) > 40


def test_chevrons_are_not_chained() -> None:
    est = LaneDetector().detect(load("sim_chevrons"))
    assert est.found
    assert est.x_at_row(200) == pytest.approx(207, abs=12)
    assert all(abs(x - 207) <= 15 for x, _ in est.dashes)  # only the dashes, no chevron piece


def test_chevrons_without_contrast_test_are_chained() -> None:
    """Documents why min_peak_ratio exists: on the floor the chevron pieces are spaced like dashes."""
    est = LaneDetector(LaneDetectorConfig(min_peak_ratio=0.0, **BEFORE_REAL_CAR)).detect(load("sim_chevrons"))
    assert any(abs(x - 207) > 30 for x, _ in est.dashes)


def _floor_corner(side: int, radius: float = 6.0, w: int = 640, h: int = 360) -> np.ndarray:
    """Dark floor with light dashes (2.5 x 0.7 cm, 4.8 cm apart) drawn ON THE FLOOR with the camera model:
    14 cm straight ahead, then a 90-degree turn of ``radius`` cm (side -1 = left, +1 = right)."""
    cam = CameraModel()
    img = np.full((h, w, 3), 45, np.uint8)
    img[: int(0.47 * h)] = (90, 120, 150)
    straight, arc = 14.0, radius * math.pi / 2
    s = 3.0
    for _ in range(9):
        if s <= straight:
            (f, r), head = (s, 0.0), 0.0
        elif s <= straight + arc:
            a = (s - straight) / radius
            (f, r), head = (straight + radius * math.sin(a), side * radius * (1 - math.cos(a))), side * a
        else:
            (f, r), head = (straight + radius, side * (radius + s - straight - arc)), side * math.pi / 2
        c, sn = math.cos(head), math.sin(head)
        corners = [(f + dx * c - dy * sn, r + dx * sn + dy * c) for dx, dy in ((-1.25, -0.35), (1.25, -0.35),
                                                                               (1.25, 0.35), (-1.25, 0.35))]
        px = [cam.to_pixel(a, b, w, h) for a, b in corners]
        cv2.fillPoly(img, [np.array(px, np.int32)], (235, 235, 235))
        s += 4.8
    return img


@pytest.mark.parametrize("side", [-1, 1])
def test_tight_corner_is_chained_on_the_floor(side: int) -> None:
    """A 6 cm radius corner: ~55 degrees per dash on the floor, much more in the image (perspective).

    ``dash_max_aspect`` is relaxed so that the far dashes seen side-on are kept: only the chaining differs.
    """
    img = _floor_corner(side)
    floor = LaneDetector(LaneDetectorConfig(dash_max_aspect=20)).detect(img)
    image = LaneDetector(LaneDetectorConfig(dash_max_aspect=20, ground_chaining=False)).detect(img)
    assert floor.found and len(floor.dashes) >= 7
    assert len(image.dashes) <= 4
    # The chain really turns: its last dash is well to the side of the car.
    cam = CameraModel()
    fwd, right = cam.to_ground(*floor.dashes[-1], img.shape[1], img.shape[0])
    assert side * right > 8


@pytest.mark.parametrize(
    "bad",
    [
        {"ground_min_step_cm": 12.0},  # min step above max step
        {"ground_max_range_cm": 0.0},
        {"min_peak_ratio": 1.0},
        {"score_max_dashes": -1},
    ],
)
def test_ground_config_validation(bad: dict) -> None:
    with pytest.raises(ValueError):
        LaneDetectorConfig(**bad)
