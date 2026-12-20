"""Near dash (2026-12-17): the dash just in front of the car is taller / wider than the pixel limits of a dash.

Without it the path is fitted on the further dashes and extended to the bottom of the image in the wrong place, mostly
at bend entries. With ``near_dash_range_cm`` (on in the real-car profile) such a blob is measured on the floor. The
images are drawn ON THE FLOOR with the real car's camera, dash size as measured on the lecturer's pink sheet.
"""

from __future__ import annotations

import dataclasses
import math

import cv2
import numpy as np
import pytest

from src.pilot.ground import CameraModel
from src.pilot.lane_detector import LaneDetector, LaneDetectorConfig
from src.pilot.lane_pilot import LanePilotConfig, real_car_config

W, H = 1280, 720
CAM = dataclasses.replace(CameraModel(), pitch_deg=-2.3)
NEW = real_car_config(CAM).detector
OLD = dataclasses.replace(NEW, near_dash_range_cm=0.0)
SHEET, BLACK = (130, 98, 185), (25, 25, 25)  # pink sheet

Floor = tuple[float, float]  # (cm ahead of the camera, cm to the right)


def sheet() -> np.ndarray:
    img = np.full((H, W, 3), SHEET, np.uint8)
    img[: int(CAM.to_pixel(120.0, 0.0, W, H)[1])] = (95, 97, 98)  # the room beyond the sheet
    return img


def stroke(img: np.ndarray, points: list[Floor], width: float = 0.6) -> None:
    """A painted line on the floor through ``points``, ``width`` cm wide."""
    for (f0, r0), (f1, r1) in zip(points, points[1:]):
        n = math.hypot(f1 - f0, r1 - r0)
        df, dr = -(r1 - r0) / n * width / 2, (f1 - f0) / n * width / 2
        corners = [(f0 + df, r0 + dr), (f1 + df, r1 + dr), (f1 - df, r1 - dr), (f0 - df, r0 - dr)]
        cv2.fillPoly(img, [np.array([CAM.to_pixel(f, r, W, H) for f, r in corners], np.int32)], BLACK)


def bend_point(s: float, straight: float, radius: float, side: int) -> Floor:
    """Point at ``s`` cm along a line: straight ahead up to ``straight`` cm, then a bend to one side (+1 = right)."""
    if s <= straight:
        return s, 0.0
    a = min((s - straight) / radius, math.pi / 2)
    rest = max(0.0, s - straight - radius * math.pi / 2)
    return straight + radius * math.sin(a), side * (radius * (1 - math.cos(a)) + rest)


def bend_entry(side: int, skip_first: bool = False, straight: float = 10.5, start: float = 5.0) -> np.ndarray:
    """Dashes 5 cm long every 6.5 cm; the first one straight ahead of the car, 5 to 10 cm away, then the bend."""
    img = sheet()
    for k in range(int(skip_first), 6):
        s0 = start + 6.5 * k
        stroke(img, [bend_point(s, straight, 9.0, side) for s in np.linspace(s0, s0 + 5.0, 9)])
    return img


NEAR_U, NEAR_V = CAM.to_pixel(7.0, 0.0, W, H)  # the middle of the near dash in the image


@pytest.mark.parametrize("side", [-1, 1])
def test_near_dash_at_a_bend_entry_is_used(side: int) -> None:
    old, new = (LaneDetector(c).detect(bend_entry(side)) for c in (OLD, NEW))
    assert old.found and new.found
    assert max(y for _, y in old.dashes) < NEAR_V - 60  # documents the failure: the near dash is left out...
    assert abs(old.x_at_row(NEAR_V) - NEAR_U) > 60  # ...and the path passes far beside it
    assert max(y for _, y in new.dashes) > NEAR_V - 60
    assert new.x_at_row(NEAR_V) == pytest.approx(NEAR_U, abs=35)


def test_near_dash_is_added_to_a_line_tracked_from_the_next_dash() -> None:
    """The line was tracked from the second dash on, too far from the near dash to start there: the same line plus the
    near dash is preferred (lect3_ref3 at 6.0 s). The three changed settings make the case easy to draw."""
    det = LaneDetector(dataclasses.replace(NEW, extend_to_bottom=False, seed_max_distance=25, switch_margin=5.0))
    for _ in range(3):
        before = det.detect(bend_entry(1, skip_first=True, straight=12.0, start=6.0))
    assert len(before.dashes) >= NEW.keep_tracked_chain
    after = det.detect(bend_entry(1, straight=12.0, start=6.0))
    assert after.dashes[1:] == before.dashes and after.dashes[0][1] > before.dashes[0][1] + 60


def accepted(points: list[Floor], width: float = 0.6, config: LaneDetectorConfig = NEW) -> bool:
    """True if a single mark on the sheet counts as a dash."""
    img = sheet()
    stroke(img, points, width)
    det = LaneDetector(config)
    found = []
    original = det._chain
    det._chain = lambda blobs, bottom: (found.extend(blobs), original(blobs, bottom))[1]
    det.detect(img)
    return bool(found)


def test_only_marks_of_the_size_of_a_dash_are_accepted() -> None:
    assert accepted([(5.2, 0.0), (10.2, 0.0)])  # dash straight ahead (tall in the image)
    assert not accepted([(5.2, 0.0), (10.2, 0.0)], config=OLD)
    assert accepted([(7.0, -2.2), (7.6, 2.0)])  # dash across the image (wide)
    assert not accepted([(5.2, 0.0), (14.0, 0.5)])  # a long piece of a solid line
    assert not accepted([(7.5, -2.2), (7.5, 2.2)], width=1.8)  # a thick blob (shoe, shadow)


@pytest.mark.parametrize("side", [-1, 1])
def test_road_edge_cut_by_the_side_of_the_image_is_not_a_dash(side: int) -> None:
    """Only ~6.5 cm of the edge is still in view: the size of a dash, but it goes on outside the image."""
    edge = [(7.0, side * 6.0), (7.0, side * 14.0)]
    img = sheet()
    stroke(img, edge)
    assert (img[:, 0 if side < 0 else -1] == BLACK).all(axis=1).any()  # it does reach the side
    assert not accepted(edge)


def test_off_by_default_on_in_the_real_car_profile() -> None:
    assert LanePilotConfig().detector.near_dash_range_cm == 0.0
    assert NEW.near_dash_range_cm > 0


@pytest.mark.parametrize("kwargs", [dict(near_dash_range_cm=-1), dict(near_dash_max_length_cm=0),
                                    dict(near_dash_max_width_cm=0.2), dict(near_dash_min_width_cm=-0.1)])
def test_near_dash_options_are_checked(kwargs: dict) -> None:
    with pytest.raises(ValueError):
        LaneDetectorConfig(**kwargs)
