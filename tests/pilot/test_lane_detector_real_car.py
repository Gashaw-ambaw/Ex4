"""The detector on frames of OUR car (Telecar FPV 6401, 1280x720 camera ~3 cm above the floor) on the
hand-drawn white sheet track (2026-12-09 runs).

Fixtures ``real_*.jpg`` are 640x360 copies of the camera frames; the upper half (room, people) is blacked
out. The expected dash centres were picked by hand on the images (one point per visible middle dash,
nearest first). The ``*_no_dashes_*`` fixtures are the same frames with the middle dashes painted over
(OpenCV inpainting), so only the borders, the rug, the glare and the room are left: the detector must say
"lost" there.

Hard parts covered: a lamp and a window reflected on the glossy sheet (glare), a grey rug and a black mat
next to the sheet, the solid black border close to the car, the dashes seen at an angle after the car left
the line.
"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
import pytest

from src.pilot.lane_detector import LaneDetector, LaneDetectorConfig

FIXTURES = Path(__file__).parent / "fixtures"
TOLERANCE = 20  # px at 640x360 (a dash is ~10-25 px wide and up to ~40 px long there)

# fixture -> hand-picked centres of the middle dashes (x, y) at 640x360, nearest first
DASHES = {
    "real_lamp_glare_e3_f1000": [(364, 345), (302, 306), (237, 270), (194, 254), (161, 245), (139, 231)],
    "real_window_glare_e4_f1110": [(206, 338), (195, 293), (172, 252), (173, 227)],
    "real_border_near_e4_f1250": [(50, 357), (62, 283), (64, 264), (98, 238)],
    "real_oblique_e4_f1420": [(168, 315), (244, 284), (346, 255), (386, 230)],
    "real_rug_e1_f56": [(300, 346), (288, 284), (295, 256), (288, 235), (278, 228), (262, 222)],
    "real_normal_e2_f60": [(302, 350), (287, 310), (271, 274), (262, 248), (252, 236), (234, 228)],
}
NO_DASHES = ["real_rug_no_dashes_e1_f56", "real_border_no_dashes_e4_f1420", "real_glare_no_dashes_e3_f1000"]

# The filters added for the real car switched off (to show what they fix).
BEFORE_REAL_CAR = dict(
    ratio_polarity=False, min_dark_ratio=0.0, track_brightness=0.0, max_core_brightness=0.0,
    dash_max_length_cm=0.0, dash_max_width_cm=0.0, ground_max_start_cm=0.0, max_gap_darkness=0.0,
    ground_step_ratio=0.0,
)


def load_real(name: str) -> np.ndarray:
    img = cv2.imread(str(FIXTURES / f"{name}.jpg"))
    assert img is not None, f"missing fixture {name}"
    return img


def distance_to_line(point: tuple[int, int], line: list[tuple[int, int]]) -> float:
    """Distance (px) from a point to the polyline through the hand-picked dashes."""
    p = np.array(point, float)
    best = np.inf
    for a, b in zip(line, line[1:]):
        a, b = np.array(a, float), np.array(b, float)
        t = np.clip(np.dot(p - a, b - a) / max(1e-9, np.dot(b - a, b - a)), 0.0, 1.0)
        best = min(best, float(np.linalg.norm(p - (a + t * (b - a)))))
    return best


def beyond_far_end(point: tuple[int, int], line: list[tuple[int, int]]) -> bool:
    """True if the point lies further along the line than the farthest hand-picked dash (not judged)."""
    a, b = np.array(line[-2], float), np.array(line[-1], float)
    return float(np.dot(np.array(point, float) - b, b - a)) > 0


def on_the_dashes(est, line: list[tuple[int, int]]) -> bool:
    """All chained dashes up to the farthest hand-picked one lie on the hand-picked line."""
    near = [d for d in est.dashes if not beyond_far_end(d, line)]
    return len(near) >= 2 and all(distance_to_line(d, line) <= TOLERANCE for d in near)


@pytest.mark.parametrize("name", sorted(DASHES))
def test_real_frame_follows_the_middle_dashes(name: str) -> None:
    est = LaneDetector().detect(load_real(name))
    assert est.found
    assert est.polarity == "dark_on_light"
    assert on_the_dashes(est, DASHES[name]), f"chained {est.dashes}"
    # the yellow path at the second dash row goes through the dashes
    x, y = DASHES[name][1]
    assert est.x_at_row(y) == pytest.approx(x, abs=TOLERANCE)


@pytest.mark.parametrize("name", NO_DASHES)
def test_real_frame_without_dashes_is_lost(name: str) -> None:
    """Borders, rug, mat, glare and the room are not taken as the middle line."""
    assert not LaneDetector().detect(load_real(name)).found


@pytest.mark.parametrize("name", ["real_lamp_glare_e3_f1000", "real_window_glare_e4_f1110"])
def test_glare_does_not_flip_the_polarity(name: str) -> None:
    """Documents the main failure of the 2026-12-09 runs: with the old vote (two Otsu classes) a glare spot
    on the glossy sheet made the white sheet look like a dark road with light lines."""
    img = load_real(name)
    assert LaneDetector().detect(img).polarity == "dark_on_light"
    assert LaneDetector(LaneDetectorConfig(ratio_polarity=False)).detect(img).polarity == "light_on_dark"


def test_without_the_real_car_filters_the_rug_frame_gives_a_wrong_line() -> None:
    """Documents the failure fixed here: the old detector chained the rug / mat edge or a strip of sheet
    between two glare streaks."""
    est = LaneDetector(LaneDetectorConfig(**BEFORE_REAL_CAR)).detect(load_real("real_rug_e1_f56"))
    assert not est.found or not on_the_dashes(est, DASHES["real_rug_e1_f56"])


def test_without_the_real_car_filters_a_frame_without_dashes_still_gives_a_line() -> None:
    found = [
        LaneDetector(LaneDetectorConfig(**BEFORE_REAL_CAR)).detect(load_real(name)).found for name in NO_DASHES
    ]
    assert any(found)


def glare_sheet(with_dashes: bool) -> np.ndarray:
    """White sheet (150) with two glare streaks (255) 18 px apart; the strip of sheet between them is
    "darker than its surroundings" for the black-hat. Optionally black dashes (30) on the left."""
    img = np.full((360, 640, 3), 150, np.uint8)
    img[:170] = 60  # room
    cv2.rectangle(img, (380, 290), (400, 335), (255, 255, 255), -1)
    cv2.rectangle(img, (418, 290), (438, 335), (255, 255, 255), -1)
    if with_dashes:
        for y in (330, 285, 250, 225):
            cv2.rectangle(img, (240, y - 12), (252, y + 12), (30, 30, 30), -1)
    return img


def test_pale_strip_between_glare_streaks_is_not_a_dash() -> None:
    """The strip between two reflections is in the line mask (darker than the glare next to it) but it is
    as light as the track: it is dropped as "pale" and the dashes are found."""
    det = LaneDetector()
    det.debug = []  # collect (x, y, reason) for every blob
    est = det.detect(glare_sheet(with_dashes=True))
    assert est.found and all(abs(x - 246) <= 10 for x, _ in est.dashes)
    assert any(reason == "pale" for x, _, reason in det.debug if abs(x * 640 / 424 - 409) < 15)
    det = LaneDetector(LaneDetectorConfig(max_core_brightness=0.0))  # without the test the strip is a candidate
    det.debug = []
    det.detect(glare_sheet(with_dashes=True))
    assert any(reason[0].isdigit() for x, _, reason in det.debug if abs(x * 640 / 424 - 409) < 15)


def test_tracking_through_the_real_frames_stays_on_the_dashes() -> None:
    """Same detector over consecutive (different) frames: the history must not drag the line onto a border."""
    det = LaneDetector()
    for name in ["real_normal_e2_f60", "real_lamp_glare_e3_f1000", "real_oblique_e4_f1420"]:
        est = det.detect(load_real(name))
        assert est.found and on_the_dashes(est, DASHES[name]), name


@pytest.mark.parametrize(
    "kwargs",
    [dict(min_dark_ratio=1.0), dict(track_brightness=-0.1), dict(dash_max_length_cm=-1.0), dict(max_gap_darkness=1.5)],
)
def test_real_car_options_are_checked(kwargs: dict) -> None:
    with pytest.raises(ValueError):
        LaneDetectorConfig(**kwargs)
