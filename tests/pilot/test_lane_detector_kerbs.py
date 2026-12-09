"""Kerbs and sudden jumps: the detector must not take a red/white kerb for the dashed middle line.

Fixtures ``sim_kerb_bend_*`` are simulator frames (K6 mat, D37) at 424x239 in a left bend, where the
white blocks of the red/white kerb look like dashes. The expected x was measured by hand on the
nearest two dashes of the middle line.
"""

from __future__ import annotations

import cv2
import numpy as np
import pytest

from src.pilot.lane_detector import LaneDetector, LaneDetectorConfig
from tests.pilot.pilot_helpers import H, W, load, synthetic_track
from tests.pilot.test_lane_detector_real_car import BEFORE_REAL_CAR  # the 2026-12-09 real-car filters, all off

# (fixture, row, hand-measured x of the middle line at that row)
SIM_KERB_FRAMES = [
    ("sim_kerb_bend_a", 200, 149),  # dashes at (175, 220) and (125, 182)
    ("sim_kerb_bend_b", 200, 107),  # dashes at (104, 229) and (109, 188)
]


@pytest.mark.parametrize(("name", "row", "expected_x"), SIM_KERB_FRAMES)
def test_sim_bend_follows_dashes_not_kerb(name: str, row: int, expected_x: int) -> None:
    est = LaneDetector().detect(load(name))
    assert est.found
    assert est.x_at_row(row) == pytest.approx(expected_x, abs=12)


@pytest.mark.parametrize(("name", "row", "expected_x"), SIM_KERB_FRAMES)
def test_sim_bend_without_colour_test_takes_the_kerb(name: str, row: int, expected_x: int) -> None:
    """Documents the failure the colour test fixes (if this starts passing, the fixture is too easy).

    Uses the image-space chaining: chaining on the floor (the default since) avoids these kerbs even
    without the colour test (see the next test), so both guards are kept.
    """
    old = LaneDetectorConfig(
        colour_chroma=0, ground_chaining=False, min_peak_ratio=0.0, score_max_dashes=0, **BEFORE_REAL_CAR
    )
    est = LaneDetector(old).detect(load(name))
    assert not est.found or abs(est.x_at_row(row) - expected_x) > 40


@pytest.mark.parametrize(("name", "row", "expected_x"), SIM_KERB_FRAMES)
def test_sim_bend_floor_chaining_alone_avoids_the_kerb(name: str, row: int, expected_x: int) -> None:
    est = LaneDetector(LaneDetectorConfig(colour_chroma=0)).detect(load(name))
    assert est.found and est.x_at_row(row) == pytest.approx(expected_x, abs=12)


def _kerb_track(dashes: bool = True) -> np.ndarray:
    """Dark road, white dashes straight ahead at x=150, a red/white kerb close to the car on the right.

    The white kerb blocks are dash-sized, in a row, like a dashed line.
    """
    img = synthetic_track(150, dark_on_light=False, dashes=dashes)
    y = H - 6
    x = W / 2 + 10
    for i in range(8):
        colour = (40, 40, 220) if i % 2 else (235, 235, 235)  # BGR: red, white
        cv2.rectangle(img, (int(x), int(y - 12)), (int(x + 22), int(y)), colour, -1)
        x += 24
        y -= 9
    return img


def test_synthetic_red_white_kerb_is_not_a_dash() -> None:
    est = LaneDetector().detect(_kerb_track())
    assert est.found
    assert est.x_at_row(H - 20) == pytest.approx(150, abs=10)
    assert all(x < W / 2 for x, _ in est.dashes)  # no kerb block in the chain


def test_kerb_alone_is_lost_not_followed() -> None:
    """Only a kerb in view: say "lost" rather than follow it (without the colour test it is followed)."""
    assert LaneDetector(LaneDetectorConfig(colour_chroma=0)).detect(_kerb_track(dashes=False)).found
    assert not LaneDetector().detect(_kerb_track(dashes=False)).found


def test_grey_frames_are_unchanged_by_colour_test() -> None:
    """Black/white tracks (lecturer's videos) give the same result with and without the colour test."""
    for name in ("straight_v7_f0", "curve_left_v8_f270", "curve_right_v6_f222"):
        a = LaneDetector().detect(load(name))
        b = LaneDetector(LaneDetectorConfig(colour_chroma=0)).detect(load(name))
        assert a.points == b.points


def test_jump_needs_confirmation_when_enabled() -> None:
    det = LaneDetector(LaneDetectorConfig(jump_confirm=2, jump_gate=40))
    for _ in range(3):
        assert det.detect(synthetic_track(150)).found
    first = det.detect(synthetic_track(300))
    assert not first.found  # sudden jump of 150 px: not trusted yet
    second = det.detect(synthetic_track(300))
    assert second.found and second.x_at_row(H - 20) == pytest.approx(300, abs=10)
    # Back to a nearby position: accepted at once.
    assert det.detect(synthetic_track(305)).found


def test_jump_check_off_by_default() -> None:
    det = LaneDetector()
    assert det.detect(synthetic_track(150)).found
    est = det.detect(synthetic_track(300))
    assert est.found and est.x_at_row(H - 20) == pytest.approx(300, abs=10)
