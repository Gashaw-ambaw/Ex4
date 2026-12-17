"""Coloured track sheets (pink, blue): the colour of the sheet itself must not count as a kerb colour.

On 2026-12-17 the detector lost the line on the lecturer's pink sheet: every dash has "coloured" neighbours there,
like a block of a red/white kerb. The synthetic sheets below use colours measured on those videos.
"""

from __future__ import annotations

import cv2
import numpy as np
import pytest

from src.pilot.lane_detector import LaneDetector, LaneDetectorConfig
from tests.pilot.pilot_helpers import H, W, synthetic_track

PINK = (130, 98, 185)  # BGR, median of the sheet in front of the car (chroma 87)
BLUE = (200, 150, 110)  # ESTIMATE: no video of a blue track yet
WHITE = (225, 225, 225)
GREY_FLOOR = (93, 97, 98)  # the lab floor next to the pink sheet


def sheet(colour: tuple[int, int, int], dash_x: float = 212, dashes: bool = True) -> np.ndarray:
    """``synthetic_track`` with the white surface painted in ``colour`` (the lines stay black)."""
    img = synthetic_track(dash_x, dashes=dashes)
    img[np.all(img == 225, axis=2)] = colour
    return img


def add_kerb(img: np.ndarray) -> np.ndarray:
    """A yellow/black kerb on the right of the car: its black blocks look like a row of dashes."""
    y, x = H - 6, W / 2 + 10
    for i in range(8):
        colour = (0, 215, 235) if i % 2 else (20, 20, 20)
        cv2.rectangle(img, (int(x), int(y - 12)), (int(x + 22), int(y)), colour, -1)
        x, y = x + 24, y - 9
    return img


@pytest.mark.parametrize("colour", [PINK, BLUE, WHITE])
def test_dashes_found_on_any_sheet_colour(colour: tuple[int, int, int]) -> None:
    est = LaneDetector().detect(sheet(colour, 190))
    assert est.found and len(est.dashes) >= 3
    assert est.x_at_row(H - 20) == pytest.approx(190, abs=8)


def test_without_the_sheet_colour_the_pink_sheet_is_lost() -> None:
    """Documents the failure fixed here."""
    assert not LaneDetector(LaneDetectorConfig(sheet_colour=False)).detect(sheet(PINK)).found


def test_dark_and_light_parts_of_the_pink_sheet() -> None:
    """Shadow (80 %) on the left half, brighter light (x 1.2) on the right half: same hue, still the sheet."""
    img = sheet(PINK, 190).astype(np.float32)
    img[:, : W // 2] *= 0.8
    img[:, W // 2 :] *= 1.2
    est = LaneDetector().detect(np.clip(img, 0, 255).astype(np.uint8))
    assert est.found and est.x_at_row(H - 20) == pytest.approx(190, abs=8)


@pytest.mark.parametrize("colour", [PINK, BLUE, WHITE])
def test_kerb_is_still_rejected_on_any_sheet_colour(colour: tuple[int, int, int]) -> None:
    alone = add_kerb(sheet(colour, dashes=False))
    assert LaneDetector(LaneDetectorConfig(colour_chroma=0)).detect(alone).found  # the kerb does look like dashes
    assert not LaneDetector().detect(alone).found
    est = LaneDetector().detect(add_kerb(sheet(colour, 150)))
    assert est.found and all(x < W / 2 for x, _ in est.dashes)


def half_off(dash_x: float = 60) -> np.ndarray:
    """The car has left the pink sheet: grey floor in front of it, the sheet with its dashes only on the left."""
    img = sheet(PINK, dash_x)
    img[int(0.45 * H) :, 110:] = GREY_FLOOR
    return img


def test_sheet_colour_is_remembered_when_the_car_faces_the_floor() -> None:
    assert not LaneDetector().detect(half_off()).found  # never saw the sheet: the near surface is the grey floor
    det = LaneDetector()
    det.detect(sheet(PINK))
    for _ in range(10):
        est = det.detect(half_off())
        assert est.found and all(x < 110 for x, _ in est.dashes)
    for _ in range(200):  # 200 found frames with the floor in front: the colour around the dashes is still pink
        assert det.detect(half_off()).found


def test_coloured_floor_does_not_become_the_sheet_until_a_long_loss() -> None:
    """White track, then the car faces a brown floor with dark marks: not a track, until sheet_memory_frames."""
    brown = sheet((70, 120, 180))
    det = LaneDetector(LaneDetectorConfig(sheet_memory_frames=5))
    det.detect(sheet(WHITE))
    results = [det.detect(brown).found for _ in range(10)]
    assert results == [False] * 6 + [True] * 4  # then it is learned as the new sheet and stays found


def test_reset_forgets_the_sheet_colour() -> None:
    det = LaneDetector()
    det.detect(sheet(PINK))
    det.reset()
    assert not det.detect(half_off()).found


@pytest.mark.parametrize(
    "kwargs", [dict(sheet_min_chroma=0), dict(sheet_max_gain=0.9), dict(sheet_learn_rate=0), dict(sheet_memory_frames=-1)]
)
def test_sheet_options_are_checked(kwargs: dict) -> None:
    with pytest.raises(ValueError):
        LaneDetectorConfig(**kwargs)
