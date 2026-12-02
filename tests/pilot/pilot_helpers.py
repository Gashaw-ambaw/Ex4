"""Shared helpers for the PILOT tests: synthetic track images and frozen real frames."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

FIXTURES = Path(__file__).parent / "fixtures"
W, H = 424, 239


def synthetic_track(dash_x: float, slope: float = 0.0, dark_on_light: bool = True, dashes: bool = True) -> np.ndarray:
    """White track with two black solid borders and a dashed middle line (or the inverse colours).

    The middle line passes through ``dash_x`` at the bottom row and moves ``slope`` px per row upwards.
    """
    track, line = (225, 20) if dark_on_light else (40, 235)
    img = np.full((H, W, 3), track, np.uint8)
    img[: int(0.45 * H)] = 90  # background above the track
    y_top = int(0.5 * H)
    cv2.line(img, (20, H - 1), (150, y_top), (line,) * 3, 6)  # left border
    cv2.line(img, (W - 20, H - 1), (W - 150, y_top), (line,) * 3, 6)  # right border
    if dashes:
        y = H - 10
        size = 14
        while y > y_top + 5:
            x = dash_x + slope * (H - 1 - y)
            cv2.rectangle(img, (int(x - size / 2), int(y - size)), (int(x + size / 2), int(y)), (line,) * 3, -1)
            gap = max(6, int(size * 1.6))
            y -= size + gap
            size = max(3, int(size * 0.75))
    return img


def load(name: str) -> np.ndarray:
    """A frozen 424x239 frame from tests/pilot/fixtures (upper part blacked out, track only)."""
    img = cv2.imread(str(FIXTURES / f"{name}.png"))
    assert img is not None, f"missing fixture {name}"
    return img
