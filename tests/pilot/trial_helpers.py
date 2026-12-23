"""A synthetic floor for the trial pilot tests: dashes and lines placed in cm, drawn through the car camera model."""

from __future__ import annotations

import math

import cv2
import numpy as np

from src.pilot.ground import CameraModel

CAM = CameraModel(pitch_deg=-2.3)  # the car camera (run.py car_pilot)
SIZE = (848, 478)
WHITE, BLACK = (225, 225, 225), (25, 25, 25)
DASH_LEN, DASH_WIDTH, SPACING = 2.0, 0.64, 4.07  # cm, MEASURED on track1 videos (2026-12-23)


def _polygon(img, corners_cm, colour):
    """Fill a floor polygon; the edges are sampled so that the lens distortion bends them like on the car."""
    pts = []
    for (f0, r0), (f1, r1) in zip(corners_cm, corners_cm[1:] + corners_cm[:1]):
        for s in np.linspace(0, 1, 12, endpoint=False):
            p = CAM.to_pixel(f0 + (f1 - f0) * s, r0 + (r1 - r0) * s, *SIZE)
            if p is None:
                return
            pts.append(p)
    cv2.fillPoly(img, [np.round(pts).astype(np.int32)], colour, cv2.LINE_AA)


def _bar(img, f, r, heading_deg, length, width, colour):
    """A rectangle centred at (f, r) cm, its long side along heading (0 = forward, + = to the right)."""
    a = math.radians(heading_deg)
    df, dr = math.cos(a) * length / 2, math.sin(a) * length / 2
    wf, wr = -math.sin(a) * width / 2, math.cos(a) * width / 2
    _polygon(img, [(f + df + wf, r + dr + wr), (f + df - wf, r + dr - wr),
                   (f - df - wf, r - dr - wr), (f - df + wf, r - dr + wr)], colour)


def floor_image(dashes, lines=(), sheet=WHITE, ink=BLACK) -> np.ndarray:
    """`dashes` = [(forward_cm, right_cm, heading_deg)]; `lines` = [[(f, r), ...]] solid lines 0.6 cm wide."""
    w, h = SIZE
    img = np.full((h, w, 3), sheet, np.uint8)
    horizon = int(CAM.to_pixel(500.0, 0.0, w, h)[1])
    img[: horizon + 1] = (110, 110, 110)  # the room above the floor
    for line in lines:
        for (f0, r0), (f1, r1) in zip(line, line[1:]):
            heading = math.degrees(math.atan2(r1 - r0, f1 - f0))
            _bar(img, (f0 + f1) / 2, (r0 + r1) / 2, heading, math.hypot(f1 - f0, r1 - r0) + 0.1, 0.6, ink)
    for f, r, heading in dashes:
        _bar(img, f, r, heading, DASH_LEN, DASH_WIDTH, ink)
    return img


def straight(right: float = 0.0, first: float = 7.0, count: int = 7):
    return [(first + i * SPACING, right, 0.0) for i in range(count)]


def bend(side: int, straight_cm: float = 12.0, radius: float = 12.0, count: int = 8):
    """Dashes on a line that goes straight, then turns 90 degrees (side +1 right, -1 left)."""
    out = []
    for i in range(count):
        d = 7.0 + i * SPACING
        if d <= straight_cm:
            out.append((d, 0.0, 0.0))
            continue
        a = (d - straight_cm) / radius
        if a <= math.pi / 2:
            out.append((straight_cm + radius * math.sin(a), side * radius * (1 - math.cos(a)), side * math.degrees(a)))
        else:
            extra = (a - math.pi / 2) * radius
            out.append((straight_cm + radius, side * (radius + extra), side * 90.0))
    return out
