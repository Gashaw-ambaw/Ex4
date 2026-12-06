"""The K6 track: mat image, road mask, start pose and strip, and the checkpoints of one full lap."""

from __future__ import annotations

import csv
from pathlib import Path

import cv2
import numpy as np

from .params import SimParams

ASSETS = Path(__file__).resolve().parent / "assets"
START_STRIP_CM = (52.0, 65.0, 78.0, 96.0)  # x0, x1, y0, y1 of the checkered strip on the mat


class Track:
    """Coordinates are cm on the mat: x to the right, y down (image convention)."""

    start_pose = (57.0, 88.0, 0.0)  # x, y, heading in radians (0 = towards +x); the direction is not confirmed

    def __init__(self, params: SimParams) -> None:
        self.p = params
        self.mat = cv2.imread(str(ASSETS / "mat.jpg"))  # the picture of the mat the camera "sees"
        # Road mask: a black and white image of the mat. White pixel = road, black = off the road.
        self.road = (cv2.imread(str(ASSETS / "road_mask.png"), cv2.IMREAD_GRAYSCALE) > 0).astype(np.uint8)
        # Checkpoints: points along the middle of the road, in the order of one lap.
        with open(ASSETS / "route_checkpoints.csv", newline="") as f:
            self.checkpoints = tuple((float(r["x_cm"]), float(r["y_cm"])) for r in csv.DictReader(f))

    def on_road(self, x_cm: float, y_cm: float) -> bool:
        """True if this point (in cm) is on the road. Outside the mat counts as off the road."""
        px, py = int(x_cm * self.p.px_per_cm), int(y_cm * self.p.px_per_cm)  # cm -> pixel in the mask
        if x_cm < 0 or y_cm < 0 or py >= self.road.shape[0] or px >= self.road.shape[1]:
            return False
        return bool(self.road[py, px])

    def in_start_zone(self, x_cm: float, y_cm: float) -> bool:
        """True if this point is inside the checkered start strip."""
        x0, x1, y0, y1 = START_STRIP_CM
        return x0 <= x_cm <= x1 and y0 <= y_cm <= y1
