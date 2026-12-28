"""A track for the simulator: mat image, road mask, start pose and strip, and the checkpoints of one full lap.
K6 is the default. Other tracks live in assets/<name>/ (mat.jpg, road_mask.png, route_checkpoints.csv, track.json)."""

from __future__ import annotations

import copy
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np

from .params import SimParams

ASSETS = Path(__file__).resolve().parent / "assets"  # the K6 files are directly in here
K6_START_STRIP_CM = (52.0, 65.0, 78.0, 96.0)  # x0, x1, y0, y1 of the checkered strip on the K6 mat
K6_START_POSE = (57.0, 88.0, 0.0)  # x, y, heading in radians (0 = towards +x); the direction is not confirmed
FILES = ("mat.jpg", "road_mask.png", "route_checkpoints.csv")


def available_tracks(assets_root: Path = ASSETS) -> list[str]:
    """K6 and every folder in assets_root that has a track.json."""
    return ["k6"] + sorted(d.name for d in assets_root.iterdir() if d.is_dir() and (d / "track.json").exists())


class Track:
    """Coordinates are cm on the mat: x to the right, y down (image convention)."""

    def __init__(self, params: SimParams, name: str = "k6", assets_root: Path = ASSETS) -> None:
        self.p = params
        self.name = name
        folder = assets_root if name == "k6" else assets_root / name
        if not folder.is_dir():
            raise FileNotFoundError(f"no track '{name}' in {assets_root} (available: {', '.join(available_tracks(assets_root))})")
        wanted = FILES if name == "k6" else (*FILES, "track.json")  # K6 keeps its start in the code
        for file in wanted:
            if not (folder / file).exists():
                raise FileNotFoundError(f"track '{name}': missing {folder / file}")
        self.mat = cv2.imread(str(folder / "mat.jpg"))  # the picture of the mat the camera "sees"
        # Road mask: a black and white image of the mat. White pixel = road, black = off the road.
        self.road = (cv2.imread(str(folder / "road_mask.png"), cv2.IMREAD_GRAYSCALE) > 0).astype(np.uint8)
        # Checkpoints: points along the middle of the road, in the order of one lap.
        with open(folder / "route_checkpoints.csv", newline="") as f:
            self.checkpoints = tuple((float(r["x_cm"]), float(r["y_cm"])) for r in csv.DictReader(f))
        if name == "k6":
            self.start_pose, self._start_strip = K6_START_POSE, K6_START_STRIP_CM
        else:
            info = json.loads((folder / "track.json").read_text())
            self.start_pose = tuple(float(v) for v in info["start_pose"])
            self._start_strip = tuple(float(v) for v in info["start_strip_cm"])

    def reversed(self) -> "Track":
        """The same track driven the other way round: the car starts turned by 180 degrees, the checkpoints come in reverse."""
        other = copy.copy(self)  # the picture and the mask are shared, only the direction differs
        x, y, heading = self.start_pose
        other.start_pose = (x, y, heading + math.pi)
        other.checkpoints = self.checkpoints[::-1]
        return other

    @property
    def width_cm(self) -> float:
        return self.mat.shape[1] / self.p.px_per_cm  # the size of the track is the size of its picture

    @property
    def height_cm(self) -> float:
        return self.mat.shape[0] / self.p.px_per_cm

    def on_road(self, x_cm: float, y_cm: float) -> bool:
        """True if this point (in cm) is on the road. Outside the mat counts as off the road."""
        px, py = int(x_cm * self.p.px_per_cm), int(y_cm * self.p.px_per_cm)  # cm -> pixel in the mask
        if x_cm < 0 or y_cm < 0 or py >= self.road.shape[0] or px >= self.road.shape[1]:
            return False
        return bool(self.road[py, px])

    def in_start_zone(self, x_cm: float, y_cm: float) -> bool:
        """True if this point is inside the checkered start strip."""
        x0, x1, y0, y1 = self._start_strip
        return x0 <= x_cm <= x1 and y0 <= y_cm <= y1
