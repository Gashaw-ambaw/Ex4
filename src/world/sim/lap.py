"""Lap counting: pass every checkpoint of the route in order, then come back into the start strip."""

from __future__ import annotations

import math

from .track import Track

CHECKPOINT_RADIUS_CM = 10.0  # the road is wider than this; the route was driven near its middle


class LapTracker:
    """Feed it the car position over time. The short loop back to the start does not count as a lap."""

    def __init__(self, track: Track, radius_cm: float = CHECKPOINT_RADIUS_CM) -> None:
        self.track = track
        self.radius_cm = radius_cm
        self.passed = 0  # how many checkpoints the car has passed so far, in order
        self.done = False  # True after a full lap
        self.lap_time_s: float | None = None

    def update(self, x: float, y: float, t: float) -> None:
        if self.done:
            return
        cps = self.track.checkpoints
        if self.passed < len(cps):
            # Only the next checkpoint counts, so the car cannot skip part of the track.
            if math.dist((x, y), cps[self.passed]) <= self.radius_cm:
                self.passed += 1
        elif self.track.in_start_zone(x, y):  # all checkpoints passed: back at the start = lap done
            self.done = True
            self.lap_time_s = t
