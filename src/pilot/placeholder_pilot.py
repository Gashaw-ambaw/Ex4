"""Temporary pilot for prerequisite (a): lane detector + trivial proportional wheel.

The real controller (PD on a look-ahead point, speed reduced in curves, D17) is a later task.
This one only exists so that the overlay shows plausible wheel/speed values.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from src.common import Command, Frame, Pilot, PilotOutput
from src.pilot.lane_detector import LaneDetector, LaneDetectorConfig, LaneEstimate


@dataclass
class PlaceholderConfig:
    look_ahead_row: float = 0.80  # image row (fraction of height) where the line offset is measured
    camera_center: float = 0.5  # image column (fraction of width) that means "straight ahead"
    gain: float = 1.0  # wheel % per % of half-width offset (1.0: line at the image edge -> 0 or 100)
    speed: int = 40  # constant speed % while the line is seen
    lost_speed: int = 20  # speed % while the line is lost (the last wheel is kept)
    detector: LaneDetectorConfig = field(default_factory=LaneDetectorConfig)


class PlaceholderPilot(Pilot):
    """Detect the dashed line and steer proportionally to its horizontal offset."""

    def __init__(self, config: PlaceholderConfig | None = None) -> None:
        self.config = config or PlaceholderConfig()
        self.detector = LaneDetector(self.config.detector)
        self.last_estimate: LaneEstimate | None = None
        self._last_wheel = 50

    def reset(self) -> None:
        self.detector.reset()
        self.last_estimate = None
        self._last_wheel = 50

    def process(self, frame: Frame) -> PilotOutput:
        cfg = self.config
        h, w = frame.image.shape[:2]
        estimate = self.detector.detect(frame.image)
        self.last_estimate = estimate
        if not estimate.found:
            return PilotOutput(Command(self._last_wheel, cfg.lost_speed), (), False)
        x = estimate.x_at_row(cfg.look_ahead_row * h)
        offset = (x - cfg.camera_center * w) / (w / 2)  # -1 = left edge, +1 = right edge
        wheel = int(round(min(100.0, max(0.0, 50.0 + 50.0 * cfg.gain * offset))))
        self._last_wheel = wheel
        return PilotOutput(Command(wheel, cfg.speed), estimate.points, True)
