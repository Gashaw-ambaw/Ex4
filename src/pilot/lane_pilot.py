"""The real PILOT driver: dashed-line detector + steering/speed controller (R2, D1, D17).

WORLD imports this class (``from src.pilot.lane_pilot import LanePilot``) and runs it in the loop of
the contract: ``pilot.reset()`` then ``pilot.process(frame)`` for each frame.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from src.common import Frame, Pilot, PilotOutput
from src.pilot.controller import ControllerConfig, LaneController
from src.pilot.lane_detector import LaneDetector, LaneDetectorConfig, LaneEstimate


@dataclass
class LanePilotConfig:
    """All pilot parameters: vision + control (one object to save / tune, D3, D20)."""

    detector: LaneDetectorConfig = field(default_factory=LaneDetectorConfig)
    controller: ControllerConfig = field(default_factory=ControllerConfig)


class LanePilot(Pilot):
    """Find the dashed middle line, then decide wheel % and speed % from it."""

    def __init__(self, config: LanePilotConfig | None = None) -> None:
        self.config = config or LanePilotConfig()
        self.detector = LaneDetector(self.config.detector)
        self.controller = LaneController(self.config.controller)
        self.last_estimate: LaneEstimate | None = None

    def reset(self) -> None:
        """Forget previous frames (call before each run): wheel straight, speed 0, no line history."""
        self.detector.reset()
        self.controller.reset()
        self.last_estimate = None

    def set_max_speed(self, percent: float) -> None:
        """Speed cap in % (the web app may change it, D5)."""
        self.controller.set_max_speed(percent)

    def process(self, frame: Frame) -> PilotOutput:
        h, w = frame.image.shape[:2]
        estimate = self.detector.detect(frame.image)
        self.last_estimate = estimate
        command = self.controller.update(estimate, frame.timestamp, w, h)
        return PilotOutput(command, estimate.points, estimate.found)
