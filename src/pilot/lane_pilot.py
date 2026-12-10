"""The real PILOT driver: dashed-line detector + steering/speed controller (R2, D1).

WORLD imports this class (``from src.pilot.lane_pilot import LanePilot``) and runs it in the loop of
the contract: ``pilot.reset()`` then ``pilot.process(frame)`` for each frame.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from src.common import Frame, Pilot, PilotOutput
from src.pilot.controller import ControllerConfig, LaneController
from src.pilot.ground import CameraModel
from src.pilot.lane_detector import LaneDetector, LaneDetectorConfig, LaneEstimate


@dataclass
class LanePilotConfig:
    """All pilot parameters: vision + control (one object to save / tune, D3)."""

    detector: LaneDetectorConfig = field(default_factory=LaneDetectorConfig)
    controller: ControllerConfig = field(default_factory=ControllerConfig)


# Controller values for the REAL car (2026-12-10, see docs/pilot/controller_notes.md "Faster real car"):
# no brake (it coasts), ~0.25 s from image to effect, the line seen only ~25-35 cm ahead. In curves the
# speed is brought down to <= 40 % of the throttle range before the curve; speeding up is gentler. The
# simulator keeps the defaults (its car brakes at once and lags 0.1 s): there these values cost lap time.
REAL_CAR_CONTROL = dict(
    latency_s=0.25,  # measured on the 2026-12-09 races (command -> camera turning), 0.2-0.3 s
    predict_pose=True,  # aim from where the car will be after latency_s
    ahead_max_speed=40.0,  # % ; speed cap when a curve is visible ahead...
    turn_ahead_full_deg=45.0,  # ...i.e. some part of the visible path points 45 degrees away from the car
    accel=30.0,  # % per second (was 60: 20 -> 79 % on a 1.3 s straight in run 6)
    accel_turning=20.0,  # % per second while a curve is visible ahead
    # Steering and turns of the real car (2026-12-10, filmed from above, about +-30 %; see controller_notes.md
    # "Real steering, 2026-12-10"):
    min_radius_left_cm=20.0,  # full left (0x40): tightest circle about 20 cm radius
    min_radius_right_cm=14.0,  # full right (0xC0): about 14 cm (the car turns better to the right)
    dead_zone_left=10.0,  # 25 % (0x60) turns only on a ~55 cm radius: about 10 wheel points do nothing
    dead_zone_right=10.0,  # not measured on the right: same value assumed
    turn_min_speed=26.0,  # % at full lock = 0x93 with --throttle-max 0xA0 (0x90 with 0x96): below, the turning car crawls
    racing_shift=0.0,  # racing line OFF: no gain in the simulator (controller_notes.md); 0.5 = the value to try on the car
    road_width_cm=13.0,  # our tight track: road 12.5-16 cm (K6: 17 cm); only used by the racing line
)


def real_car_config(camera: CameraModel) -> LanePilotConfig:
    """LanePilotConfig for the real car: its camera (detector + controller) and REAL_CAR_CONTROL."""
    return LanePilotConfig(
        detector=LaneDetectorConfig(camera=camera),
        controller=ControllerConfig(camera=camera, **REAL_CAR_CONTROL),
    )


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
