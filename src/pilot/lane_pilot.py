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
    # Steering and turns of the real car (2026-12-10 evening, quarter circles at 0x96 filmed from above, about
    # +-25 %; see controller_notes.md "Real steering, 2026-12-10"). The first values (20 / 14 cm) are superseded.
    min_radius_left_cm=12.0,  # full left (0x40): 10-13 cm measured
    min_radius_right_cm=12.0,  # full right (0xC0): 12-15 cm measured; 12 on both sides
    dead_zone_left=10.0,  # 25 % (0x60) turns only on a ~55 cm radius: about 10 wheel points do nothing
    dead_zone_right=10.0,  # not measured on the right: same value assumed
    turn_min_speed=50.0,  # % at full lock = 0x97 with --throttle-max 0xA0 (0x92 with 0x96): even at 0x96 the car
    #                       crawls (~3 cm/s) at full lock. Never above the speed cap (set_max_speed / --speed)
    search_min_speed=50.0,  # line lost: search at the turn floor (0x97 with 0xA0), not 20 % (the car did not move
    #                         at full lock in race 11). Corner turn-in (corner_turn_in_cm) is NOT used: worse in the
    #                         simulator (controller_notes.md "Races 10-11")
    racing_shift=0.0,  # racing line OFF: no gain in the simulator (controller_notes.md); 0.5 = the value to try on the car
    road_width_cm=13.0,  # our tight track: road 12.5-16 cm (K6: 17 cm); only used by the racing line
    # Road edges (2026-12-11, races 10-17; controller_notes.md "Road edges"): needs REAL_CAR_DETECTOR below.
    edge_margin_cm=4.0,  # the dashes are ~6-8 cm from each edge on our track: closer than 4 cm = gentle nudge away
    edge_push_max=12.0,  # wheel points at most (Ron: gentle and bounded, the dashes stay the main target)
    edge_push_rate=40.0,  # wheel points per second
    edge_follow_offset_cm=6.5,  # line lost, edge seen: follow half the road width (13 cm) from it
    # Turn throttle boost (2026-12-11, controller_notes.md "Turn throttle boost"): more throttle ONLY near full lock
    # (the car turns tighter), above the --speed cap. OFF here: set per race with race.py --turn-gas (60 / 65 %).
    turn_boost_speed=None,
    turn_boost_from=35.0,  # |wheel - 50| where the boost ramp starts...
    turn_boost_full=45.0,  # ...and where it is full
    # S bends (2026-12-11, races 15/17/19/21b; controller_notes.md "S-bend failures"): a single frame accepted after a
    # jump hold flipped the search side in race 17 (searched right, the line had gone left). Neutral in the simulator.
    side_after_jump=True,
    # s_anticipation / s_no_boost stay OFF: tried for the S bends, slightly worse in the simulator (same notes).
    # Race 23 (2026-12-12, controller_notes.md "essai23 analysis"): left the road at the start of the S.
    search_boost=True,  # line lost at full lock: same turn throttle as when following (only with --turn-gas). At the
    #                     search throttle (0x93) the car scrubbed on a ~17 cm circle and could not turn back to the line
    edge_follow_range_cm=13.0,  # edge follow only along an edge within one road width of the car (was 30): in race 23
    #                             the only edge seen was 20-30 cm away, across the off-road pocket of the S, and following
    #                             it unwound the full-lock search for 0.9 s, straight off the road
)

# Detector values for the REAL car (2026-12-11): find the solid road edges, never chain them as dashes, prefer
# dashes that are not beyond an edge (vision_notes.md "Solid road edges").
REAL_CAR_DETECTOR = dict(edge_detection=True)


def real_car_config(camera: CameraModel) -> LanePilotConfig:
    """LanePilotConfig for the real car: its camera (detector + controller) and REAL_CAR_CONTROL."""
    return LanePilotConfig(
        detector=LaneDetectorConfig(camera=camera, **REAL_CAR_DETECTOR),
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
        if self.config.detector.edge_detection:
            return PilotOutputWithEdges(command, estimate.points, estimate.found, estimate.edges)
        return PilotOutput(command, estimate.points, estimate.found)


@dataclass(frozen=True)
class PilotOutputWithEdges(PilotOutput):
    """A PilotOutput (contract unchanged) that also carries the solid road edges, drawn in red by the overlay."""

    edges: tuple[tuple[tuple[int, int], ...], ...] = ()  # polylines in the image
