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
    latency_s=0.42,  # total loop delay measured 2026-12-13 (outputs/measure: 0.40-0.45 s before anything moves)
    predict_pose=True,  # aim from where the car will be after latency_s
    left_wide_cm=3.5,  # wide entry before left bends only (controller.py); 3 cm kept IN the bend left the sheet (essai7),
    #                   2 cm before it was not enough (essai8-10: still near the middle at turn-in)
    corner_cut_window_cm=35.0,  # left bends are seen earlier, so the car is on the right side when it turns in
    corner_cut_rate=25.0,  # cm/s: 3.5 cm in ~0.15 s
    lookahead_cm=15.0,  # (default 12) lecturer tracks #1-#3 in the measured simulator: same or better on every track and
    #                     scale, 7/7 clean laps with no wheel on the line where 12 gave 5-6/7 (outputs/pilot_tune/lecturer)
    # Speed % -> cm/s on paper with --throttle-max 0xA0 (2026-12-13 overhead tests: 0x93 16.3, 0x95 21.2, 0x97 25.6,
    # 0x99 29.3, 0x9A 31.3, 0x9B 32.8 cm/s), used for the distance driven during latency_s (was 60 cm/s x %).
    # Below 26 % the byte is 0x91/0x92: the car barely moves (ESTIMATE). Other --throttle-max: recompute the table.
    speed_table_cm_s=((0.0, 0.0), (25.0, 6.0), (26.0, 16.3), (40.0, 21.2), (50.0, 25.6), (60.0, 29.3), (65.0, 31.3),
                      (70.0, 32.8)),
    min_speed=26.0,  # never 0x91/0x92 while following (with --throttle-max 0xA0 26 % = 0x93, the slowest byte that
    #                  really moves the car; 0x92 may stall it). Needs --speed >= 26
    ahead_max_speed=40.0,  # % ; speed cap when a curve is visible ahead...
    turn_ahead_full_deg=45.0,  # ...i.e. some part of the visible path points 45 degrees away from the car
    accel=30.0,  # % per second (was 60: 20 -> 79 % on a 1.3 s straight in run 6)
    accel_turning=20.0,  # % per second while a curve is visible ahead
    # Steering and turns of the real car (2026-12-10 evening, quarter circles at 0x96 filmed from above, about
    # +-25 %; see controller_notes.md "Real steering, 2026-12-10"). The first values (20 / 14 cm) are superseded.
    # Steering measured from above 2026-12-13 (outputs/measure/analysis/results.md 2.2-2.3): curvature linear in wheel %,
    # but the real straight is wheel ~45.5 (trim +4.5) with a 3.7-point dead band around it. Seen from wheel 50: the
    # car needs ~8.2 points before it turns LEFT and turns right at once; full left R 15.6 cm, full right R 12.9 cm.
    # Do NOT pass race.py --dead-zone (it would set both sides to the same value again).
    min_radius_left_cm=15.6,  # full left (0x40), rear axle, 15.2-15.9 measured
    min_radius_right_cm=12.9,  # full right (0xC0), 12.5-13.0 measured
    dead_zone_left=8.2,  # trim 4.5 + dead band 3.7
    dead_zone_right=0.0,  # wheel 50 already turns slightly right (drift R 3-8 m)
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
    # Switch throttle cut (2026-12-14, lab run essai2 on lecturer track #1, real speed measured from an overhead video):
    # the commanded speed was 30 % all race, but the car crawled at full lock (left bends 2+3: 2-4 cm/s, right hairpin
    # 4: 6-11 cm/s) and sped up to 15-20 cm/s while the wheel swung from full right to full left (CSV wheel 99 -> 66 ->
    # 4 at 18.9-19.8 s), so it entered left bend 5 fast, understeered and left the road. No throttle from such a
    # switch request until the wheel is 35 points on the new side (max 1 s), then straight back to the turn floor.
    # OFF since 2026-12-17: in lab run cut1 it fired at the entry of the S (left to right, 1 s stop) and not before left
    # bend 5, because the wheel took longer than switch_cut_recent_s to swing back. Bend 5 was still missed.
    switch_cut=False,
    switch_cut_from=30.0,
    switch_cut_recent_s=0.5,
    switch_cut_to=20.0,
    switch_cut_until=35.0,
    switch_cut_s_max=1.0,
    switch_cut_speed=0.0,
    edge_follow_range_cm=13.0,  # edge follow only along an edge within one road width of the car (was 30): in race 23
    #                             the only edge seen was 20-30 cm away, across the off-road pocket of the S, and following
    #                             it unwound the full-lock search for 0.9 s, straight off the road
)

# Detector values for the REAL car (2026-12-11): find the solid road edges, never chain them as dashes, prefer
# dashes that are not beyond an edge (vision_notes.md "Solid road edges").
# near_dash_range_cm (2026-12-17): the dash right in front of the car is taller than the pixel limit of a dash; measure
# it on the floor instead (vision_notes.md "Near dash").
REAL_CAR_DETECTOR = dict(edge_detection=True, near_dash_range_cm=12.0)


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
