"""Detect the dashed middle line of the track in one FPV image (D1, D2).

Classical OpenCV, no machine learning (KISS):

1. Downscale the frame to ``work_width`` pixels (speed, D8) and keep the lower band only
   (region of interest): the upper part shows the room, people and furniture.
2. Morphological black-hat (dark lines on a light track) or top-hat (light lines on a dark
   track) with a kernel wider than a line: this keeps thin lines and small dashes and removes
   large dark/bright areas such as the floor next to the track (contrast not colour).
3. Connected components: dashes are small compact blobs; the solid borders are long, thin
   components and are rejected by size. A dash lies on plain track: blobs that are coloured or
   have coloured neighbours (red/white or yellow kerbs in bends) are rejected too. "Coloured"
   means strongly coloured AND not the colour of the sheet itself (pink or blue sheet).
4. Chain the dashes: start from the dash nearest to the previous line (or to the car on the
   first frame) and repeatedly jump to the next dash ahead, with limited turning. The distances
   and angles are measured ON THE FLOOR (cm, camera model of ``ground.py``), where the dashes are
   evenly spaced and a 90-degree corner is a 90-degree corner, not in the distorted image.
5. Fit a smooth curve through the chained dashes (quadratic in arc length, so it works for
   steep and for almost horizontal curves), extend it to the bottom of the image, smooth it
   over time.

All tunable numbers live in :class:`LaneDetectorConfig` with documented defaults, so a new
track can be handled by changing the configuration, not the code (R6, D3).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from src.pilot.ground import CameraModel

Point = tuple[int, int]


@dataclass
class LaneDetectorConfig:
    """Tunable parameters. Pixel sizes are expressed at the working resolution (``work_width``)."""

    # --- image preparation ---
    work_width: int = 424  # frames are downscaled to this width before processing (848 -> 424 = half)
    roi_top: float = 0.45  # region of interest starts at this fraction of the image height
    roi_bottom: float = 1.0  # ...and ends here (lower it if the car's bonnet is visible)

    # --- line extraction ---
    polarity: str = "auto"  # "auto" | "dark_on_light" (white track, black lines) | "light_on_dark"
    auto_band: float = 0.4  # auto: the lowest part of the ROI (this fraction) is mostly track surface
    ratio_polarity: bool = True  # auto: vote with brightness ratios (see _polarity_vote) instead of Otsu classes,
    #                               which split a glossy white sheet with a glare spot the wrong way
    polarity_min_factor: float = 2.4  # ratio_polarity: no vote unless the darkest or the lightest 1 % differs from
    #                                   the median by at least this factor (glare alone: <= 2.2 on our sheet)
    auto_switch_frames: int = 15  # auto: frames in a row voting for the other polarity before switching
    line_kernel: int = 25  # black-hat / top-hat kernel side (px); must be wider than the widest dash
    min_contrast: int = 25  # minimum black-hat response (0-255) to count as a line pixel
    track_brightness: float = 0.6  # with min_dark_ratio: "track" around a dash = not a line pixel and a local
    #                                background at least this fraction of the track brightness (see track_percentile)
    track_percentile: float = 75.0  # track brightness = this percentile of the local background in the region
    #                                 (saturated glare left out): the light part of the image is the track
    min_dark_ratio: float = 0.35  # > 0: a line pixel must also be this much darker than its surroundings, as a
    #                              fraction of the local background brightness (black-hat / closing). Relative, so a
    #                              glare spot or a shadow does not change it. 0 = old global Otsu threshold.

    # --- dash selection ---
    dash_min_area: int = 5  # px; smaller blobs are noise
    dash_max_area: int = 1500  # px; larger blobs are borders, shadows or objects
    dash_max_width: int = 80  # px; bounding-box limits: the solid borders are much longer
    dash_max_height: int = 45  # px
    dash_max_aspect: float = 8.0  # long/short side of the box; thin slivers are pieces of a border
    # Close to the car a dash is bigger than the pixel limits above (tall straight ahead, wide and thin across the image
    # in a bend). Such a blob is still a dash if it measures like one ON THE FLOOR. OFF by default (0); on in the
    # real-car profile (lane_pilot.py), vision_notes.md "Near dash".
    near_dash_range_cm: float = 0.0  # > 0: applies to blobs whose nearest point is at most this far from the camera
    near_dash_max_length_cm: float = 7.0  # the painted dashes are 2.5-5 cm long, up to 6 cm measured with blur
    near_dash_max_width_cm: float = 1.2  # 0.5-0.8 cm wide, ~1.0 cm when the dash itself is curved
    near_dash_min_width_cm: float = 0.3  # less = a sliver: the last rows of a dash leaving the image, a floor joint
    near_dash_min_ring: float = 0.9  # fraction of the ring around it that must be track (min_track_ring for the others):
    #                                  sheet on all sides; at the sheet border one side is the floor
    track_margin: int = 4  # px; ring around a dash that must be "track" (light for dark lines)
    min_track_ring: float = 0.6  # fraction of that ring that must be track (rejects clutter off the track)
    colour_chroma: int = 60  # a pixel is "coloured" if max(B,G,R) - min(B,G,R) >= this (0 = colour test off).
    #                          The track and its dashes are grey/white/black (chroma < ~30 on the real videos);
    #                          kerbs are strongly coloured (red part of a red/white kerb: chroma > 100).
    sheet_colour: bool = True  # a pixel with the colour of the track sheet itself (pink or blue sheet) is not "coloured".
    #                            The sheet colour is measured in every frame, see _sheet_colours. False = a pink sheet
    #                            (chroma 70-90) is one big kerb and every dash on it is rejected (2026-12-17 lab runs)
    sheet_min_chroma: float = 25.0  # a sheet with less colour than this is plain grey/white: nothing to allow for
    sheet_max_gain: float = 1.5  # sheet-coloured = any shade from grey up to this x the sheet colour (shadow, glare, blur)
    sheet_learn_rate: float = 0.1  # the remembered sheet colour moves this much per frame, only when the line is found
    sheet_memory_frames: int = 90  # line lost for at most this many frames (~3 s): trust the remembered sheet colour
    #                                only, so a brown floor does not become "the sheet" when the car has left it
    colour_margin: int = 6  # px; ring around a blob used for the colour test (wider than track_margin: the red
    #                         blocks of a kerb sit at the ends of the white blocks, often at the box corners)
    max_colour_ring: float = 0.05  # a blob whose box + ring is more than this fraction coloured is a kerb block
    #                                (white block of a red/white kerb, yellow block), not a dash. Dashes measure
    #                                0.00 on the real videos and in the simulator; kerb blocks 0.04-0.4.
    dash_max_length_cm: float = 10.0  # > 0: a blob longer than this ON THE FLOOR (camera model) is not a dash
    #                                  (pieces of a solid border, shadows). 0 = off
    dash_max_width_cm: float = 3.0  # > 0: a blob wider than this on the floor is not a dash (a strip of sheet
    #                                 between two glare streaks, a shoe, a rug). 0 = off
    max_core_brightness: float = 0.8  # with track_brightness: the darkest pixel of a dash must be darker than this
    #                                   fraction of the typical track brightness (0 = off)
    min_peak_ratio: float = 0.4  # a blob's strongest black-hat / top-hat value must be at least this fraction of
    #                              the strongest blob of the frame (0 = off). Relative, so it follows the lighting.
    #                              Dashes are painted with full contrast; faint grey marks (painted chevrons:
    #                              ~0.35 of a nearby dash in the simulator) and far blurry specks are dropped.

    # --- chaining the dashes ---
    seed_max_distance: int = 70  # px; first dash must be this close to the previous line (if any)
    fresh_seeds: int = 4  # also try this many seeds near the bottom centre; keep the longest chain
    keep_tracked_chain: int = 3  # a chain started near the previous line is kept if it has this many dashes
    switch_margin: float = 2.0  # ...unless a fresh chain scores this much better (see far_penalty)
    far_penalty: float = 8.0  # chain score = dashes - far_penalty * (gap between chain and car / ROI height):
    #                           the line near the car matters, not another piece of track further away
    score_max_dashes: int = 4  # dashes counted in the score at most (0 = no cap). With a cap, a long chain far
    #                            away (another road seen across a kerb) no longer outweighs a short one at the car
    max_step: int = 95  # px; maximum distance between two consecutive dashes
    max_step_growth: float = 1.6  # a gap may be at most this times the previous gap (perspective: far
    #                               dashes are closer together, so long jumps far away are wrong)
    min_step_limit: int = 20  # px; ...but a gap of this size is always allowed
    max_turn_deg: float = 50.0  # maximum change of direction between two consecutive jumps
    first_turn_deg: float = 80.0  # allowed angle from "straight up" for the first jump (no history)
    # Chaining on the floor (default): the steps and turns above are measured in the IMAGE, where perspective
    # squeezes a 90-degree corner into a much sharper bend and makes far junk look close. With ground_chaining
    # each dash centre is first projected onto the floor (camera model of D37, ground.py) and the next-dash
    # rules below use cm and real angles; dashes are evenly spaced there (4.8 cm on the K6 mat, ~3.6 cm on the
    # lecturer's videos), whatever their distance to the car. The seed choice and the chain score stay in pixels.
    ground_chaining: bool = True
    camera: CameraModel = field(default_factory=CameraModel)  # height, pitch, field of view, lens (D37)
    ground_max_range_cm: float = 80.0  # dashes further than this (or above the horizon) are ignored: a few
    #                                    pixels there cover many cm, and far blobs are mostly junk (signs, kerbs)
    ground_max_step_cm: float = 11.0  # max floor distance between two chained dashes (one dash may be missed)
    ground_max_start_cm: float = 25.0  # > 0: a chain whose nearest dash is further than this from the camera is
    #                                   rejected (far pieces of borders, objects beyond the sheet). 0 = off
    ground_min_step_cm: float = 2.5  # blobs closer than this to the current dash are skipped: real dashes are
    #                                  never that close (4.8 cm apart on the K6 mat), but the pieces of painted
    #                                  arrows / chevrons are (1-3 cm) and would otherwise make a long fake chain
    ground_step_per_cm: float = 0.1  # ...plus this much per cm of distance from the car (the floor model is
    #                                  less exact far away: a 0.5-degree pitch error stretches 40 cm by ~10 %)
    ground_max_turn_deg: float = 60.0  # max change of direction between two consecutive steps on the floor
    #                                    (the 90-degree corners of the K6 mat turn up to ~58 degrees per dash)
    ground_step_ratio: float = 2.5  # a chain's first or last step longer than this times its typical (median)
    #                                 step is cut off: dashes are evenly spaced, one missing dash doubles a step.
    #                                 0 = off
    ground_first_turn_deg: float = 85.0  # allowed angle from "straight ahead" for the first step (no history)
    max_gap_darkness: float = 0.2  # > 0: two blobs are not chained if every point of the gap between them is at
    #                                least this dark (fraction of the background): pieces of one broken solid line
    # Solid edge lines (2026-12-11, real races 10-17: far, thin edge lines broke into dash-sized pieces that were
    # chained, and the car followed the road edge). OFF by default; on in the real-car profile (lane_pilot.py).
    # A second, looser line mask (same black-hat) joins the pieces of a solid line; a component of it longer than
    # edge_min_length_cm on the floor, lying on the track and really dark, is a SOLID line (road edge), never a dash.
    edge_detection: bool = False  # find the solid lines; they are returned in LaneEstimate.edges / edges_ground
    edge_min_contrast: int = 12  # looser line mask: black-hat response above this (0-255)...
    edge_dark_ratio: float = 0.15  # ...and at least this fraction of the local background (strict mask: 0.35)
    edge_min_area: int = 40  # px (working resolution); smaller components of the loose mask are not measured
    edge_min_length_cm: float = 15.0  # floor length (main direction) above which a component is a solid line. The
    #                                  dashes are <= 10 cm with gaps of white sheet; near the car the camera sees
    #                                  only ~20-25 cm of a solid edge, so not much more
    edge_max_core: float = 0.6  # the darkest 20 % of a solid line's pixels are darker than this x track brightness
    #                             (painted black line; far thin lines are blurred, so not the median)
    edge_pixel_background: float = 0.7  # loose-mask pixels need a local background (closing) of at least this x
    #                                     track brightness: on the sheet (also in its shaded part), so a far edge line
    #                                     does not merge with the room beyond the sheet
    edge_min_background: float = 0.8  # the median local background of a solid line is at least this x track
    #                                   brightness: it lies ON the sheet (room, wooden floor, sheet border: darker)
    edge_min_ring: float = 0.9  # and at least this fraction of a 3 px ring around it is light track (both sides of
    #                             a painted line are sheet; at the sheet border one side is the floor)
    edge_reject_dashes: bool = True  # (with edge_detection) a blob lying on a solid line is not a dash
    edge_cross_penalty: float = 4.0  # (with edge_detection) chain score penalty when the straight line from the car
    #                                  to the chain's nearest dash crosses a solid line: the dashes of another
    #                                  part of the track, beyond the road edge. A penalty, not a ban: a car that is
    #                                  already outside the road still sees the dashes across the edge
    edge_points: int = 24  # at most this many points per edge polyline (drawing, controller)
    min_dashes: int = 2  # fewer chained dashes than this -> line not found
    full_confidence_dashes: int = 4  # this many chained dashes (or more) -> confidence 1.0

    # --- output path ---
    path_points: int = 20  # number of points of the yellow path
    extend_to_bottom: bool = True  # extend the path straight down to the bottom of the image
    smoothing: float = 0.5  # weight of the new path vs. the previous one (1.0 = no smoothing)
    smoothing_gate: int = 40  # px; if the path jumps more than this (mean), do not blend
    memory_frames: int = 8  # how many lost frames the previous line is still used as a hint
    jump_gate: int = 40  # px; a new path further than this from the line of the previous frame (see
    #                      _distance) is a "jump": the chain moved to another feature (kerb, other piece of track)
    jump_confirm: int = 1  # a jump is trusted only when seen this many frames in a row; before that the frame
    #                        reports "line lost" instead of following a possibly wrong line. 1 = check OFF
    #                        (default): on the lecturer's videos 2 costs 2-6 % of found frames, in the simulator
    #                        it only lowers the wrong-line frames from 1.1 % to 0.7 % (vision_notes.md).

    def __post_init__(self) -> None:
        if self.polarity not in ("auto", "dark_on_light", "light_on_dark"):
            raise ValueError(f"polarity must be auto, dark_on_light or light_on_dark, got {self.polarity!r}")
        if not 0.0 <= self.roi_top < self.roi_bottom <= 1.0:
            raise ValueError("need 0 <= roi_top < roi_bottom <= 1")
        if self.work_width < 64 or self.line_kernel < 3:
            raise ValueError("work_width must be >= 64 and line_kernel >= 3")
        if not 0 <= self.ground_min_step_cm < self.ground_max_step_cm or self.ground_max_range_cm <= 0:
            raise ValueError("need 0 <= ground_min_step_cm < ground_max_step_cm and ground_max_range_cm > 0")
        if not 0.0 <= self.min_peak_ratio < 1.0 or self.score_max_dashes < 0:
            raise ValueError("need 0 <= min_peak_ratio < 1 and score_max_dashes >= 0")
        if not (0.0 <= self.min_dark_ratio < 1.0 and 0.0 <= self.track_brightness <= 1.0
                and 0.0 <= self.max_core_brightness <= 1.0 and 0.0 <= self.max_gap_darkness <= 1.0):
            raise ValueError("need 0 <= min_dark_ratio < 1 and track_brightness, max_core_brightness, "
                             "max_gap_darkness in [0, 1]")
        if min(self.dash_max_length_cm, self.dash_max_width_cm, self.ground_max_start_cm) < 0:
            raise ValueError("dash_max_length_cm, dash_max_width_cm and ground_max_start_cm must be >= 0")
        if self.near_dash_range_cm < 0 or self.near_dash_max_length_cm <= 0 or not (
                0 <= self.near_dash_min_width_cm < self.near_dash_max_width_cm) or not 0 <= self.near_dash_min_ring <= 1:
            raise ValueError("need near_dash_range_cm >= 0, near_dash_max_length_cm > 0, near_dash_min_ring in [0, 1] "
                             "and 0 <= near_dash_min_width_cm < near_dash_max_width_cm")
        if self.sheet_min_chroma <= 0 or self.sheet_max_gain < 1 or not 0 < self.sheet_learn_rate <= 1 or (
                self.sheet_memory_frames < 0):
            raise ValueError("need sheet_min_chroma > 0, sheet_max_gain >= 1, 0 < sheet_learn_rate <= 1 "
                             "and sheet_memory_frames >= 0")
        if self.edge_detection and (self.min_dark_ratio <= 0 or not 0 < self.edge_dark_ratio < 1
                                    or self.edge_min_length_cm <= 0 or not 0 < self.edge_max_core <= 1
                                    or not 0 <= self.edge_min_background <= 2 or not 0 <= self.edge_pixel_background <= 2 or not 0 <= self.edge_min_ring <= 1
                                    or self.edge_cross_penalty < 0 or self.edge_points < 2):
            raise ValueError("edge_detection needs min_dark_ratio > 0, 0 < edge_dark_ratio < 1, edge_min_length_cm > 0, "
                             "0 < edge_max_core <= 1, edge_cross_penalty >= 0 and edge_points >= 2")


@dataclass(frozen=True)
class LaneEstimate:
    """Result of the detection for one frame (coordinates in the ORIGINAL image)."""

    found: bool
    points: tuple[Point, ...] = ()  # yellow path, from the bottom of the image forward; empty if lost
    confidence: float = 0.0  # 0.0 (lost) .. 1.0 (several dashes chained)
    dashes: tuple[Point, ...] = ()  # centres of the chained dashes (debug / tests)
    polarity: str = ""  # polarity actually used for this frame
    # Solid lines (road edges), only with LaneDetectorConfig.edge_detection; also filled when the line is lost.
    edges: tuple[tuple[Point, ...], ...] = ()  # polylines in the original image, nearest end first (drawing)
    edges_ground: tuple[tuple[tuple[float, float], ...], ...] = ()  # same polylines on the floor: (forward_cm,
    #                                                                 right_cm) from the camera (controller)

    def x_at_row(self, y: float) -> float | None:
        """Horizontal position of the path at image row ``y`` (nearest end if the path does not cross it)."""
        if not self.points:
            return None
        pts = self.points
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            if min(y0, y1) <= y <= max(y0, y1) and y0 != y1:
                return x0 + (x1 - x0) * (y - y0) / (y1 - y0)
        nearest = min(pts, key=lambda p: abs(p[1] - y))
        return float(nearest[0])


@dataclass
class _Blob:
    x: float  # centre in the working image (px)
    y: float
    peak: float = 0.0  # strongest line response inside the blob (contrast)
    gx: float = 0.0  # same point on the floor (cm ahead of the camera, cm to the right); used by ground chaining
    gy: float = 0.0
    width_cm: float = 0.0  # size across its main direction on the floor (0 = not measured)


def _to_ground_many(cam: CameraModel, u: np.ndarray, v: np.ndarray, width: int, height: int) -> np.ndarray | None:
    """Same as ``CameraModel.to_ground`` for many pixels at once; None if any pixel sees no floor."""
    fx = (width / 2.0) / math.tan(math.radians(cam.fov_deg) / 2.0)
    xd, yd = (u - width / 2.0) / fx, (v - height / 2.0) / fx
    k = 1.0 + cam.k1 * (xd * xd + yd * yd)
    xn, yn = xd * k, yd * k
    pitch = math.radians(cam.pitch_deg)
    down = math.sin(pitch) + yn * math.cos(pitch)
    if np.any(down <= 1e-6):
        return None
    t = cam.height_cm / down
    return np.stack([t * (math.cos(pitch) - yn * math.sin(pitch)), t * xn], axis=1)


class LaneDetector:
    """Stateful dashed-line detector: call :meth:`detect` once per frame, :meth:`reset` between runs."""

    def __init__(self, config: LaneDetectorConfig | None = None) -> None:
        self.config = config or LaneDetectorConfig()
        k = self.config.line_kernel
        self._kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
        self._prev: np.ndarray | None = None  # previous path at working resolution, shape (N, 2)
        self._lost_frames = 0
        self._jump: np.ndarray | None = None  # candidate path after a jump, waiting for confirmation
        self._jump_frames = 0  # frames in a row the candidate was seen
        self._roi_top_px = 0
        self._size = (self.config.work_width, 1)  # working image size (for the floor projection)
        self._auto_polarity: str | None = None  # polarity chosen in "auto" mode (kept between frames)
        self._other_votes = 0  # frames in a row voting for the other polarity
        self._background: np.ndarray | None = None  # local background brightness (closing) of the last frame
        self._response: np.ndarray | None = None  # black-hat response of the last frame (same size)
        self._roi: np.ndarray | None = None  # region of interest of the last frame ("lines are dark" version)
        self._track_level = 0.0  # typical track brightness of the last frame (see _track_mask)
        self._edge_labels: np.ndarray | None = None  # loose-mask labels of the last frame (edge_detection)
        self._edge_ids: np.ndarray | None = None  # bool per label: that component is a solid line
        self._edges: tuple = ()  # (image polylines, floor polylines) of the last frame, original image scale
        self._sheet_now: np.ndarray | None = None  # sheet colour (B-G, R-G) seen in front of the car in this frame
        self._sheet_memory: np.ndarray | None = None  # sheet colour around the dashes, averaged over the found frames
        self._track: np.ndarray | None = None  # track mask of the last frame
        self._scale = 1.0  # working width / original width of the last frame
        self.last_mask: np.ndarray | None = None  # line mask of the last frame (debug only)
        self.debug: list | None = None  # set to [] to collect (x, y, reason) for every blob (debug only)
        self.reset()

    def reset(self) -> None:
        """Forget previous frames (call before each run)."""
        self._prev = None
        self._lost_frames = 0
        self._jump = None
        self._jump_frames = 0
        self._auto_polarity = None
        self._other_votes = 0
        self._sheet_now = None
        self._sheet_memory = None
        self.last_mask = None

    # ------------------------------------------------------------------ main entry point
    def detect(self, image: np.ndarray) -> LaneEstimate:
        """Find the dashed middle line in a BGR image. Never modifies ``image``."""
        cfg = self.config
        h0, w0 = image.shape[:2]
        scale = cfg.work_width / w0
        small = self._downscale(image, (cfg.work_width, max(1, round(h0 * scale))))
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY) if small.ndim == 3 else small
        h = gray.shape[0]
        y0, y1 = int(cfg.roi_top * h), int(cfg.roi_bottom * h)
        self._roi_top_px = y0
        roi = gray[y0:y1]

        polarity = self._polarity(roi)
        self._edges = ((), ())
        self._scale = scale
        chain = self._find_chain(small, gray, roi, polarity)
        if len(chain) < cfg.min_dashes:
            return self._lost(polarity)

        path = self._fit_path(chain, bottom=y1 - 1, width=gray.shape[1])
        if not self._plausible(path):
            return self._lost(polarity)
        path = self._smooth(path)
        self._prev = path
        self._remember_sheet(chain, small[y0:y1])
        self._lost_frames = 0

        inv = 1.0 / scale
        points = tuple((int(round(x * inv)), int(round(y * inv))) for x, y in path)
        dashes = tuple((int(round(b.x * inv)), int(round(b.y * inv))) for b in chain)
        confidence = min(1.0, len(chain) / cfg.full_confidence_dashes)
        return LaneEstimate(True, points, confidence, dashes, polarity, *self._edges)

    def _find_chain(self, small: np.ndarray, gray: np.ndarray, roi: np.ndarray, polarity: str) -> list[_Blob]:
        """Steps 2-4 for one polarity: line mask, dash blobs, chain."""
        cfg = self.config
        h = gray.shape[0]
        y0, y1 = int(cfg.roi_top * h), int(cfg.roi_bottom * h)
        self._size = (gray.shape[1], h)
        mask, response = self._line_mask(roi, polarity, with_response=True)
        self.last_mask = mask
        self._edge_labels = self._edge_ids = None
        if cfg.edge_detection:
            self._find_edges(y0)
        track = self._track = self._track_mask(roi, polarity, mask)
        colour = self._colour_mask(small[y0:y1], track) if small.ndim == 3 else None
        blobs = self._dash_blobs(mask, y0, track, colour, response)
        if cfg.ground_chaining:
            blobs = self._on_ground(blobs, gray.shape[1], h)
        return self._chain(blobs, bottom=y1 - 1)

    # ------------------------------------------------------------------ steps
    @staticmethod
    def _downscale(image: np.ndarray, size: tuple[int, int]) -> np.ndarray:
        """Resize to the working size. Exact halvings first: they are ~10x faster than one large non-integer
        INTER_AREA step (1280x720 -> 424: ~0.4 ms instead of ~3.5 ms) and give the same average of pixels."""
        while image.shape[1] >= 2 * size[0] and image.shape[0] >= 2 * size[1]:
            image = cv2.resize(image, (image.shape[1] // 2, image.shape[0] // 2), interpolation=cv2.INTER_AREA)
        if (image.shape[1], image.shape[0]) == size:
            return image
        return cv2.resize(image, size, interpolation=cv2.INTER_AREA)

    def _polarity(self, roi: np.ndarray) -> str:
        """Polarity to use; in auto mode a single odd frame (car facing the floor) does not flip it."""
        if self.config.polarity != "auto":
            return self.config.polarity
        vote = self._polarity_vote(roi)
        if vote is None:  # no clear line contrast in front of the car: keep the current polarity
            return self._auto_polarity or "dark_on_light"
        if self._auto_polarity is None:
            self._auto_polarity = vote
        if vote == self._auto_polarity:
            self._other_votes = 0
        else:
            self._other_votes += 1
            if self._other_votes >= self.config.auto_switch_frames:
                self._auto_polarity, self._other_votes = vote, 0
        return self._auto_polarity

    def _polarity_vote(self, roi: np.ndarray) -> str | None:
        # Just in front of the car the image is mostly track. Split that band into a dark and a light
        # class (Otsu, relative to the image, no fixed brightness): the larger class is the track.
        band = roi[int(roi.shape[0] * (1.0 - self.config.auto_band)) :]
        if band.size == 0:
            return "dark_on_light"
        if self.config.ratio_polarity:
            # Lines differ from the track by a large brightness FACTOR (black ink on white: ~6-50x; white paint on
            # dark grey: ~8x). A glare spot on a glossy sheet is at most ~2x brighter (255 is the limit), so it does
            # not flip the vote, unlike a split into two classes. Compare the darkest 1 % and the lightest 1 %
            # with the typical (median) pixel, which is track.
            dark_end, mid, light_end = np.percentile(band, (1, 50, 99))
            darker = (mid + 1.0) / (dark_end + 1.0)
            lighter = (light_end + 1.0) / (mid + 1.0)
            if max(darker, lighter) < self.config.polarity_min_factor:
                return None  # no line in the band (only glare, shadows): no vote
            return "dark_on_light" if darker >= lighter else "light_on_dark"
        _, light = cv2.threshold(band, 0, 1, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        return "dark_on_light" if float(light.mean()) >= 0.5 else "light_on_dark"

    def _line_mask(self, roi: np.ndarray, polarity: str, with_response: bool = False):
        """Mask of thin line pixels (and, with ``with_response``, the black-hat / top-hat image itself)."""
        cfg = self.config
        # Work on "lines are dark": invert a dark track (top-hat of the image = black-hat of the inverse).
        dark = roi if polarity == "dark_on_light" else cv2.bitwise_not(roi)
        response = cv2.morphologyEx(dark, cv2.MORPH_BLACKHAT, self._kernel)
        if cfg.min_dark_ratio > 0:
            # Darker than the local background by a fraction of it: background = closing = dark + response.
            background = cv2.add(dark, response)
            self._background = background
            self._response = response
            self._roi = dark
            self._track_level = self._track_brightness_level(background)
            relative = response.astype(np.float32) >= cfg.min_dark_ratio * background.astype(np.float32)
            mask = ((response > cfg.min_contrast) & relative).astype(np.uint8) * 255
        else:
            otsu, _ = cv2.threshold(response, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            level = max(float(otsu), float(cfg.min_contrast))
            mask = (response > level).astype(np.uint8) * 255
        return (mask, response) if with_response else mask

    def _track_brightness_level(self, background: np.ndarray) -> float:
        """Typical brightness of the track: a high percentile of the local background (the light part of the
        region), saturated glare left out."""
        sample = background[::2, ::2]  # every 4th pixel is plenty for a percentile, and 4x faster
        sample = sample[sample < 250]  # saturated glare is not the track
        return float(np.percentile(sample, self.config.track_percentile)) if sample.size else 255.0

    def _track_mask(self, roi: np.ndarray, polarity: str, mask: np.ndarray | None = None) -> np.ndarray:
        """1 where the pixel looks like the track surface (the side opposite to the lines)."""
        cfg = self.config
        if cfg.min_dark_ratio > 0 and cfg.track_brightness > 0 and mask is not None:
            # Track = not a line pixel AND the local background is about as light as the track (the light part of
            # the region: a high percentile of the background brightness, saturated glare left out). A rug, a mat,
            # furniture or a dark floor are darker.
            light = self._background >= cfg.track_brightness * self._track_level
            return (light & (mask == 0)).astype(np.uint8)
        mode = cv2.THRESH_BINARY if polarity == "dark_on_light" else cv2.THRESH_BINARY_INV
        _, track = cv2.threshold(roi, 0, 1, mode + cv2.THRESH_OTSU)
        return track

    def _colour_mask(self, band: np.ndarray, track: np.ndarray | None = None) -> np.ndarray | None:
        """1 where the pixel is strongly coloured (e.g. the red part of a kerb) and does not have the colour of
        the sheet itself; None if the test is off."""
        cfg = self.config
        if cfg.colour_chroma <= 0:
            return None
        b, g, r = cv2.split(band)
        chroma = cv2.subtract(cv2.max(cv2.max(b, g), r), cv2.min(cv2.min(b, g), r))
        mask = (chroma >= cfg.colour_chroma).astype(np.uint8)
        if not cfg.sheet_colour or track is None:
            return mask
        for sheet in self._sheet_colours(band, track):
            # Remove the part of the colour that is "some shade of the sheet" (grey ... sheet_max_gain x sheet
            # colour); what is left must still be strongly coloured.
            ys, xs = np.nonzero(mask)
            if not len(ys):
                break
            pixels = band[ys, xs].astype(np.float32)
            x, y = pixels[:, 0] - pixels[:, 1], pixels[:, 2] - pixels[:, 1]  # B-G, R-G: zero for any grey
            sx, sy = float(sheet[0]), float(sheet[1])
            shade = np.clip((x * sx + y * sy) / (sx * sx + sy * sy), 0.0, cfg.sheet_max_gain)
            x, y = x - shade * sx, y - shade * sy
            left = np.maximum(np.maximum(np.abs(x), np.abs(y)), np.abs(x - y))  # same measure as chroma
            mask[ys, xs] = left >= cfg.colour_chroma
        return mask

    def _sheet_colours(self, band: np.ndarray, track: np.ndarray) -> list[np.ndarray]:
        """Colours (B-G, R-G) the sheet may have in this frame, grey ones left out (nothing to allow for).

        Now = the median of the track pixels in the lowest part of the region, just in front of the car.
        Memory = the colour around the dashes of the line found in the last frames (_remember_sheet). It is used
        alone as long as it is recent: with the car half off the sheet the floor fills the near part, but the sheet
        keeps its colour. At the start (no memory) "now" is used; after a long loss both are (the memory may be
        wrong or too old).
        """
        top = int(band.shape[0] * (1.0 - self.config.auto_band))
        near = band[top::2, ::2][track[top::2, ::2] > 0].astype(np.int16)
        self._sheet_now = None
        if len(near) >= 100:  # fewer track pixels (close object, glare): no measure in this frame
            self._sheet_now = self._typical_colour(near)
        if self._sheet_memory is None:
            colours = (self._sheet_now,)
        elif self._lost_frames <= self.config.sheet_memory_frames:
            colours = (self._sheet_memory,)
        else:
            colours = (self._sheet_memory, self._sheet_now)
        return [c for c in colours
                if c is not None and max(abs(c[0]), abs(c[1]), abs(c[0] - c[1])) >= self.config.sheet_min_chroma]

    @staticmethod
    def _typical_colour(pixels: np.ndarray) -> np.ndarray:
        """Median (B-G, R-G) of BGR pixels given as int16, shape (N, 3)."""
        return np.median(pixels[:, (0, 2)] - pixels[:, 1:2], axis=0)

    def _remember_sheet(self, chain: list[_Blob], band: np.ndarray) -> None:
        """The line was found: what lies around its dashes (not line pixels) is the sheet. Learn its colour."""
        cfg = self.config
        if cfg.colour_chroma <= 0 or not cfg.sheet_colour or band.ndim != 3 or self._track is None:
            return
        reach = 2 * cfg.colour_margin  # px around a dash centre
        patches = []
        for dash in chain:
            x, y = int(dash.x), int(dash.y) - self._roi_top_px
            area = np.s_[max(0, y - reach) : y + reach + 1, max(0, x - reach) : x + reach + 1]
            patches.append(band[area][self._track[area] > 0])
        around = np.concatenate(patches).astype(np.int16)
        if len(around) < 20:
            return
        colour = self._typical_colour(around)
        if self._sheet_memory is None or self._lost_frames > cfg.sheet_memory_frames:
            self._sheet_memory = colour  # first time, or a new start after a long loss (maybe another sheet)
        else:
            self._sheet_memory = self._sheet_memory + cfg.sheet_learn_rate * (colour - self._sheet_memory)

    @staticmethod
    def _ring_fraction(
        integral: np.ndarray, box: tuple[int, int, int, int], margin: int, with_inside: bool = False
    ) -> float | None:
        """Fraction of 1-pixels in the ring of width ``margin`` around ``box`` (left, top, w, h).

        ``with_inside``: count the box itself too (box + ring).
        """
        left, top, w, h = box
        rows, cols = integral.shape[0] - 1, integral.shape[1] - 1
        xa, ya = max(0, left - margin), max(0, top - margin)
        xb, yb = min(cols, left + w + margin), min(rows, top + h + margin)
        outer = int(integral[yb, xb] - integral[ya, xb] - integral[yb, xa] + integral[ya, xa])
        if with_inside:
            return outer / max(1, (xb - xa) * (yb - ya))
        inner = int(integral[top + h, left + w] - integral[top, left + w] - integral[top + h, left]
                    + integral[top, left])
        ring_area = (xb - xa) * (yb - ya) - w * h
        return (outer - inner) / ring_area if ring_area > 0 else None

    def _dash_blobs(
        self,
        mask: np.ndarray,
        y_offset: int,
        track: np.ndarray | None = None,
        colour: np.ndarray | None = None,
        response: np.ndarray | None = None,
    ) -> list[_Blob]:
        cfg = self.config
        n, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
        integral = cv2.integral(track) if track is not None else None
        colour_integral = cv2.integral(colour) if colour is not None else None
        blobs = []
        for i in range(1, n):
            _, top, w, h, area = stats[i]
            near = cfg.near_dash_range_cm > 0 and self._is_near_dash(stats[i], labels, i, y_offset)
            why = self._reject_reason(stats[i], integral, colour_integral, near)
            cx, cy = centroids[i]
            if self.debug is not None:
                self.debug.append((float(cx), float(cy) + y_offset, why or "ok"))
            if why:
                continue
            left = int(stats[i][0])
            crop = labels[top : top + h, left : left + w] == i
            if self._edge_ids is not None and self.config.edge_reject_dashes:
                # A piece of a solid line (the strict mask broke it where the line is faint or blurred): the loose
                # mask joins the pieces into one long component.
                under = self._edge_labels[top : top + h, left : left + w][crop]
                if self._edge_ids[under].any():
                    self._why("edge")
                    continue
            if cfg.max_core_brightness > 0 and self._roi is not None and self._track_level > 0:
                # The darkest pixel of a painted dash is clearly darker than the track. A strip of plain sheet
                # between two glare streaks looks "dark" next to the glare, but it is as light as the track.
                darkest = float(self._roi[top : top + h, left : left + w][crop].min())
                if darkest > cfg.max_core_brightness * self._track_level:
                    self._why("pale")
                    continue
            size = None
            if cfg.dash_max_length_cm > 0 or cfg.dash_max_width_cm > 0 or cfg.near_dash_range_cm > 0:
                size = self._floor_size(crop, left, top + y_offset)
                if self.debug is not None and size is not None:
                    self.debug[-1] = (self.debug[-1][0], self.debug[-1][1], f"{size[0]:.0f}x{size[1]:.1f}")
                if size is not None and (
                    (cfg.dash_max_length_cm > 0 and size[0] > cfg.dash_max_length_cm)
                    or (cfg.dash_max_width_cm > 0 and size[1] > cfg.dash_max_width_cm)
                ):
                    if self.debug is not None:
                        self.debug[-1] = (self.debug[-1][0], self.debug[-1][1], "floor " + self.debug[-1][2])
                    continue
            peak = 0.0
            if response is not None and cfg.min_peak_ratio > 0:
                peak = float(response[top : top + h, left : left + w][crop].max())
            blobs.append(_Blob(float(cx), float(cy) + y_offset, peak, width_cm=size[1] if size else 0.0))
        if response is not None and cfg.min_peak_ratio > 0 and blobs:
            # Relative contrast test: faint marks next to full-contrast dashes are not dashes.
            floor = cfg.min_peak_ratio * max(b.peak for b in blobs)
            blobs = [b for b in blobs if b.peak >= floor]
        return blobs

    def _is_near_dash(self, stat: np.ndarray, labels: np.ndarray, label: int, y_offset: int) -> bool:
        """True if a component over the pixel limits is a dash close to the car, by its size on the floor."""
        cfg = self.config
        left, top, w, h, area = (int(v) for v in stat)
        if area < cfg.dash_min_area or top == 0:
            return False
        if (area <= cfg.dash_max_area and w <= cfg.dash_max_width and h <= cfg.dash_max_height
                and max(w, h) <= cfg.dash_max_aspect * min(w, h)):
            return False  # inside the pixel limits: nothing to decide here
        if left == 0 or left + w >= self._size[0]:
            return False  # cut by the side of the image: what is left of a road edge leaving the view looks like a dash
        crop = labels[top : top + h, left : left + w] == label
        u = left + float(np.nonzero(crop[-1])[0].mean())  # lowest row = nearest point
        nearest = cfg.camera.to_ground(u, float(top + y_offset + h - 1), *self._size)
        if nearest is None or math.hypot(*nearest) > cfg.near_dash_range_cm:
            return False
        size = self._floor_size(crop, left, top + y_offset)
        return (size is not None and size[0] <= cfg.near_dash_max_length_cm
                and cfg.near_dash_min_width_cm <= size[1] <= cfg.near_dash_max_width_cm)

    def _reject_reason(self, stat: np.ndarray, integral: np.ndarray | None, colour_integral: np.ndarray | None,
                       near_dash: bool = False) -> str:
        """Why a connected component is not a dash ("" = it may be a dash). ``near_dash``: its size was checked on
        the floor (_is_near_dash), so the pixel limits do not apply."""
        cfg = self.config
        left, top, w, h, area = (int(v) for v in stat)
        if not near_dash:
            if not cfg.dash_min_area <= area <= cfg.dash_max_area:
                return "area"
            if w > cfg.dash_max_width or h > cfg.dash_max_height:
                return "size"
            if max(w, h) > cfg.dash_max_aspect * min(w, h):
                return "thin"
        if top == 0:  # touches the top of the region: background clutter, not a dash on the track
            return "top"
        box = (left, top, w, h)
        if integral is not None:
            # A dash lies ON the track: the ring around its box must be mostly track surface.
            frac = self._ring_fraction(integral, box, cfg.track_margin)
            if frac is not None and frac < (cfg.near_dash_min_ring if near_dash else cfg.min_track_ring):
                return "ring"
        if colour_integral is not None:
            # A dash and the track around it are grey/white/black. A kerb block is coloured itself
            # (yellow) or has coloured neighbours (the red blocks of a red/white kerb).
            frac = self._ring_fraction(colour_integral, box, cfg.colour_margin, with_inside=True)
            if frac is not None and frac > cfg.max_colour_ring:
                return "colour"
        return ""

    def _why(self, reason: str) -> None:
        """Debug only: replace the reason of the last recorded blob."""
        if self.debug:
            x, y, _ = self.debug[-1]
            self.debug[-1] = (x, y, reason)

    def _floor_size(self, crop: np.ndarray, left: int, top: int) -> tuple[float, float] | None:
        """Length and width (cm) of a blob seen on the floor: its pixels are projected with the camera model and
        measured along their main direction and across it. None if the blob reaches the horizon."""
        ys, xs = np.nonzero(crop)
        step = max(1, len(xs) // 150)  # at most ~150 pixels: enough for a size, keeps it fast
        u = xs[::step].astype(np.float64) + left
        v = ys[::step].astype(np.float64) + top
        floor = _to_ground_many(self.config.camera, u, v, *self._size)
        if floor is None or len(floor) < 3:
            return None
        centred = floor - floor.mean(axis=0)
        _, vectors = np.linalg.eigh(centred.T @ centred)
        along = centred @ vectors[:, 1]  # main direction (largest spread)
        across = centred @ vectors[:, 0]
        return float(np.ptp(along)), float(np.ptp(across))

    def _on_ground(self, blobs: list[_Blob], width: int, height: int) -> list[_Blob]:
        """Floor position (cm) of each dash; dashes above the horizon or too far away are dropped."""
        cfg = self.config
        self._size = (width, height)
        kept = []
        for b in blobs:
            g = cfg.camera.to_ground(b.x, b.y, width, height)
            if g is not None and g[0] <= cfg.ground_max_range_cm:
                b.gx, b.gy = g
                kept.append(b)
        return kept

    def _pos(self, b: _Blob) -> tuple[float, float]:
        """Coordinates used for chaining: floor cm (ground_chaining) or image px."""
        return (b.gx, b.gy) if self.config.ground_chaining else (b.x, b.y)

    def _chain(self, blobs: list[_Blob], bottom: int) -> list[_Blob]:
        """Try a few seed dashes, follow the dashes forward from each, keep the best chain."""
        cfg = self.config
        if not blobs:
            return []
        prev = self._prev if self._lost_frames <= cfg.memory_frames else None

        tracked: list[_Blob] = []
        if prev is not None:
            # Seed near the previous line (tracking).
            dists = [float(np.min(np.hypot(prev[:, 0] - b.x, prev[:, 1] - b.y))) for b in blobs]
            near = [(d + 0.3 * (bottom - b.y), b) for d, b in zip(dists, blobs) if d <= cfg.seed_max_distance]
            if near:
                tracked = self._grow(min(near, key=lambda t: t[0])[1], blobs, prev)

        def score(chain: list[_Blob]) -> float:
            return self._score(chain, bottom)

        # Fresh start: seeds close to the car (on the floor, or near the bottom centre of the image); keep the
        # best-scoring chain.
        cx = cfg.work_width / 2
        if cfg.ground_chaining:
            near = sorted(blobs, key=lambda b: math.hypot(b.gx, b.gy))
        else:
            near = sorted(blobs, key=lambda b: abs(b.x - cx) + 0.5 * (bottom - b.y))
        seeds = near[: cfg.fresh_seeds]
        fresh: list[_Blob] = []
        for seed in seeds:
            chain = self._grow_both_ways(seed, blobs)
            if score(chain) > score(fresh):
                fresh = chain

        if cfg.near_dash_range_cm > 0 and tracked and score(fresh) > score(tracked):
            known = {id(b) for b in tracked}
            added = [b for b in fresh if id(b) not in known]
            if len(added) == len(fresh) - len(tracked) and all(b.width_cm >= cfg.near_dash_min_width_cm for b in added):
                return fresh  # the same line, with the dash next to the car as well (a real dash, not a speck)

        # The tracked line wins unless a fresh chain is clearly better (avoids locking onto a wrong line).
        if len(tracked) >= cfg.keep_tracked_chain and score(tracked) + cfg.switch_margin >= score(fresh):
            return tracked
        if score(fresh) >= score(tracked):
            return fresh
        return tracked

    def _score(self, chain: list[_Blob], bottom: int) -> float:
        """Chain score: number of dashes (capped) minus a penalty for starting far from the car."""
        cfg = self.config
        if len(chain) < cfg.min_dashes:
            return -math.inf
        if cfg.ground_chaining and cfg.ground_max_start_cm > 0:
            if min(math.hypot(b.gx, b.gy) for b in chain) > cfg.ground_max_start_cm:
                return -math.inf  # the chain starts too far from the car: something beyond the track, not our line
        roi_height = max(1.0, bottom - self._roi_top_px)
        lowest = max(b.y for b in chain)
        n = min(len(chain), cfg.score_max_dashes) if cfg.score_max_dashes > 0 else len(chain)
        score = n - cfg.far_penalty * (bottom - lowest) / roi_height
        if self._edge_ids is not None and cfg.edge_cross_penalty > 0 and self._crosses_edge(max(chain, key=lambda b: b.y)):
            score -= cfg.edge_cross_penalty  # the road edge lies between the car and these dashes
        return score

    # ------------------------------------------------------------------ solid lines (edge_detection)
    def _find_edges(self, y0: int) -> None:
        """Label the loose line mask; mark the components that are solid lines; build their polylines."""
        cfg = self.config
        resp = self._response
        bg = self._background
        level = self._track_level
        bgf = bg.astype(np.float32)
        # Only pixels ON the sheet (light local background): a far edge line must not merge with the room beyond.
        loose = ((resp > cfg.edge_min_contrast) & (resp.astype(np.float32) >= cfg.edge_dark_ratio * bgf)
                 & (bgf >= cfg.edge_pixel_background * level)).astype(np.uint8)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(loose, connectivity=8)
        ids = np.zeros(n, dtype=bool)
        polys_img, polys_floor = [], []
        inv = 1.0 / self._scale
        width, height = self._size
        light = (self._roi >= cfg.track_brightness * level).astype(np.uint8)
        ring_kernel = np.ones((7, 7), np.uint8)
        for i in range(1, n):
            left, top, w, h, area = (int(v) for v in stats[i])
            if area < cfg.edge_min_area or top == 0:
                continue  # small, or touches the top of the region: the room beyond the sheet, not a painted line
            crop = labels[top : top + h, left : left + w] == i
            ys, xs = np.nonzero(crop)
            step = max(1, len(xs) // 200)
            u, v = xs[::step] + float(left), ys[::step] + float(top + y0)
            floor = self._floor_points(u, v)
            if len(floor) < 3:
                continue
            centred = floor - floor.mean(axis=0)
            _, vectors = np.linalg.eigh(centred.T @ centred)
            if float(np.ptp(centred @ vectors[:, 1])) < cfg.edge_min_length_cm:
                continue
            # On the track (light local background, light ring) and really dark (painted line, not the sheet border).
            if np.median(bg[top : top + h, left : left + w][crop]) < cfg.edge_min_background * level:
                continue
            if np.percentile(self._roi[top : top + h, left : left + w][crop], 20) > cfg.edge_max_core * level:
                continue
            ya, yb = max(0, top - 3), min(labels.shape[0], top + h + 3)
            xa, xb = max(0, left - 3), min(labels.shape[1], left + w + 3)
            ring = cv2.dilate((labels[ya:yb, xa:xb] == i).astype(np.uint8), ring_kernel) & (1 - loose[ya:yb, xa:xb])
            if ring.any() and float(light[ya:yb, xa:xb][ring > 0].mean()) < cfg.edge_min_ring:
                continue
            ids[i] = True
            for line in self._centre_lines(crop, left, top + y0, w >= h):
                floor_line = [cfg.camera.to_ground(x, y, width, height) for x, y in line]
                keep = [(p, f) for p, f in zip(line, floor_line) if f is not None and f[0] <= cfg.ground_max_range_cm]
                if len(keep) >= 2:
                    polys_img.append(tuple((int(round(x * inv)), int(round(y * inv))) for (x, y), _ in keep))
                    polys_floor.append(tuple((round(f[0], 2), round(f[1], 2)) for _, f in keep))
        self._edge_labels, self._edge_ids = labels, ids
        self._edges = (tuple(polys_img), tuple(polys_floor))

    def _floor_points(self, u: np.ndarray, v: np.ndarray) -> np.ndarray:
        """Floor points (cm) of pixels; pixels above the horizon or beyond ground_max_range_cm are left out."""
        cam, (width, height) = self.config.camera, self._size
        fx = (width / 2.0) / math.tan(math.radians(cam.fov_deg) / 2.0)
        xd, yd = (u - width / 2.0) / fx, (v - height / 2.0) / fx
        k = 1.0 + cam.k1 * (xd * xd + yd * yd)
        xn, yn = xd * k, yd * k
        pitch = math.radians(cam.pitch_deg)
        down = math.sin(pitch) + yn * math.cos(pitch)
        ok = down > 1e-6
        t = cam.height_cm / down[ok]
        pts = np.stack([t * (math.cos(pitch) - yn[ok] * math.sin(pitch)), t * xn[ok]], axis=1)
        return pts[pts[:, 0] <= self.config.ground_max_range_cm]

    def _centre_lines(self, crop: np.ndarray, left: int, top: int, by_column: bool) -> list[list[tuple[float, float]]]:
        """Centre line of a long component: the middle of each run of pixels per column (or per row), chained
        greedily from the point nearest the bottom of the image; a big gap starts a new polyline."""
        cfg = self.config
        grid = crop if by_column else crop.T
        n = grid.shape[1]
        stride = max(1, n // cfg.edge_points)
        pts = []
        for c in range(0, n, stride):
            col = grid[:, c].astype(np.int8)
            d = np.diff(np.concatenate([[0], col, [0]]))
            starts, ends = np.nonzero(d == 1)[0], np.nonzero(d == -1)[0]
            for a, b in zip(starts, ends):
                m = (a + b - 1) / 2.0
                pts.append((c + left, m + top) if by_column else (m + left, c + top))
        lines: list[list[tuple[float, float]]] = []
        if not pts:
            return lines
        arr = np.array(sorted(pts, key=lambda p: -p[1]), dtype=np.float64)
        free = np.ones(len(arr), dtype=bool)
        gap = 3.0 * stride + 2.0
        a = 0 if by_column else 1  # along the sampling axis; a jump across it (to a parallel line) costs 3x
        while free.any():
            k = int(np.argmax(free))  # lowest free point in the image (nearest the car)
            free[k] = False
            line = [k]
            while free.any():
                cur = arr[line[-1]]
                cost = np.abs(arr[:, a] - cur[a]) + 3.0 * np.abs(arr[:, 1 - a] - cur[1 - a])
                cost[~free] = np.inf
                j = int(np.argmin(cost))
                if cost[j] > gap:
                    break
                free[j] = False
                line.append(j)
            if len(line) >= 2:
                lines.append([(float(arr[j, 0]), float(arr[j, 1])) for j in line])
        return lines

    def _step_crosses_edge(self, a: _Blob, b: _Blob) -> bool:
        """(edge_detection) True if the step between two dashes passes over a solid line: the middle line never
        crosses a road edge, so these are dashes of two different roads."""
        if self._edge_ids is None or not self._edge_ids.any():
            return False
        labels, ids = self._edge_labels, self._edge_ids
        rows, cols = labels.shape
        for t in (0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8):
            x = int(round(a.x + t * (b.x - a.x)))
            y = int(round(a.y + t * (b.y - a.y))) - self._roi_top_px
            if 0 <= y < rows and 0 <= x < cols and ids[labels[y, x]]:
                return True
        return False

    def _crosses_edge(self, blob: _Blob) -> bool:
        """True if the straight image line from the car (bottom centre) to this dash passes over a solid line."""
        labels, ids = self._edge_labels, self._edge_ids
        rows, cols = labels.shape
        x0, y0 = cols / 2.0, rows - 1.0
        x1, y1 = blob.x, blob.y - self._roi_top_px
        steps = int(max(abs(x1 - x0), abs(y1 - y0)) / 2) + 1
        for t in np.linspace(0.0, 1.0, steps, endpoint=False)[1:]:
            x, y = int(round(x0 + t * (x1 - x0))), int(round(y0 + t * (y1 - y0)))
            if 0 <= y < rows and 0 <= x < cols and ids[labels[y, x]]:
                # do not count the dash's own surroundings (the last 10 % of the way)
                return t < 0.9
        return False

    def _grow_both_ways(self, seed: _Blob, blobs: list[_Blob]) -> list[_Blob]:
        """Grow forward (up the image) from the seed, then backward towards the car; bottom first."""
        forward = self._grow(seed, blobs, None)
        if len(forward) >= 2:
            (ax, ay), (bx, by) = self._pos(forward[0]), self._pos(forward[1])
            dx, dy = ax - bx, ay - by
            norm = math.hypot(dx, dy) or 1.0
            back_dir = (dx / norm, dy / norm)
        else:
            back_dir = (-1.0, 0.0) if self.config.ground_chaining else (0.0, 1.0)  # towards the car
        taken = {id(b) for b in forward[1:]}
        backward = self._grow(seed, [b for b in blobs if id(b) not in taken], None, back_dir, False)
        return self._trim_odd_ends(backward[:0:-1] + forward)

    def _trim_odd_ends(self, chain: list[_Blob]) -> list[_Blob]:
        """Painted dashes are evenly spaced on the floor. A first or last step much longer than the typical
        step of the chain is a jump to something else (a piece of border next to the car): drop that end."""
        ratio = self.config.ground_step_ratio
        if not self.config.ground_chaining or ratio <= 0:
            return chain
        while len(chain) >= 4:
            steps = [math.dist(self._pos(a), self._pos(b)) for a, b in zip(chain, chain[1:])]
            typical = float(np.median(steps[1:-1]))
            if steps[0] > ratio * typical:
                chain = chain[1:]
            elif steps[-1] > ratio * typical:
                chain = chain[:-1]
            else:
                break
        return chain

    def _grow(
        self,
        seed: _Blob,
        blobs: list[_Blob],
        prev: np.ndarray | None,
        direction: tuple[float, float] | None = None,
        forward: bool = True,
    ) -> list[_Blob]:
        """Follow the dashes from ``seed``: next dash = close and in nearly the same direction.

        Going forward (away from the car) the gaps shrink with perspective, so a gap may not grow
        much; going backward (towards the car) only ``max_step`` applies.
        """
        cfg = self.config
        ground = cfg.ground_chaining
        chain = [seed]
        used = {id(seed)}
        if direction is None:
            direction = self._initial_direction(seed, prev)
        if ground:
            first_turn, turn_limit = cfg.ground_first_turn_deg, cfg.ground_max_turn_deg
        else:
            first_turn, turn_limit = cfg.first_turn_deg, cfg.max_turn_deg
        # First jump without history: wider limit. Growing backwards (direction given) in floor mode: the
        # direction is already known from the forward chain, so the normal limit applies.
        max_turn = turn_limit if prev is not None or (ground and not forward) else first_turn
        step_limit = float(cfg.max_step)
        while True:
            cur = chain[-1]
            cx, cy = self._pos(cur)
            if ground:  # floor model less exact far away: allow a little more there
                step_limit = cfg.ground_max_step_cm + cfg.ground_step_per_cm * max(0.0, cur.gx)
            candidates = []
            for k, b in enumerate(blobs):
                if id(b) in used:
                    continue
                bx, by = self._pos(b)
                if ground and not forward and bx >= cx:
                    continue  # growing back towards the car: each dash must be nearer than the last one
                vx, vy = bx - cx, by - cy
                dist = math.hypot(vx, vy)
                if dist == 0 or dist > step_limit or (ground and dist < cfg.ground_min_step_cm):
                    continue
                cos = (vx * direction[0] + vy * direction[1]) / dist
                if cos < math.cos(math.radians(max_turn)):
                    continue
                # Prefer straight continuation; on the very first jump in the image (no direction known yet)
                # the nearest dash wins. On the floor "straight ahead" is meaningful even for the first jump.
                bend = 0.0 if len(chain) == 1 and prev is None and not ground else 2.0 * (1.0 - cos)
                candidates.append((dist * (1.0 + bend), k, b))  # k: on equal cost the first blob wins
            # cheapest candidate whose gap to the current dash is clean track (see _gap_filled)
            best = next((b for _, _, b in sorted(candidates)
                         if not self._gap_filled(cur, b) and not self._step_crosses_edge(cur, b)), None)
            if best is None:
                break
            bx, by = self._pos(best)
            dist = math.hypot(bx - cx, by - cy)
            direction = ((bx - cx) / dist, (by - cy) / dist)
            chain.append(best)
            used.add(id(best))
            max_turn = turn_limit
            if forward and not ground:  # image only: far gaps shrink with perspective
                step_limit = min(float(cfg.max_step), max(float(cfg.min_step_limit), cfg.max_step_growth * dist))
        return chain

    def _gap_filled(self, a: _Blob, b: _Blob) -> bool:
        """True if the gap between two blobs is not clean track: a solid border broken into pieces by the mask
        stays darkish between the pieces, while between two painted dashes there is white (or grey) track."""
        cfg = self.config
        if cfg.max_gap_darkness <= 0 or self._background is None or self._response is None:
            return False
        rows, cols = self._response.shape
        darkest_gap = 1.0
        for t in (0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.75, 0.85):
            x = int(round(a.x + t * (b.x - a.x)))
            y = int(round(a.y + t * (b.y - a.y))) - self._roi_top_px
            if 0 <= y < rows and 0 <= x < cols:
                darkness = float(self._response[y, x]) / max(1.0, float(self._background[y, x]))
                darkest_gap = min(darkest_gap, darkness)
        return darkest_gap >= cfg.max_gap_darkness

    def _initial_direction(self, seed: _Blob, prev: np.ndarray | None) -> tuple[float, float]:
        """Direction to look for the next dash: along the previous path, else straight ahead (up the image)."""
        ground = self.config.ground_chaining
        if prev is not None and len(prev) >= 2:
            i = int(np.argmin(np.hypot(prev[:, 0] - seed.x, prev[:, 1] - seed.y)))
            j = min(i + 1, len(prev) - 1)
            i = j - 1
            a, b = prev[i], prev[j]
            if ground:
                cam, (w, h) = self.config.camera, self._size
                a, b = cam.to_ground(a[0], a[1], w, h), cam.to_ground(b[0], b[1], w, h)
            if a is not None and b is not None:
                dx, dy = b[0] - a[0], b[1] - a[1]
                norm = math.hypot(dx, dy)
                if norm > 0:
                    return (dx / norm, dy / norm)
        return (1.0, 0.0) if ground else (0.0, -1.0)

    def _fit_path(self, chain: list[_Blob], bottom: int, width: int) -> np.ndarray:
        """Smooth curve through the dashes, resampled to ``path_points`` points (bottom first)."""
        cfg = self.config
        pts = np.array([(b.x, b.y) for b in chain], dtype=np.float64)
        if cfg.extend_to_bottom:
            d = pts[1] - pts[0]
            if d[1] < -1e-6:  # first jump goes up the image: extend straight down to the bottom row
                t = (bottom - pts[0][1]) / -d[1]
                if t > 0.05:
                    t = min(t, 3.0)  # do not extrapolate further than 3 dash gaps
                    pts = np.vstack([pts[0] - t * d, pts])
        seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        s = np.concatenate([[0.0], np.cumsum(seg)])
        if s[-1] <= 0:
            return pts
        deg = min(2, len(pts) - 1)
        fx = np.polyfit(s, pts[:, 0], deg)
        fy = np.polyfit(s, pts[:, 1], deg)
        ss = np.linspace(0.0, s[-1], cfg.path_points)
        path = np.stack([np.polyval(fx, ss), np.polyval(fy, ss)], axis=1)
        path[:, 0] = np.clip(path[:, 0], 0, width - 1)
        path[:, 1] = np.clip(path[:, 1], 0, bottom)
        return path

    @staticmethod
    def _distance(a: np.ndarray, b: np.ndarray) -> float:
        """How far apart two paths are (px): mean distance from each point of one path to the nearest point
        of the other, in the better direction. A path that only got longer or shorter along the same line
        scores ~0; a path on another feature (kerb, other piece of track) scores high."""
        d = np.hypot(a[:, None, 0] - b[None, :, 0], a[:, None, 1] - b[None, :, 1])
        return float(min(d.min(axis=1).mean(), d.min(axis=0).mean()))

    def _plausible(self, path: np.ndarray) -> bool:
        """Temporal check: a sudden jump away from the line of the previous frame needs confirmation.

        Typical cause: the chain switched to another white feature (kerb, sign, a far piece of track).
        A jump seen ``jump_confirm`` frames in a row is accepted (the old line was the wrong one).
        """
        cfg = self.config
        if (
            cfg.jump_confirm <= 1
            or self._prev is None
            or self._lost_frames > cfg.memory_frames  # the old line is too old to judge the new one
            or self._distance(path, self._prev) <= cfg.jump_gate  # close to the previous line: fine
        ):
            self._jump, self._jump_frames = None, 0
            return True
        if self._jump is not None and self._distance(path, self._jump) <= cfg.jump_gate:
            self._jump_frames += 1
        else:
            self._jump_frames = 1
        self._jump = path
        if self._jump_frames >= cfg.jump_confirm:
            self._jump, self._jump_frames = None, 0
            return True
        return False

    def _smooth(self, path: np.ndarray) -> np.ndarray:
        cfg = self.config
        prev = self._prev
        if prev is None or self._lost_frames > 0 or prev.shape != path.shape:
            return path
        if float(np.mean(np.hypot(*(path - prev).T))) > cfg.smoothing_gate:
            return path  # a real jump (new dash chain): do not drag the old line along
        return cfg.smoothing * path + (1.0 - cfg.smoothing) * prev

    def _lost(self, polarity: str) -> LaneEstimate:
        self._lost_frames += 1
        edges = self._edges if self.config.edge_detection and self._edges else ((), ())
        return LaneEstimate(False, (), 0.0, (), polarity, *edges)
