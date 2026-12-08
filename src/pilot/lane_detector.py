"""Detect the dashed middle line of the track in one FPV image (D1, D2).

Classical OpenCV, no machine learning (KISS):

1. Downscale the frame to ``work_width`` pixels (speed, D8) and keep the lower band only
   (region of interest): the upper part shows the room, people and furniture.
2. Morphological black-hat (dark lines on a light track) or top-hat (light lines on a dark
   track) with a kernel wider than a line: this keeps thin lines and small dashes and removes
   large dark/bright areas such as the floor next to the track (contrast not colour).
3. Connected components: dashes are small compact blobs; the solid borders are long, thin
   components and are rejected by size. A dash lies on grey track: blobs that are coloured or
   have coloured neighbours (red/white or yellow kerbs in bends) are rejected too.
4. Chain the dashes: start from the dash nearest to the previous line (or to the image centre
   on the first frame) and repeatedly jump to the next dash ahead, with limited turning.
5. Fit a smooth curve through the chained dashes (quadratic in arc length, so it works for
   steep and for almost horizontal curves), extend it to the bottom of the image, smooth it
   over time.

All tunable numbers live in :class:`LaneDetectorConfig` with documented defaults, so a new
track can be handled by changing the configuration, not the code (R6, D3).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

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
    auto_switch_frames: int = 15  # auto: frames in a row voting for the other polarity before switching
    line_kernel: int = 25  # black-hat / top-hat kernel side (px); must be wider than the widest dash
    min_contrast: int = 25  # minimum black-hat response (0-255) to count as a line pixel

    # --- dash selection ---
    dash_min_area: int = 5  # px; smaller blobs are noise
    dash_max_area: int = 1500  # px; larger blobs are borders, shadows or objects
    dash_max_width: int = 80  # px; bounding-box limits: the solid borders are much longer
    dash_max_height: int = 45  # px
    dash_max_aspect: float = 8.0  # long/short side of the box; thin slivers are pieces of a border
    track_margin: int = 4  # px; ring around a dash that must be "track" (light for dark lines)
    min_track_ring: float = 0.6  # fraction of that ring that must be track (rejects clutter off the track)
    colour_chroma: int = 60  # a pixel is "coloured" if max(B,G,R) - min(B,G,R) >= this (0 = colour test off).
    #                          The track and its dashes are grey/white/black (chroma < ~30 on the real videos);
    #                          kerbs are strongly coloured (red part of a red/white kerb: chroma > 100).
    colour_margin: int = 6  # px; ring around a blob used for the colour test (wider than track_margin: the red
    #                         blocks of a kerb sit at the ends of the white blocks, often at the box corners)
    max_colour_ring: float = 0.05  # a blob whose box + ring is more than this fraction coloured is a kerb block
    #                                (white block of a red/white kerb, yellow block), not a dash. Dashes measure
    #                                0.00 on the real videos and in the simulator; kerb blocks 0.04-0.4.

    # --- chaining the dashes ---
    seed_max_distance: int = 70  # px; first dash must be this close to the previous line (if any)
    fresh_seeds: int = 4  # also try this many seeds near the bottom centre; keep the longest chain
    keep_tracked_chain: int = 3  # a chain started near the previous line is kept if it has this many dashes
    switch_margin: float = 2.0  # ...unless a fresh chain scores this much better (see far_penalty)
    far_penalty: float = 8.0  # chain score = dashes - far_penalty * (gap between chain and car / ROI height):
    #                           the line near the car matters, not another piece of track further away
    max_step: int = 95  # px; maximum distance between two consecutive dashes
    max_step_growth: float = 1.6  # a gap may be at most this times the previous gap (perspective: far
    #                               dashes are closer together, so long jumps far away are wrong)
    min_step_limit: int = 20  # px; ...but a gap of this size is always allowed
    max_turn_deg: float = 50.0  # maximum change of direction between two consecutive jumps
    first_turn_deg: float = 80.0  # allowed angle from "straight up" for the first jump (no history)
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


@dataclass(frozen=True)
class LaneEstimate:
    """Result of the detection for one frame (coordinates in the ORIGINAL image)."""

    found: bool
    points: tuple[Point, ...] = ()  # yellow path, from the bottom of the image forward; empty if lost
    confidence: float = 0.0  # 0.0 (lost) .. 1.0 (several dashes chained)
    dashes: tuple[Point, ...] = ()  # centres of the chained dashes (debug / tests)
    polarity: str = ""  # polarity actually used for this frame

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
    x: float
    y: float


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
        self._auto_polarity: str | None = None  # polarity chosen in "auto" mode (kept between frames)
        self._other_votes = 0  # frames in a row voting for the other polarity
        self.last_mask: np.ndarray | None = None  # line mask of the last frame (debug only)
        self.reset()

    def reset(self) -> None:
        """Forget previous frames (call before each run)."""
        self._prev = None
        self._lost_frames = 0
        self._jump = None
        self._jump_frames = 0
        self._auto_polarity = None
        self._other_votes = 0
        self.last_mask = None

    # ------------------------------------------------------------------ main entry point
    def detect(self, image: np.ndarray) -> LaneEstimate:
        """Find the dashed middle line in a BGR image. Never modifies ``image``."""
        cfg = self.config
        h0, w0 = image.shape[:2]
        scale = cfg.work_width / w0
        small = cv2.resize(image, (cfg.work_width, max(1, round(h0 * scale))), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY) if small.ndim == 3 else small
        h = gray.shape[0]
        y0, y1 = int(cfg.roi_top * h), int(cfg.roi_bottom * h)
        self._roi_top_px = y0
        roi = gray[y0:y1]

        polarity = self._polarity(roi)
        mask = self._line_mask(roi, polarity)
        self.last_mask = mask
        track = self._track_mask(roi, polarity)
        colour = self._colour_mask(small[y0:y1]) if small.ndim == 3 else None
        blobs = self._dash_blobs(mask, y0, track, colour)

        chain = self._chain(blobs, bottom=y1 - 1)
        if len(chain) < cfg.min_dashes:
            return self._lost(polarity)

        path = self._fit_path(chain, bottom=y1 - 1, width=gray.shape[1])
        if not self._plausible(path):
            return self._lost(polarity)
        path = self._smooth(path)
        self._prev = path
        self._lost_frames = 0

        inv = 1.0 / scale
        points = tuple((int(round(x * inv)), int(round(y * inv))) for x, y in path)
        dashes = tuple((int(round(b.x * inv)), int(round(b.y * inv))) for b in chain)
        confidence = min(1.0, len(chain) / cfg.full_confidence_dashes)
        return LaneEstimate(True, points, confidence, dashes, polarity)

    # ------------------------------------------------------------------ steps
    def _polarity(self, roi: np.ndarray) -> str:
        """Polarity to use; in auto mode a single odd frame (car facing the floor) does not flip it."""
        if self.config.polarity != "auto":
            return self.config.polarity
        vote = self._polarity_vote(roi)
        if self._auto_polarity is None:
            self._auto_polarity = vote
        if vote == self._auto_polarity:
            self._other_votes = 0
        else:
            self._other_votes += 1
            if self._other_votes >= self.config.auto_switch_frames:
                self._auto_polarity, self._other_votes = vote, 0
        return self._auto_polarity

    def _polarity_vote(self, roi: np.ndarray) -> str:
        # Just in front of the car the image is mostly track. Split that band into a dark and a light
        # class (Otsu, relative to the image, no fixed brightness): the larger class is the track.
        band = roi[int(roi.shape[0] * (1.0 - self.config.auto_band)) :]
        if band.size == 0:
            return "dark_on_light"
        _, light = cv2.threshold(band, 0, 1, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        return "dark_on_light" if float(light.mean()) >= 0.5 else "light_on_dark"

    def _line_mask(self, roi: np.ndarray, polarity: str) -> np.ndarray:
        op = cv2.MORPH_BLACKHAT if polarity == "dark_on_light" else cv2.MORPH_TOPHAT
        response = cv2.morphologyEx(roi, op, self._kernel)
        otsu, _ = cv2.threshold(response, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        level = max(float(otsu), float(self.config.min_contrast))
        return (response > level).astype(np.uint8) * 255

    @staticmethod
    def _track_mask(roi: np.ndarray, polarity: str) -> np.ndarray:
        """1 where the pixel looks like the track surface (the side opposite to the lines)."""
        mode = cv2.THRESH_BINARY if polarity == "dark_on_light" else cv2.THRESH_BINARY_INV
        _, track = cv2.threshold(roi, 0, 1, mode + cv2.THRESH_OTSU)
        return track

    def _colour_mask(self, band: np.ndarray) -> np.ndarray | None:
        """1 where the pixel is strongly coloured (e.g. the red part of a kerb); None if the test is off."""
        if self.config.colour_chroma <= 0:
            return None
        b, g, r = cv2.split(band)
        chroma = cv2.subtract(cv2.max(cv2.max(b, g), r), cv2.min(cv2.min(b, g), r))
        return (chroma >= self.config.colour_chroma).astype(np.uint8)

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
    ) -> list[_Blob]:
        cfg = self.config
        n, _, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
        integral = cv2.integral(track) if track is not None else None
        colour_integral = cv2.integral(colour) if colour is not None else None
        m = cfg.track_margin
        blobs = []
        for i in range(1, n):
            _, top, w, h, area = stats[i]
            if not cfg.dash_min_area <= area <= cfg.dash_max_area:
                continue
            if w > cfg.dash_max_width or h > cfg.dash_max_height:
                continue
            if max(w, h) > cfg.dash_max_aspect * min(w, h):
                continue
            if top == 0:  # touches the top of the region: background clutter, not a dash on the track
                continue
            box = (int(stats[i][0]), int(top), int(w), int(h))
            if integral is not None:
                # A dash lies ON the track: the ring around its box must be mostly track surface.
                frac = self._ring_fraction(integral, box, m)
                if frac is not None and frac < cfg.min_track_ring:
                    continue
            if colour_integral is not None:
                # A dash and the track around it are grey/white/black. A kerb block is coloured itself
                # (yellow) or has coloured neighbours (the red blocks of a red/white kerb).
                frac = self._ring_fraction(colour_integral, box, cfg.colour_margin, with_inside=True)
                if frac is not None and frac > cfg.max_colour_ring:
                    continue
            cx, cy = centroids[i]
            blobs.append(_Blob(float(cx), float(cy) + y_offset))
        return blobs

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

        roi_height = max(1.0, bottom - self._roi_top_px)

        def score(chain: list[_Blob]) -> float:
            if len(chain) < cfg.min_dashes:
                return -math.inf
            lowest = max(b.y for b in chain)
            return len(chain) - cfg.far_penalty * (bottom - lowest) / roi_height

        # Fresh start: seeds close to the bottom centre of the image; keep the best-scoring chain.
        cx = cfg.work_width / 2
        seeds = sorted(blobs, key=lambda b: abs(b.x - cx) + 0.5 * (bottom - b.y))[: cfg.fresh_seeds]
        fresh: list[_Blob] = []
        for seed in seeds:
            chain = self._grow_both_ways(seed, blobs)
            if score(chain) > score(fresh):
                fresh = chain

        # The tracked line wins unless a fresh chain is clearly better (avoids locking onto a wrong line).
        if len(tracked) >= cfg.keep_tracked_chain and score(tracked) + cfg.switch_margin >= score(fresh):
            return tracked
        if score(fresh) >= score(tracked):
            return fresh
        return tracked

    def _grow_both_ways(self, seed: _Blob, blobs: list[_Blob]) -> list[_Blob]:
        """Grow forward (up the image) from the seed, then backward towards the car; bottom first."""
        forward = self._grow(seed, blobs, None)
        if len(forward) >= 2:
            dx, dy = forward[0].x - forward[1].x, forward[0].y - forward[1].y
            norm = math.hypot(dx, dy)
            back_dir = (dx / norm, dy / norm)
        else:
            back_dir = (0.0, 1.0)
        taken = {id(b) for b in forward[1:]}
        backward = self._grow(seed, [b for b in blobs if id(b) not in taken], None, back_dir, False)
        return backward[:0:-1] + forward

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
        chain = [seed]
        used = {id(seed)}
        if direction is None:
            direction = self._initial_direction(seed, prev)
        max_turn = cfg.first_turn_deg if prev is None else cfg.max_turn_deg
        step_limit = float(cfg.max_step)
        while True:
            cur = chain[-1]
            best, best_cost = None, math.inf
            for b in blobs:
                if id(b) in used:
                    continue
                vx, vy = b.x - cur.x, b.y - cur.y
                dist = math.hypot(vx, vy)
                if dist == 0 or dist > step_limit:
                    continue
                cos = (vx * direction[0] + vy * direction[1]) / dist
                if cos < math.cos(math.radians(max_turn)):
                    continue
                # Prefer straight continuation; on the very first jump (no direction known yet) the
                # nearest dash wins.
                bend = 0.0 if len(chain) == 1 and prev is None else 2.0 * (1.0 - cos)
                cost = dist * (1.0 + bend)
                if cost < best_cost:
                    best, best_cost = b, cost
            if best is None:
                break
            dist = math.hypot(best.x - cur.x, best.y - cur.y)
            direction = ((best.x - cur.x) / dist, (best.y - cur.y) / dist)
            chain.append(best)
            used.add(id(best))
            max_turn = cfg.max_turn_deg
            if forward:
                step_limit = min(float(cfg.max_step), max(float(cfg.min_step_limit), cfg.max_step_growth * dist))
        return chain

    @staticmethod
    def _initial_direction(seed: _Blob, prev: np.ndarray | None) -> tuple[float, float]:
        """Direction to look for the next dash: along the previous path, else straight up."""
        if prev is not None and len(prev) >= 2:
            i = int(np.argmin(np.hypot(prev[:, 0] - seed.x, prev[:, 1] - seed.y)))
            j = min(i + 1, len(prev) - 1)
            i = j - 1
            dx, dy = prev[j] - prev[i]
            norm = math.hypot(dx, dy)
            if norm > 0:
                return (dx / norm, dy / norm)
        return (0.0, -1.0)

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
        return LaneEstimate(False, polarity=polarity)
