"""Trial detector: find the dashes by their colour distance from the sheet (CIE Lab, calibrated by itself), put them
on the floor in cm, and chain them with a beam search. Returns the same LaneEstimate as the current detector."""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from src.pilot.ground import CameraModel
from src.pilot.lane_detector import LaneEstimate, _to_ground_many


@dataclass(frozen=True)
class LabConfig:
    """Numbers in cm are on the floor. Dash sizes: MEASURED on track1 race videos, 2026-12-23 (24 straight frames)."""

    work_width: int = 424
    dash_length_cm: float = 2.0
    dash_width_cm: float = 0.64
    spacing_cm: float = 4.07  # centre to centre along the line; re-measured by the calibration
    size_tolerance: float = 0.6  # a dash may be this much smaller or larger (ESTIMATE)
    max_range_cm: float = 45.0  # farther than this one pixel is over 3 cm (ESTIMATE)
    contrast: float = 25.0  # Lab units from the sheet, used until the dash colour is known (ESTIMATE)
    calibration_frames: int = 10
    min_new_chain: int = 3  # a line we were not following needs this many dashes (a shoe or a lamp is not a line)
    seed_spacings: float = 3.5  # a chain starts this close to the car (the floor nearer than ~5 cm is not seen)
    beam_width: int = 8
    max_dashes: int = 10
    # A dash-sized blob that belongs to a long line at a weaker threshold is a piece of a blurred road border.
    weak_ratio: float = 0.25  # part of the way from the sheet to the dash colour (ESTIMATE, replay of car run 2026-12-26 back3)
    border_range_cm: float = 20.0  # checked only this close: far dashes run together in the picture (ESTIMATE)
    border_margin_cm: float = 1.5  # longer than the largest dash by more than this = a line (ESTIMATE)
    memory_frames: int = 8  # lost frames for which the old line still guides the search


Node = tuple[float, float]  # (forward_cm, right_cm) from the camera


def _distance_to_line(p: Node, line: list[Node]) -> float:
    best = math.dist(p, line[0])
    for (ax, ay), (bx, by) in zip(line, line[1:]):
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / max(dx * dx + dy * dy, 1e-9)))
        best = min(best, math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy))
    return best


def beam_search(nodes: list[Node], spacing: float, prev: list[Node] | None, config: LabConfig) -> list[int]:
    """Indices of the best chain of dashes, near to far. Each dash is worth 2; uneven steps, a changing turn,
    a missing dash and moving away from the previous line cost points."""
    def off_prev(p: Node) -> float:
        return 0.5 * _distance_to_line(p, prev) / spacing if prev else 0.0

    beams = []  # (score, chain, heading of the last step, turn of the last step)
    for i, (f, r) in enumerate(nodes):
        if math.hypot(f, r) > config.seed_spacings * spacing:
            continue
        cost = 0.5 * abs(r) / spacing + 0.5 * max(0.0, f - 2 * spacing) / spacing + off_prev((f, r))
        beams.append((2.0 - cost, [i], 0.0, 0.0))
    beams = sorted(beams, key=lambda b: -b[0])[: config.beam_width]
    best = max(beams, key=lambda b: b[0], default=(0.0, [], 0.0, 0.0))
    for _ in range(config.max_dashes - 1):
        grown = []
        for score, chain, heading, turn in beams:
            f0, r0 = nodes[chain[-1]]
            for j, (f, r) in enumerate(nodes):
                if j in chain:
                    continue
                step = math.hypot(f - f0, r - r0)
                if not 0.5 * spacing <= step <= 2.5 * spacing:
                    continue
                angle = math.atan2(r - r0, f - f0)
                new_turn = math.remainder(angle - heading, 2 * math.pi)
                if len(chain) == 1:
                    if abs(angle) > math.radians(75):  # the first step goes forward, not sideways or back
                        continue
                    new_turn = 0.0
                elif abs(new_turn) > math.radians(50):
                    continue
                cost = abs(step / spacing - 1.0) if step <= 1.7 * spacing else abs(step / spacing - 2.0) + 1.0
                # The CHANGE of the turn is penalised, not the turn: a bend of constant radius costs nothing.
                # 40 deg: the tight U-turn bends 30-36 deg per dash (ESTIMATE); at 25 a straight piece of the border won.
                cost += (math.remainder(new_turn - turn, 2 * math.pi) / math.radians(40)) ** 2 if len(chain) > 1 else 0.0
                cost += off_prev((f, r))
                grown.append((score + 2.0 - cost, chain + [j], angle, new_turn))
        if not grown:
            break
        beams = sorted(grown, key=lambda b: -b[0])[: config.beam_width]
        top = beams[0]
        if (top[0], len(top[1])) > (best[0], len(best[1])):
            best = top
    return best[1]


class LabDetector:
    """Call detect() once per frame, reset() between runs. `chain_ground` = the line, `dashes_ground` = all candidates."""

    def __init__(self, config: LabConfig | None = None, camera: CameraModel | None = None) -> None:
        self.config = config or LabConfig()
        self.camera = camera or CameraModel()
        self.reset()

    def reset(self) -> None:
        self.calibrated = False
        self.spacing_cm = self.config.spacing_cm
        self.chain_ground: list[Node] = []
        self.dashes_ground: list[Node] = []
        self._ink: np.ndarray | None = None  # dash colour minus sheet colour, in Lab
        self._ink_samples: list[np.ndarray] = []
        self._steps: list[float] = []
        self._prev: list[Node] | None = None
        self._lost = 0

    def detect(self, image: np.ndarray) -> LaneEstimate:
        cfg, cam = self.config, self.camera
        h0, w0 = image.shape[:2]
        w, h = cfg.work_width, max(1, round(h0 * cfg.work_width / w0))
        small = cv2.resize(image, (w, h), interpolation=cv2.INTER_AREA)
        far = cam.to_pixel(cfg.max_range_cm, 0.0, w, h)
        top = 0 if far is None else max(0, min(h - 1, int(far[1])))
        lab = cv2.cvtColor(small[top:], cv2.COLOR_BGR2LAB)
        rows = lab.shape[0]
        # The sheet colour around each pixel: a large median of a 4x smaller picture (fast; shadows and tint cancel).
        tiny = cv2.resize(lab, (max(1, w // 4), max(1, rows // 4)), interpolation=cv2.INTER_AREA)
        sheet = cv2.resize(cv2.medianBlur(tiny, 13), (w, rows), interpolation=cv2.INTER_LINEAR)
        diff = lab.astype(np.float32) - sheet.astype(np.float32)
        weak = None
        if self._ink is None:
            mask = (diff ** 2).sum(axis=2) > cfg.contrast ** 2
        else:  # how far the pixel goes from the sheet towards the dash colour: more than half way
            towards, full = diff @ self._ink, float(self._ink @ self._ink)
            mask = towards > 0.5 * full
            weak = cv2.connectedComponents((towards > cfg.weak_ratio * full).astype(np.uint8), connectivity=8)[1]
        nodes, pixels, labels, ids = self._blobs(mask.astype(np.uint8), weak, top, w, h)
        self.dashes_ground = nodes

        prev = self._prev if self._lost <= cfg.memory_frames else None
        chain = beam_search(nodes, self.spacing_cm, prev, cfg)
        followed = prev is not None and all(_distance_to_line(nodes[i], prev) < 0.75 * self.spacing_cm for i in chain)
        # A chain far from the line we follow (a neighbouring leg) waits until the old line is forgotten.
        far = prev is not None and chain and min(_distance_to_line(nodes[i], prev) for i in chain) > 1.5 * self.spacing_cm
        if far or (len(chain) < cfg.min_new_chain and not (followed and len(chain) == 2)):
            self._lost += 1
            self.chain_ground = []
            return LaneEstimate(False, polarity="lab")

        self.chain_ground = [nodes[i] for i in chain]
        self._prev, self._lost = self.chain_ground, 0
        if not self.calibrated and len(chain) >= cfg.min_new_chain:
            self._calibrate(diff, labels, [ids[i] for i in chain])
        scale = w0 / w
        dashes = tuple((int(round(pixels[i][0] * scale)), int(round(pixels[i][1] * scale))) for i in chain)
        return LaneEstimate(True, self._path(w0, h0), min(1.0, len(chain) / 5.0), dashes, "lab")

    def _blobs(self, mask: np.ndarray, weak: np.ndarray | None, top: int, w: int, h: int):
        """Dash-sized blobs: floor positions, image positions, the label image and each blob's label."""
        cfg, cam = self.config, self.camera
        count, labels, stats, centres = cv2.connectedComponentsWithStats(mask, connectivity=8)
        fx = (w / 2.0) / math.tan(math.radians(cam.fov_deg) / 2.0)
        low, high = 1.0 - cfg.size_tolerance, 1.0 + cfg.size_tolerance
        nodes, pixels, ids = [], [], []
        for k in range(1, count):
            x, y, bw, bh, area = stats[k]
            if area < 3 or area > 0.02 * w * h:
                continue
            centre = cam.to_ground(float(centres[k][0]), float(centres[k][1]) + top, w, h)
            if centre is None or centre[0] > cfg.max_range_cm:
                continue
            blob = (labels[y:y + bh, x:x + bw] == k).astype(np.uint8)
            contours, _ = cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE, offset=(int(x), int(y) + top))
            pts = max(contours, key=len)[:, 0].astype(float)
            floor = _to_ground_many(cam, pts[:, 0], pts[:, 1], w, h)
            if floor is None:
                continue
            (_, _), (a, b), _ = cv2.minAreaRect(floor.astype(np.float32))
            length, width = max(a, b), min(a, b)
            pixel_cm = centre[0] ** 2 / (cam.height_cm * fx)  # floor length of one pixel row at this distance
            cut = x == 0 or x + bw == w or y + bh == mask.shape[0]  # cut by the picture edge: only a part is seen
            if length > cfg.dash_length_cm * high + pixel_cm or width > cfg.dash_width_cm * high + pixel_cm:
                continue
            if not cut and (length < cfg.dash_length_cm * low - pixel_cm or width < cfg.dash_width_cm * low - pixel_cm):
                continue
            if (weak is not None and math.hypot(*centre) < cfg.border_range_cm
                    and self._part_of_a_line(weak, labels == k, top, w, h, pixel_cm)):
                continue
            nodes.append(centre)
            pixels.append((float(centres[k][0]), float(centres[k][1]) + top))
            ids.append(k)
        return nodes, pixels, labels, ids

    def _part_of_a_line(self, weak: np.ndarray, blob: np.ndarray, top: int, w: int, h: int, pixel_cm: float) -> bool:
        """True when the weak-threshold component that holds this blob is too long on the floor to be a dash."""
        cfg = self.config
        under = weak[blob]
        under = under[under > 0]
        if not len(under):
            return False
        component = (weak == np.bincount(under).argmax()).astype(np.uint8)
        contours, _ = cv2.findContours(component, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE, offset=(0, top))
        pts = max(contours, key=len)[:, 0].astype(float)
        floor = _to_ground_many(self.camera, pts[:, 0], pts[:, 1], w, h)
        if floor is None:  # it reaches the horizon: longer than any dash
            return True
        (_, _), (a, b), _ = cv2.minAreaRect(floor.astype(np.float32))
        return max(a, b) > cfg.dash_length_cm * (1.0 + cfg.size_tolerance) + pixel_cm + cfg.border_margin_cm

    def _calibrate(self, diff: np.ndarray, labels: np.ndarray, chain_ids: list[int]) -> None:
        self._ink_samples.append(np.median(diff[np.isin(labels, chain_ids)], axis=0))
        self._steps += [math.dist(a, b) for a, b in zip(self.chain_ground, self.chain_ground[1:])]
        if len(self._ink_samples) >= self.config.calibration_frames:
            self._ink = np.median(self._ink_samples, axis=0).astype(np.float32)
            self.spacing_cm = float(np.clip(np.median(self._steps), 2.5, 8.0))  # cm, sane range for a dashed line
            self.calibrated = True

    def _path(self, width: int, height: int) -> tuple[tuple[int, int], ...]:
        """The chain as image points every 1.5 cm, near to far, extended back towards the car."""
        line = list(self.chain_ground)
        (f0, r0), (f1, r1) = line[0], line[1]
        if f0 > 6.0 and f1 > f0:  # continue the first step back to 6 cm ahead, where the picture ends
            line.insert(0, (6.0, r0 - (r1 - r0) * (f0 - 6.0) / (f1 - f0)))
        dense = [line[0]]
        for (af, ar), (bf, br) in zip(line, line[1:]):
            n = max(1, math.ceil(math.hypot(bf - af, br - ar) / 1.5))
            dense += [(af + (bf - af) * i / n, ar + (br - ar) * i / n) for i in range(1, n + 1)]
        out = []
        for f, r in dense:
            p = self.camera.to_pixel(f, r, width, height)
            if p is not None and 0 <= p[0] < width and 0 <= p[1] < height:
                out.append((int(round(p[0])), int(round(p[1]))))
        return tuple(out)
