"""Builds a simulator track (mat, road mask, checkpoints, start) from a photo of a drawn track.
The photo: dark or blue lines on a white sheet, a dashed line in the middle of the road. Run by hand (not used at run time):
python -m src.world.sim.tools.build_track PHOTO NAME [SHEET_WIDTH_CM] [DEBUG_IMAGE]   (writes src/world/sim/assets/NAME/)"""

from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

from ..params import SimParams
from ..track import ASSETS

ROAD_WIDTH_CM = 17.0  # the K6 road, MEASURED from the K6 road mask. The photos have no ruler, so every track gets this (ESTIMATE)
CHECKPOINT_SPACING_CM = 30.0  # K6 has 15 points on a lap of about 450 cm (ESTIMATE)
START_STRIP_ALONG_CM = 13.0  # K6: the checkered strip is 13 cm long along the road
START_STRIP_EXTRA_CM = 2.0  # and a little wider than the road
MIN_DASH_AREA_PX = 2  # the thinnest dashes of the blue track are only 2-7 px in area
FAINT_INK_DIFF = 60  # gray levels darker than the paper around: the faint line of track1 is 75-85 darker (MEASURED on its photo)
SEAL_STEPS = 4  # how many times the gap sealing may grow when the road leaks to the photo edge
CLOSE_FRACTION = 0.15  # closing kernel as a part of the road width: about 2.5 cm of 17 cm (ESTIMATE, a pen line is about 1 cm)
MAX_DASH_AREA_FRACTION = 0.0008  # a dash is a small piece of ink: below this part of the photo area (about 1400 px on 1125 x 1600)


def odd(n: float) -> int:
    n = int(round(n))
    return n if n % 2 else n + 1


def touches_edge(mask: np.ndarray) -> bool:
    return bool(np.concatenate([mask[0], mask[-1], mask[:, 0], mask[:, -1]]).any())


def find_region(ink: np.ndarray, kernel: np.ndarray, small: list[int], centres: np.ndarray) -> np.ndarray:
    """The white area (with the sealing margin given back) that most small pieces of ink (the dashes) are next to."""
    k = kernel.shape[0]
    _, free_lab = cv2.connectedComponents((1 - cv2.dilate(ink, kernel)).astype(np.uint8), connectivity=4)
    votes: dict[int, int] = {}
    for i in small:
        cx, cy = int(centres[i][0]), int(centres[i][1])
        for v in np.unique(free_lab[max(cy - k * 2, 0):cy + k * 2, max(cx - k * 2, 0):cx + k * 2]):
            if v > 0:
                votes[v] = votes.get(v, 0) + 1
    if not votes:
        raise ValueError("no dashes found in the photo: the road is found by its dashed middle line")
    return cv2.dilate((free_lab == max(votes, key=votes.get)).astype(np.uint8), kernel)


def make_ink(photo: np.ndarray, faint_diff: int | None) -> np.ndarray:
    """1 where the pen is. faint_diff=None: dark or blue ink only. A number: also anything that much darker than the paper around it."""
    h, w = photo.shape[:2]
    gray = cv2.cvtColor(photo, cv2.COLOR_BGR2GRAY)
    sat = cv2.cvtColor(photo, cv2.COLOR_BGR2HSV)[..., 1]
    ink = (gray < 140) | ((sat > 45) & (gray < 235))  # dark lines, or blue ink
    if faint_diff is not None:
        # The paper under a line: a big median, taken on a small copy to be fast. Lines are thinner than the window, so they vanish.
        small_gray = cv2.resize(gray, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)
        paper = cv2.resize(cv2.medianBlur(small_gray, 15), (w, h), interpolation=cv2.INTER_LINEAR)
        ink = ink | (paper.astype(np.int16) - gray > faint_diff)  # a pen that runs dry draws a light grey line (gray 143-151 on track1)
    return ink.astype(np.uint8)


def find_road(photo: np.ndarray) -> tuple[np.ndarray, list[tuple[float, float]]]:
    """Returns (road mask, dash centres in pixels). Road = the white area between the two lines, found as the white
    area that the dashes are in, after the small gaps in the hand-drawn lines are sealed."""
    try:
        return find_road_with(photo, None, repair=False)  # the normal way: a closed outline gives the same road as always
    except LeakError:
        # The road reached the photo edge. Maybe a faint line was missed: look for it. Whatever is left is repaired.
        # (The faint rule is only a fallback: always on, it changed the dash order of road2 and broke the build.)
        return find_road_with(photo, FAINT_INK_DIFF, repair=True)


class LeakError(ValueError):
    pass


def find_road_with(photo: np.ndarray, faint_diff: int | None, repair: bool) -> tuple[np.ndarray, list[tuple[float, float]]]:
    h, w = photo.shape[:2]
    ink = make_ink(photo, faint_diff)
    n, ink_lab, stats, centres = cv2.connectedComponentsWithStats(ink, connectivity=8)
    small = [i for i in range(1, n) if MIN_DASH_AREA_PX <= stats[i, 4] < MAX_DASH_AREA_FRACTION * h * w]
    # Seal the gaps in the hand-drawn lines with a dilation of size k; the road is the white area the dashes are in.
    k = odd(max(9, 0.0095 * max(h, w)))
    kernel = np.ones((k, k), np.uint8)
    road_region = find_region(ink, kernel, small, centres)
    if touches_edge(road_region) and not repair:
        raise LeakError("the road reaches the border of the photo")
    if touches_edge(road_region):
        # The outer line has a gap bigger than k, so the white margin of the sheet leaked into the road.
        # 1) Seal harder: with big gaps closed, the margin is the only area at the photo edge. Cut it off (a bigger seal also
        #    cuts the road at the dashes, so it is used only to find the margin, never as the road).
        for step in range(2, SEAL_STEPS + 1):
            big = np.ones((odd(k * step), odd(k * step)), np.uint8)
            _, lab = cv2.connectedComponents((1 - cv2.dilate(ink, big)).astype(np.uint8), connectivity=4)
            edge_labels = np.unique(np.concatenate([lab[0], lab[-1], lab[:, 0], lab[:, -1]]))
            margin = cv2.dilate(np.isin(lab, edge_labels[edge_labels > 0]).astype(np.uint8), big)  # give back the sealing margin
            cut = road_region & (1 - margin)
            if cut.sum() >= 0.5 * road_region.sum():  # else half the road is gone: the margin still joins the road, seal harder
                road_region = cut
                break
        # 2) A thin margin (the outer line is close to the photo edge) is too narrow for the seal to see. The road is never this
        #    close to the edge: drop a band along the edge, then drop everything thinner than 2 kernels (about 2 cm).
        band = 3 * k
        road_region[:band], road_region[-band:], road_region[:, :band], road_region[:, -band:] = 0, 0, 0, 0
        road_region = cv2.morphologyEx(road_region, cv2.MORPH_OPEN,
                                       cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1)))
        if not road_region.any():
            raise ValueError("the road reaches the border of the photo: the outer line has a gap that cannot be sealed")

    # A dash is a small piece of ink in the middle of the road. Pieces of the outline are small too, but at the edge.
    filled = road_region.copy()
    holes_n, holes_lab, holes_st, _ = cv2.connectedComponentsWithStats(1 - road_region, connectivity=4)
    for i in range(1, holes_n):
        if holes_st[i, 4] < 0.002 * h * w:  # small holes (the dashes) are road; the big one (the inside of the loop) is not
            filled[holes_lab == i] = 1
    half = road_half_width(filled)
    dist = cv2.distanceTransform(filled, cv2.DIST_L2, 5)
    dash_ids = [i for i in small if dist[int(centres[i][1]), int(centres[i][0])] >= 0.5 * half]
    if not dash_ids:
        raise ValueError("no dash is inside the road: the outer line is probably missing or open at the border of the photo")
    dash_mask = np.isin(ink_lab, dash_ids)
    road = (filled > 0) & ~((ink > 0) & ~dash_mask)  # the lines stay as barriers, the dashes are road
    # A pen line drawn across the road (road1 has a blue start line) is ink too and would cut a slit in the road.
    # Closing fills a thin line that has road on both sides. The outer lines have no road on their far side, so they stay.
    c = odd(max(5, CLOSE_FRACTION * 2 * half))
    closed = cv2.morphologyEx(road.astype(np.uint8), cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (c, c)))
    return closed, [(float(centres[i][0]), float(centres[i][1])) for i in dash_ids]


def road_half_width(road: np.ndarray) -> float:
    """Half the road width in pixels: the median of the ridge (middle line) of the distance map."""
    dist = cv2.distanceTransform(road.astype(np.uint8), cv2.DIST_L2, 5)
    ridge = (dist == cv2.dilate(dist, np.ones((9, 9), np.uint8))) & (dist > 0.1 * dist.max())
    return float(np.median(dist[ridge]))


def on_road_between(road: np.ndarray, a: np.ndarray, b: np.ndarray) -> bool:
    """True if the straight line from a to b stays on the road (not across a wall to the next part of the road)."""
    t = np.linspace(0, 1, max(2, int(np.linalg.norm(b - a) / 3)))
    xs, ys = (a[0] + (b[0] - a[0]) * t).astype(int), (a[1] + (b[1] - a[1]) * t).astype(int)
    return bool(road[ys, xs].mean() >= 0.9)


def order_loop(points: list[tuple[float, float]], road: np.ndarray | None = None) -> list[tuple[float, float]]:
    """Dash centres in the order of one lap, counter-clockwise on the picture (like K6). Follows the nearest dash that
    keeps the direction, so a neighbouring part of the road (a few road widths away) is not taken by mistake."""
    pts = np.array(points)
    n = len(pts)
    dist = np.linalg.norm(pts[:, None] - pts[None], axis=2)
    np.fill_diagonal(dist, np.inf)
    nn = float(np.median(dist.min(axis=1)))  # the usual distance between two dashes
    max_gap = 3 * nn  # normal step
    far_gap = 12 * nn if road is not None else max_gap  # dashes next to a thick line can be missing: jump over them, on the road only
    order, seen = [0], {0}
    heading = None
    while True:
        cur = order[-1]
        best, best_cost = None, math.inf
        for j in np.flatnonzero(dist[cur] <= far_gap):
            if j in seen:
                continue
            step = pts[j] - pts[cur]
            if dist[cur, j] > max_gap and not on_road_between(road, pts[cur], pts[j]):
                continue  # a jump over missing dashes must stay on the road
            cost = dist[cur, j]
            if heading is not None:
                cos = float(step @ heading / (np.linalg.norm(step) * np.linalg.norm(heading)))
                if cos < 0.2 or (dist[cur, j] > max_gap and cos < 0.5):
                    continue  # no turning back; across a gap the line must go on almost straight
                cost *= 1 + 2 * (1 - cos)
            if cost < best_cost:
                best, best_cost = int(j), cost
        if best is None:
            break
        heading = pts[best] - pts[cur]
        order.append(best)
        seen.add(best)
    if len(order) < 0.9 * n:
        raise ValueError(f"could not follow the dashed line: {len(order)} of {n} dashes in one loop")
    loop = pts[order]
    area = float(np.sum(loop[:, 0] * np.roll(loop[:, 1], -1) - np.roll(loop[:, 0], -1) * loop[:, 1]))
    if area > 0:  # y points down, so a positive area is clockwise on the picture: turn it round
        loop = loop[::-1]
    return [(float(x), float(y)) for x, y in loop]


def straight_start(loop: list[tuple[float, float]]) -> tuple[tuple[float, float], float]:
    """The middle of the longest straight part of the loop, and the direction of travel there (radians, 0 = +x)."""
    pts = np.array(loop)
    n = len(pts)
    seg = np.linalg.norm(np.roll(pts, -1, axis=0) - pts, axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg)])  # arc[i] = distance along the loop to point i
    total = float(arc[-1])
    straight = np.zeros(n, bool)
    for i in range(n):
        a, b = pts[i] - pts[i - 2], pts[(i + 2) % n] - pts[i]
        cos = float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b)))
        straight[i] = cos > math.cos(math.radians(8))  # the direction changes by less than 8 degrees
    if not straight.any():
        raise ValueError("no straight part found for the start")
    runs, i = [], 0
    while i < 2 * n:  # go round twice so that a run over the end of the list is found
        if straight[i % n]:
            j = i
            while j + 1 < i + n and straight[(j + 1) % n]:
                j += 1
            runs.append((i, j))
            i = j + 1
        else:
            i += 1
    def length(run):
        a, b = run
        return sum(seg[k % n] for k in range(a, b))
    best = max({(a % n, b - a): (a, b) for a, b in runs}.values(),
               key=lambda r: (round(length(r) / (0.05 * total)), float(np.mean([pts[k % n][1] for k in range(r[0], r[1] + 1)]))))
    # the middle point of the run, by distance along it
    a, b = best
    half = length(best) / 2
    run_len = 0.0
    for k in range(a, b):
        if run_len + seg[k % n] >= half:
            t = (half - run_len) / seg[k % n]
            p0, p1 = pts[k % n], pts[(k + 1) % n]
            pos = p0 + (p1 - p0) * t
            return (float(pos[0]), float(pos[1])), math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        run_len += seg[k % n]
    raise AssertionError("unreachable: the middle is inside the run")


def resample(loop_cm: list[tuple[float, float]], start_cm: tuple[float, float], spacing_cm: float) -> list[tuple[float, float]]:
    """Checkpoints: equal steps along the closed loop, the first half a step after the start (so none is on the start)."""
    pts = np.array(loop_cm)
    closed = np.vstack([pts, pts[:1]])
    seg = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(arc[-1])
    start_arc = float(arc[int(np.argmin(np.linalg.norm(pts - start_cm, axis=1)))])
    count = max(12, round(total / spacing_cm))
    out = []
    for i in range(count):
        s = (start_arc + (i + 0.5) * total / count) % total
        k = int(np.searchsorted(arc, s, side="right")) - 1
        t = (s - arc[k]) / seg[k]
        p = closed[k] + (closed[k + 1] - closed[k]) * t
        out.append((float(p[0]), float(p[1])))
    return out


def build_track(photo_path: Path, name: str, assets_root: Path = ASSETS, road_width_cm: float = ROAD_WIDTH_CM,
                sheet_width_cm: float | None = None) -> dict:
    """Writes assets_root/name/{mat.jpg, road_mask.png, route_checkpoints.csv, track.json}. Returns what it found (pixels).
    Scale: if the width of the sheet is known (sheet_width_cm, the photo must show the whole sheet) it is used; if not,
    the road is set to road_width_cm (the K6 road). Both are ESTIMATE unless somebody measured the sheet with a ruler."""
    photo = cv2.imread(str(photo_path))
    if photo is None:
        raise FileNotFoundError(f"cannot read the photo {photo_path}")
    px_per_cm = SimParams().px_per_cm
    road, dashes = find_road(photo)
    half_road_px = road_half_width(road)
    if sheet_width_cm is not None:
        cm_per_px = sheet_width_cm / photo.shape[1]
    else:
        cm_per_px = road_width_cm / (2 * half_road_px)  # the road is set to road_width_cm wide: this gives the size of the sheet
    road_cm = 2 * half_road_px * cm_per_px  # the road width on this sheet
    loop = order_loop(dashes, road)
    start_px, heading = straight_start(loop)
    start_cm = (start_px[0] * cm_per_px, start_px[1] * cm_per_px)
    checkpoints = resample([(x * cm_per_px, y * cm_per_px) for x, y in loop], start_cm, CHECKPOINT_SPACING_CM)

    # Start strip: short along the road, a little wider than the road across it (axis-aligned, like the K6 strip).
    along, across = START_STRIP_ALONG_CM / 2, road_cm / 2 + START_STRIP_EXTRA_CM / 2
    horizontal = abs(math.cos(heading)) > math.sqrt(0.5)
    dx, dy = (along, across) if horizontal else (across, along)
    strip = [start_cm[0] - dx, start_cm[0] + dx, start_cm[1] - dy, start_cm[1] + dy]

    size = (round(photo.shape[1] * cm_per_px * px_per_cm), round(photo.shape[0] * cm_per_px * px_per_cm))
    folder = assets_root / name
    folder.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(folder / "mat.jpg"), cv2.resize(photo, size, interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 90])
    cv2.imwrite(str(folder / "road_mask.png"), cv2.resize(road, size, interpolation=cv2.INTER_NEAREST))
    with open(folder / "route_checkpoints.csv", "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["x_cm", "y_cm"])
        out.writerows((round(x, 1), round(y, 1)) for x, y in checkpoints)
    (folder / "track.json").write_text(json.dumps({
        "start_pose": [round(start_cm[0], 1), round(start_cm[1], 1), round(heading, 3)],
        "start_strip_cm": [round(v, 1) for v in strip],
        "cm_per_photo_px": round(cm_per_px, 4),
        "road_width_cm": round(road_cm, 1),
        "note": "sizes are ESTIMATE: from the K6 road width or from a sheet width measured by hand, not with a ruler",
    }, indent=1))
    return {"road": road, "dashes": dashes, "loop_px": loop, "start_px": start_px, "heading": heading,
            "checkpoints_px": [(x / cm_per_px, y / cm_per_px) for x, y in checkpoints], "cm_per_px": cm_per_px, "road_cm": road_cm}


def draw_debug(photo: np.ndarray, found: dict) -> np.ndarray:
    """A picture to check by eye: road in green, numbered checkpoints, the start with an arrow in the travel direction."""
    img = photo.copy()
    img[found["road"] > 0] = (0.65 * img[found["road"] > 0] + 0.35 * np.array([0, 200, 0])).astype(np.uint8)
    for i, (x, y) in enumerate(found["checkpoints_px"], 1):
        cv2.circle(img, (int(x), int(y)), 9, (0, 0, 255), 2)
        cv2.putText(img, str(i), (int(x) + 10, int(y) - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2)
    sx, sy = found["start_px"]
    tip = (int(sx + 70 * math.cos(found["heading"])), int(sy + 70 * math.sin(found["heading"])))
    cv2.arrowedLine(img, (int(sx), int(sy)), tip, (0, 0, 255), 5, tipLength=0.35)
    cv2.putText(img, "START", (int(sx) + 12, int(sy) + 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
    return img


if __name__ == "__main__":
    photo_file, track_name = Path(sys.argv[1]), sys.argv[2]
    rest = sys.argv[3:]
    width = float(rest.pop(0)) if rest and rest[0].replace(".", "", 1).isdigit() else None
    result = build_track(photo_file, track_name, sheet_width_cm=width)
    print(f"wrote {ASSETS / track_name}: road {result['road_cm']:.1f} cm wide, {len(result['checkpoints_px'])} checkpoints "
          f"({result['cm_per_px']:.4f} cm per photo pixel)")
    if rest:
        cv2.imwrite(rest[0], draw_debug(cv2.imread(str(photo_file)), result))
        print("debug picture:", rest[0])
