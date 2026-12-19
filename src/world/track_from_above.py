"""Reads a hand-held overhead phone video of the car on the track1 sheet and gives its path in cm on the sheet.
Parts: register a frame to the mat picture, find the car in it, run over a whole video and write a CSV. Usage: python -m src.world.track_from_above VIDEO [--out CSV] [--debug PNG] [--step N]"""

from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np

MAT_PATH = Path(__file__).parent / "sim" / "assets" / "track1" / "mat.jpg"
MAT_W, MAT_H = 350, 500  # working size of the mat: half of the 700 x 1000 px picture, so 0.2 cm per pixel (full size was too slow: MEASURED in the spike)
MIN_SCORE = 0.6  # ECC score below this = the frame is not registered (ESTIMATE; spike on e0_run3: mean 0.83, min 0.75)
LINE_PERCENT = 12  # the darkest 12 % of the pixels count as "line" (ESTIMATE, set on the spike frames)
ECC_CRITERIA = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 80, 1e-5)  # at most 80 steps, stop when the change is under 1e-5 (ESTIMATE; most of the run time is here)
GOOD_ENOUGH = 0.7  # a previous matrix scoring this much is used at once, the slow sheet-corner guesses are skipped (ESTIMATE; spike min was 0.75)
FRAME_W, FRAME_H = 270, 480  # phone frames (1080 x 1920, MEASURED) are shrunk to this (a quarter) before registration
HEADING_WINDOW_S = 0.2  # the motion direction is taken over this time (ESTIMATE)
STILL_CM = 0.5  # the car moved less than this in the window = standing still (ESTIMATE; blob centre noise is about 0.1 cm in the sweep)
ECC_GAUSS = 3  # ECC blur size in px; small because the working pictures are small (ESTIMATE)
VALID_MARGIN = 9  # px: the valid area is shrunk by this much at its border (ESTIMATE; the line blur reaches about 6 px)
MIN_VALID_SHARE = 0.3  # less than this share of the sheet in the frame = do not register (ESTIMATE)
MAT_CM_PER_PX = 0.1  # the full-size mat.jpg: 700 x 1000 px = 70 x 100 cm (MEASURED sheet size), used for the debug picture
CM_PER_PX = 0.2  # on the straightened picture: the sheet is 70 x 100 cm (MEASURED with a ruler, 2026-12-19) in 350 x 500 px
SATURATED = 100  # colour strength (HSV S, 0-255) of the yellow body and the blue glow; the grey-blue paper is far below (ESTIMATE, set on frames 24 and 240 of e0_run3)
DARK = 80  # brightness (HSV V, 0-255) below this = dark: the black car body and the pen lines (ESTIMATE, same frames)
LINE_KERNEL = 7  # px (1.4 cm): opening with this removes pen lines (a few px thick) and keeps the car (3 cm wide = 15 px). ESTIMATE, set on frames 24 and 240
MIN_CAR_PX, MAX_CAR_PX = 80, 1500  # blob area in px (3 to 60 cm2); the car is about 3 x 8 = 24 cm2 (ESTIMATE, car measured 3.0 wide with a ruler)


def line_picture(gray: np.ndarray, valid: np.ndarray | None = None) -> np.ndarray:
    """Dark lines as a soft float picture. ECC needs a smooth surface; a plain mask has no slope to climb.
    `valid` (uint8, 1 = a real pixel): pixels outside the phone frame are black after straightening and must not count as dark."""
    blurred = cv2.GaussianBlur(gray, (0, 0), 1.5)  # blur sizes in px: ESTIMATE, set on the spike frames
    ok = (valid > 0) if valid is not None else np.ones(blurred.shape, bool)
    if not ok.any():
        return np.zeros(blurred.shape, np.float32)
    dark = ((blurred < np.percentile(blurred[ok], LINE_PERCENT)) & ok).astype(np.float32)
    return cv2.GaussianBlur(dark, (0, 0), 3)


@lru_cache(maxsize=1)
def mat_lines() -> np.ndarray:
    mat = cv2.resize(cv2.imread(str(MAT_PATH), cv2.IMREAD_GRAYSCALE), (MAT_W, MAT_H), interpolation=cv2.INTER_AREA)
    return line_picture(mat)


def sheet_quad(gray: np.ndarray) -> np.ndarray | None:
    """The four corners of the big bright sheet (tl, tr, br, bl), or None. A sheet cut by the frame edge gives wrong corners:
    the ECC score then rejects it."""
    blurred = cv2.GaussianBlur(gray, (0, 0), 5)  # ESTIMATE: wipes paper creases so Otsu sees one bright sheet
    _, bright = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    contours, _ = cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    biggest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(biggest) < 0.2 * gray.shape[0] * gray.shape[1]:  # ESTIMATE: the sheet filled about 60 % of the frame in the spike (MEASURED)
        return None  # too small to be the sheet
    for eps in (0.02, 0.03, 0.05):  # looser and looser until the outline has 4 corners (ESTIMATE)
        approx = cv2.approxPolyDP(biggest, eps * cv2.arcLength(biggest, True), True)
        if len(approx) == 4:
            q = approx[:, 0].astype(np.float32)
            s, d = q.sum(1), np.diff(q, axis=1)[:, 0]
            return np.float32([q[s.argmin()], q[d.argmin()], q[s.argmax()], q[d.argmax()]])
    return None


def warp_to_mat(img: np.ndarray, h: np.ndarray) -> np.ndarray:
    """The frame straightened to the mat picture (350 x 500). h maps mat points to frame points."""
    return cv2.warpPerspective(img, h.astype(np.float64), (MAT_W, MAT_H), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR)


def refine(gray: np.ndarray, guess: np.ndarray) -> tuple[np.ndarray, float]:
    """Move the guess until the dark lines of the frame sit on the dark lines of the mat. Returns the new matrix and the ECC score."""
    straight = warp_to_mat(gray, guess)  # same size as the mat, so ECC can compare them
    inside = warp_to_mat(np.full(gray.shape, 255, np.uint8), guess)  # white where the straightened picture has real pixels
    valid = cv2.erode((inside > 250).astype(np.uint8), np.ones((VALID_MARGIN, VALID_MARGIN), np.uint8))  # a margin: the blur smears the black edge inwards
    if valid.sum() < MIN_VALID_SHARE * valid.size:
        return guess, -1.0  # too little of the sheet is in the frame to judge
    e = np.eye(3, dtype=np.float32)
    try:
        score, e = cv2.findTransformECC(mat_lines(), line_picture(straight, valid), e, cv2.MOTION_HOMOGRAPHY, ECC_CRITERIA, valid, ECC_GAUSS)
    except cv2.error:  # ECC did not converge: a bad guess
        return guess, -1.0
    return guess @ e, float(score)


def register(gray: np.ndarray, prev: np.ndarray | None) -> tuple[np.ndarray | None, float]:
    """Matrix mat -> frame for one gray frame (270 x 480), and its ECC score; (None, score) when no guess reaches MIN_SCORE.
    Guesses: the sheet corners in both turns (the video may be upside down), and the previous frame's matrix (the sheet may be cut)."""
    best_h, best_score = None, -1.0
    if prev is not None:  # frame to frame the sheet moves little, so this is usually enough
        best_h, best_score = refine(gray, prev)
        if best_score >= GOOD_ENOUGH:
            return best_h, best_score
    quad = sheet_quad(gray)
    if quad is not None:
        mat_corners = np.float32([[0, 0], [MAT_W, 0], [MAT_W, MAT_H], [0, MAT_H]])
        for turn in (0, 2):  # rolling the corners by 2 = a 180 degree turn
            h, score = refine(gray, cv2.getPerspectiveTransform(np.roll(mat_corners, turn, axis=0), quad))
            if score > best_score:
                best_h, best_score = h, score
    if best_score < MIN_SCORE:
        return None, best_score
    return best_h, best_score


def find_car(mat_bgr: np.ndarray) -> tuple[float, float, float] | None:
    """The car on the straightened picture: (x_cm, y_cm, axis_rad) or None. The axis is the long axis of the blob, 0..pi
    from +x towards +y; it has no front (the motion gives the front later).
    The car is yellow with a blue glow, or looks black from above, so we take coloured blobs and thick dark blobs."""
    hsv = cv2.cvtColor(mat_bgr, cv2.COLOR_BGR2HSV)
    # V > 70 (ESTIMATE): a very dark colour is not the yellow body or the blue glow
    coloured = cv2.morphologyEx(((hsv[..., 1] > SATURATED) & (hsv[..., 2] > 70)).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    thick_dark = cv2.morphologyEx((hsv[..., 2] < DARK).astype(np.uint8), cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (LINE_KERNEL, LINE_KERNEL)))
    blob = cv2.morphologyEx(coloured | thick_dark, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))  # body and glow in one piece (5 px = 1 cm, ESTIMATE)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(blob)
    best, best_area = None, 0
    for i in range(1, count):
        x, y, w, h, area = stats[i]
        touches_edge = x == 0 or y == 0 or x + w == mat_bgr.shape[1] or y + h == mat_bgr.shape[0]  # black corners of the warp are not a car
        if MIN_CAR_PX <= area <= MAX_CAR_PX and not touches_edge and area > best_area:
            best, best_area = i, area
    if best is None:
        return None
    ys, xs = np.nonzero(labels == best)
    pts = np.column_stack([xs, ys]).astype(np.float64)
    centre = pts.mean(axis=0)
    eigenvalues, eigenvectors = np.linalg.eigh(np.cov((pts - centre).T))
    long_axis = eigenvectors[:, 1]  # eigh sorts ascending: the last vector is the long axis
    return float(centre[0] * CM_PER_PX), float(centre[1] * CM_PER_PX), float(np.arctan2(long_axis[1], long_axis[0]) % np.pi)


class VideoError(Exception):
    """The video cannot be read."""


@dataclass(frozen=True)
class Row:
    """The car in one video frame. x, y and heading are None when the car was not found."""

    time_s: float  # frame / fps: the phone clock is real (30.003 fps, MEASURED), unlike the car video
    frame: int
    x_cm: float | None  # cm on the sheet, x to the right, y down, as in the simulator
    y_cm: float | None
    heading_rad: float | None  # direction the front points, -pi..pi, same axes (up the sheet = -pi/2)
    found: bool


def front_from_axis(axis: float, towards: float) -> float:
    """The blob axis has two ends; return the angle of the end that points closest to the direction `towards`."""
    options = (axis, axis - np.pi)
    return float(min(options, key=lambda a: abs(np.angle(np.exp(1j * (a - towards))))))


def headings(found: list, fps: float) -> list:
    """Heading per frame from (x, y, axis) or None entries. Moving: the axis end that agrees with the motion over HEADING_WINDOW_S.
    Standing still: the axis end closest to the nearest known heading (earlier first, else later). Never moved: the axis as it is."""
    n = len(found)
    k = max(1, round(HEADING_WINDOW_S * fps / 2))  # frames on each side of this one
    out: list[float | None] = [None] * n
    for i, c in enumerate(found):
        if c is None:
            continue
        a = next((found[j] for j in range(max(0, i - k), i) if found[j] is not None), None)  # oldest car place in the window
        b = next((found[j] for j in range(min(n - 1, i + k), i, -1) if found[j] is not None), None)  # newest
        a, b = a or c, b or c
        dx, dy = b[0] - a[0], b[1] - a[1]
        if np.hypot(dx, dy) >= STILL_CM:
            out[i] = front_from_axis(c[2], float(np.arctan2(dy, dx)))
    known = [i for i, h in enumerate(out) if h is not None]
    for i, c in enumerate(found):
        if c is None or out[i] is not None:
            continue
        near = [j for j in known if j < i][-1:] or [j for j in known if j > i][:1]
        out[i] = front_from_axis(c[2], out[near[0]]) if near else float(c[2])
    return out


def read_cars(cap: cv2.VideoCapture, step: int) -> tuple[list[int], list]:
    """Register every `step`-th frame and find the car in it. Returns the frame numbers and one (x, y, axis) or None per frame."""
    prev, index, frames, cars = None, -1, [], []
    while True:
        ok, bgr = cap.read()
        if not ok:
            break
        index += 1
        if index % step:
            continue
        small = cv2.resize(bgr, (FRAME_W, FRAME_H), interpolation=cv2.INTER_AREA)
        h, _ = register(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), prev)
        if h is not None:
            prev = h  # a failed frame keeps the last good matrix for the next one
        frames.append(index)
        cars.append(find_car(warp_to_mat(small, h)) if h is not None else None)
    return frames, cars


def track_video(path: Path, step: int = 1) -> list[Row]:
    """Registers every `step`-th frame to the mat and finds the car. One Row per processed frame."""
    cap = cv2.VideoCapture(str(path))
    try:
        if not cap.isOpened():
            raise VideoError(f"cannot open the video {path}")
        fps = cap.get(cv2.CAP_PROP_FPS)
        if not fps or fps < 1:
            raise VideoError(f"the video {path} has no usable frame rate")
        frames, cars = read_cars(cap, step)
    finally:
        cap.release()  # also when something fails: on Windows an open file cannot be deleted
    angles = headings(cars, fps / step)  # the window counts processed frames
    return [Row(i / fps, i, *(c[:2] if c else (None, None)), angles[j] if c else None, c is not None) for j, (i, c) in enumerate(zip(frames, cars))]


def write_csv(rows: list[Row], path: Path) -> None:
    """time_s, frame, x_cm, y_cm, heading_rad, found; empty cells when the car was not found."""
    with open(path, "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["time_s", "frame", "x_cm", "y_cm", "heading_rad", "found"])
        for r in rows:
            out.writerow([f"{r.time_s:.3f}", r.frame, "" if r.x_cm is None else f"{r.x_cm:.2f}", "" if r.y_cm is None else f"{r.y_cm:.2f}",
                          "" if r.heading_rad is None else f"{r.heading_rad:.3f}", int(r.found)])


def positive_int(text: str) -> int:
    value = int(text)
    if value < 1:
        raise argparse.ArgumentTypeError("must be 1 or more")
    return value


def default_csv(video: Path) -> Path:
    """Next to the race files: outputs/races/<video name>_above.csv."""
    return Path("outputs/races") / f"{video.stem}_above.csv"


def draw_path(rows: list[Row]) -> np.ndarray:
    """The found path drawn on the full-size mat picture (700 x 1000 px, 0.1 cm per px). Green = first place, red = last."""
    picture = cv2.imread(str(MAT_PATH))
    points = [(round(r.x_cm / MAT_CM_PER_PX), round(r.y_cm / MAT_CM_PER_PX)) for r in rows if r.found]
    if len(points) > 1:
        cv2.polylines(picture, [np.array(points, np.int32)], False, (255, 0, 0), 2)
    if points:
        cv2.circle(picture, points[0], 8, (0, 200, 0), -1)
        cv2.circle(picture, points[-1], 8, (0, 0, 255), -1)
    return picture


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Read the car's path (cm on the track1 sheet) from a hand-held overhead phone video.")
    parser.add_argument("video", type=Path, help="the phone video, upright or turned 180 degrees")
    parser.add_argument("--out", type=Path, default=None, help="CSV to write (default outputs/races/<video name>_above.csv)")
    parser.add_argument("--debug", type=Path, default=None, help="also write a picture of the path drawn on the mat")
    parser.add_argument("--step", type=positive_int, default=2, help="use every N-th frame (default 2; 1 is twice as slow)")
    args = parser.parse_args(argv)
    try:
        rows = track_video(args.video, args.step)
    except VideoError as error:
        print(f"track_from_above: {error}", file=sys.stderr)
        return 1
    out = args.out or default_csv(args.video)
    out.parent.mkdir(parents=True, exist_ok=True)
    write_csv(rows, out)
    if args.debug:
        cv2.imwrite(str(args.debug), draw_path(rows))
    found = sum(r.found for r in rows)
    print(f"{len(rows)} frames, car found in {found} ({100 * found / max(1, len(rows)):.0f} %). CSV: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
