"""Run one video through the current pilot and the trial pilots, frame by frame: a table, a side by side video and
sample frames with all paths, to judge by eye. Usage: python -m src.world.compare_pilots VIDEO [...] [--until S]"""

from __future__ import annotations

import argparse
import csv
import statistics
import time
from pathlib import Path

import cv2
import numpy as np

from src.common import Frame, Pilot
from src.pilot.ground import CameraModel
from src.pilot.lane_detector import LaneEstimate
from src.pilot.overlay import draw_overlay
from src.world.car import CAR_CAMERA_PITCH_DEG, CAR_STREAM_FPS
from src.world.loop_lag import image_shifts

VARIANTS = ("real", "trial-eyes", "trial")  # A = current, B = new vision, C = new vision and control
COLOURS = ((0, 255, 255), (255, 0, 255), (255, 255, 0))  # BGR: A yellow, B magenta, C cyan
SPEED = 56  # % cap: what --pilot trial needs; the current pilot's own limits stay below it
JUMP_FRACTION, NEAR_ROW = 0.05, 0.8  # as in night_bench: the path moved > 5 % of the width in one frame
STRAIGHT_WHEEL = 45.5  # the car's real straight (MEASURED, measured_car.py)
TURN_PX_S = 30.0  # the picture turns: background moves faster than this, px/s of a 320 px wide picture (ESTIMATE)
TURN_WHEEL = 5.0  # the pilot turns: wheel this far from straight (ESTIMATE)
AHEAD_FRAMES = 8  # the wheel is compared with the turning of the next ~0.3 s: a pilot steers before the car turns
SAMPLES = 40  # frames with all paths, saved to be judged by eye


def side_ok(wheels: list[int], shifts: np.ndarray, times: np.ndarray) -> float | None:
    """Share of the turning frames in which the wheel points to the side the picture turns; None = no turning."""
    good = total = 0
    rate = -shifts[1:] / np.maximum(np.diff(times), 1e-3)  # + = the car turns right
    for i, wheel in enumerate(wheels[: len(rate)]):
        ahead = rate[i: i + AHEAD_FRAMES]
        if len(ahead) == 0 or abs(ahead.mean()) < TURN_PX_S:
            continue
        total += 1
        offset = wheel - STRAIGHT_WHEEL
        good += abs(offset) > TURN_WHEEL and (offset > 0) == (ahead.mean() > 0)
    return good / total if total else None


def frame_times(video: Path, count: int) -> list[float]:
    """Frame times: from the race or push CSV next to the video, else at the car's camera rate."""
    log = video.with_name(video.stem.removesuffix("_original") + ".csv")
    if log.is_file():
        with log.open(newline="", encoding="utf-8-sig") as f:
            times = [float(row["time"]) for row in csv.DictReader(f)]
        if len(times) >= count:
            return times
    return [i / CAR_STREAM_FPS for i in range(count)]


def make_pilots() -> dict[str, Pilot]:
    import run

    pilots = {}
    for name in VARIANTS:
        pilots[name] = run.car_pilot(name)
        pilots[name].set_max_speed(SPEED)
    return pilots


def _label(image, text: str, colour, line: int = 0) -> None:
    at = (10, image.shape[0] - 14 - 26 * line)
    cv2.putText(image, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(image, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2, cv2.LINE_AA)


def compare(video: Path, pilots: dict[str, Pilot], out_dir: Path, until: float | None = None) -> list[dict]:
    """One row of numbers per pilot; writes `<video>_side.mp4` and `<video>_frames_N.jpg` in `out_dir`."""
    video, out_dir = Path(video), Path(out_dir)
    cap = cv2.VideoCapture(str(video))
    count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    if not cap.isOpened() or count <= 0:
        raise SystemExit(f"cannot read {video}")
    times = frame_times(video, count)
    if until is not None:
        count = sum(t <= until for t in times[:count])
        if count == 0:
            raise SystemExit(f"no frame before --until {until:g} s in {video.name}")
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = video.stem.removesuffix("_original")
    for pilot in pilots.values():
        pilot.reset()

    camera = CameraModel(pitch_deg=CAR_CAMERA_PITCH_DEG)
    stats = {n: {"wheel": [], "found": 0, "jumps": 0, "seen": [], "ms": [], "x": None} for n in pilots}
    picks = set(np.linspace(0, max(0, count - 1), min(SAMPLES, count)).astype(int).tolist())
    samples, writer, done = [], None, 0
    for i in range(count):
        ok, image = cap.read()
        if not ok:
            break
        done += 1
        h, w = image.shape[:2]
        panels, paths = [], []
        for k, (name, pilot) in enumerate(pilots.items()):
            s = stats[name]
            start = time.perf_counter()
            out = pilot.process(Frame(image, i, times[i]))
            s["ms"].append((time.perf_counter() - start) * 1000)
            s["wheel"].append(out.command.wheel)
            x = LaneEstimate(True, out.path).x_at_row(NEAR_ROW * h) if out.line_found and out.path else None
            s["found"] += out.line_found
            s["jumps"] += x is not None and s["x"] is not None and abs(x - s["x"]) > JUMP_FRACTION * w
            s["x"] = x
            floor = [camera.to_ground(u, v, w, h) for u, v in out.path]
            floor = [float(np.hypot(*p)) for p in floor if p is not None]
            if out.line_found and floor:
                s["seen"].append(max(floor))
            panel = cv2.resize(draw_overlay(image, out), (640, round(640 * h / w)), interpolation=cv2.INTER_AREA)
            state = getattr(pilot, "state", None) or getattr(getattr(pilot, "controller", None), "state", "")
            _label(panel, f"{'ABC'[k % 3]} {name}  {state}", COLOURS[k % 3])
            panels.append(panel)
            paths.append(out.path)
        row = np.hstack(panels)
        if writer is None:
            writer = cv2.VideoWriter(str(out_dir / f"{stem}_side.mp4"), cv2.VideoWriter_fourcc(*"mp4v"),
                                     CAR_STREAM_FPS, (row.shape[1], row.shape[0]))
        writer.write(row)
        if i in picks:
            tile = image.copy()
            for k, path in enumerate(paths):
                if len(path) >= 2:
                    cv2.polylines(tile, [np.array(path, np.int32)], False, COLOURS[k % 3], max(2, w // 200 - 2 * k), cv2.LINE_AA)
            tile = cv2.resize(tile, (480, round(480 * h / w)), interpolation=cv2.INTER_AREA)
            _label(tile, f"#{len(samples) + 1} {times[i]:.1f}s", (255, 255, 255))
            samples.append(tile)
    cap.release()
    if writer is not None:
        writer.release()
    for n in range(0, len(samples), 20):
        sheet = samples[n: n + 20]
        sheet += [np.zeros_like(sheet[0])] * (-len(sheet) % 4)
        cv2.imwrite(str(out_dir / f"{stem}_frames_{n // 20 + 1}.jpg"),
                    np.vstack([np.hstack(sheet[r: r + 4]) for r in range(0, len(sheet), 4)]))

    shifts = image_shifts(video, done)
    rows = []
    for name, s in stats.items():
        rows.append({"pilot": name, "frames": done, "found": s["found"] / max(1, done), "jumps": s["jumps"],
                     "seen_cm": statistics.median(s["seen"]) if s["seen"] else None,
                     "side_ok": side_ok(s["wheel"], shifts, np.array(times[:done])),
                     "ms": statistics.median(s["ms"]), "ms_p95": float(np.percentile(s["ms"], 95))})
    return rows


def table(video: str, rows: list[dict]) -> str:
    def num(v, fmt):
        return "-" if v is None else format(v, fmt)

    lines = [f"{video} ({rows[0]['frames']} frames)",
             f"{'pilot':<12}{'found':>7}{'jumps':>7}{'seen cm':>9}{'side ok':>9}{'ms':>7}{'p95':>7}"]
    for r in rows:
        lines.append(f"{r['pilot']:<12}{r['found']:>7.0%}{r['jumps']:>7}{num(r['seen_cm'], '.1f'):>9}"
                     f"{num(r['side_ok'], '.0%'):>9}{r['ms']:>7.1f}{r['ms_p95']:>7.1f}")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Compare the current pilot with the trial pilots on recorded video.")
    parser.add_argument("videos", nargs="+", type=Path)
    parser.add_argument("--until", type=float, default=None, help="stop at this second (e.g. when the car left the road)")
    parser.add_argument("--out", type=Path, default=Path("outputs/compare"))
    args = parser.parse_args(argv)
    for video in args.videos:
        print(table(video.name, compare(video, make_pilots(), args.out, args.until)), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
