"""Where and why did a real run leave the road? Replays its original video through A's pilot, offline.
Usage: python -m src.world.locate_failure VIDEO [--csv CSV] [--speed 30] [--turn-gas 65] [--fail-at S] [--out DIR]"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

import cv2

FULL_LOCK_POINTS = 5  # wheel within this many points of 0 or 100 = full lock
FOUND_BELOW = 0.6  # ESTIMATE: the line seen in less than this share of the window = a perception problem
LOCKED_FROM = 0.7  # ESTIMATE: wheel at full lock in at least this share of the window = the car is out of steering
CSV_TOLERANCE = 2  # wheel points; A matched the replay to the live CSV within +-2 on 89 % of frames (essai23)
CSV_GOOD = 0.8  # below this share of matching frames the replay is not a faithful copy of the live run


@dataclass(frozen=True)
class Row:
    """What the pilot decided for one frame of the video."""

    index: int
    t: float  # seconds in the video
    state: str  # controller state: FOLLOW, SEARCH, RETRY, STOPPED, HOLD
    line_found: bool
    wheel: int  # 0 left .. 100 right
    speed: int
    tight: float  # asked curvature / tightest curvature of the car (above 1 = the car cannot do it)


@dataclass(frozen=True)
class Segment:
    kind: str  # LOST, LOCK_L, LOCK_R or FOLLOW
    first: int  # index into the rows
    last: int
    t0: float
    t1: float


@dataclass(frozen=True)
class Verdict:
    kind: str  # perception, physics or controller
    found: float  # share of the window with the line seen
    locked: float  # share of the window with the wheel at full lock on a seen line
    tight_max: float
    frames: int
    text: str


def kind_of(r: Row) -> str:
    if not r.line_found:
        return "LOST"  # the wheel then comes from the search, not from a line the pilot sees
    if r.wheel <= FULL_LOCK_POINTS:
        return "LOCK_L"
    if r.wheel >= 100 - FULL_LOCK_POINTS:
        return "LOCK_R"
    return "FOLLOW"


def segments(rows: list[Row]) -> list[Segment]:
    """Neighbouring frames of the same kind merged into one range."""
    out: list[Segment] = []
    for i, r in enumerate(rows):
        k = kind_of(r)
        if out and out[-1].kind == k:
            out[-1] = Segment(k, out[-1].first, i, out[-1].t0, r.t)
        else:
            out.append(Segment(k, i, i, r.t, r.t))
    return out


def verdict(rows: list[Row], window_s: float = 3.0, fail_at: float | None = None) -> Verdict:
    """What the pilot saw and asked in the window that ends at the failure (default: the end of the video)."""
    end = rows[-1].t if fail_at is None else fail_at
    window = [r for r in rows if end - window_s < r.t <= end] or rows[-1:]
    found = sum(r.line_found for r in window) / len(window)
    locked = sum(kind_of(r) in ("LOCK_L", "LOCK_R") for r in window) / len(window)
    tight_max = max(r.tight for r in window)
    if found < FOUND_BELOW:
        kind = "perception"
        text = f"the line was seen in only {found:.0%} of the window: look at the detection (overlay video, frames)"
    elif locked >= LOCKED_FROM:
        kind = "physics"
        text = (f"the line was seen ({found:.0%}) and the wheel was at full lock for {locked:.0%} of the window: "
                "the pilot asks for the tightest turn the car has; try more gas at full lock (--turn-gas) or a wider entry")
    else:
        kind = "controller"
        text = (f"the line was seen ({found:.0%}) but the wheel was at full lock for only {locked:.0%} of the window: "
                "the controller turned late or too little")
    return Verdict(kind, found, locked, tight_max, len(window), text)


def csv_match(rows: list[Row], csv_wheels: list[int]) -> float:
    """Share of frames where the replay's wheel is within CSV_TOLERANCE of the live CSV (rows and CSV are 1:1, D4)."""
    n = min(len(rows), len(csv_wheels))
    if n == 0:
        return 0.0
    return sum(abs(rows[i].wheel - csv_wheels[i]) <= CSV_TOLERANCE for i in range(n)) / n


def replay(video: Path, pilot) -> tuple[list[Row], list]:
    """Every frame of the video through the pilot. Nothing is sent anywhere."""
    from src.pilot.video_source import VideoFileSource

    source = VideoFileSource(video)
    rows, outputs = [], []
    pilot.reset()
    try:
        while (frame := source.latest()) is not None:
            out = pilot.process(frame)
            controller = getattr(pilot, "controller", None)
            debug = controller.debug if controller is not None else None
            rows.append(Row(frame.index, frame.timestamp, debug.state if debug else "?", bool(out.line_found),
                            int(out.command.wheel), int(out.command.speed), debug.tight if debug else 0.0))
            outputs.append(out)
    finally:
        source.close()
    return rows, outputs


def save_pictures(video: Path, rows: list[Row], outputs: list, picks: list[int], out_dir: Path) -> list[Path]:
    """The frames at the given row numbers, with A's overlay, as PNG files."""
    from src.pilot.overlay import draw_overlay
    from src.pilot.video_source import VideoFileSource

    out_dir.mkdir(parents=True, exist_ok=True)
    wanted, saved = set(picks), []
    source = VideoFileSource(video)
    try:
        while (frame := source.latest()) is not None and wanted:
            if frame.index in wanted:
                r = rows[frame.index]
                status = f"frame {r.index}  t {r.t:.2f} s  {r.state}  line {'yes' if r.line_found else 'NO'}  tight {r.tight:.2f}"
                path = out_dir / f"{video.stem}_f{r.index:04d}.png"
                cv2.imwrite(str(path), draw_overlay(frame.image, outputs[frame.index], status))
                saved.append(path)
                wanted.discard(frame.index)
    finally:
        source.close()
    return saved


def read_csv_wheels(path: Path) -> list[int]:
    import csv

    with Path(path).open(newline="", encoding="utf-8") as f:
        return [int(float(r["wheel"])) for r in csv.DictReader(f)]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Replay a real run's original video through the pilot and say where and why it failed.")
    parser.add_argument("video", type=Path, help="the race's *_original.mp4")
    parser.add_argument("--csv", type=Path, default=None, help="the same race's CSV (checks that the replay matches the live run)")
    parser.add_argument("--pilot", choices=["default", "real"], default="real", help="the pilot of the live run (default real)")
    parser.add_argument("--speed", type=int, default=30, help="the live run's --speed (default 30)")
    parser.add_argument("--turn-gas", type=float, default=None, help="the live run's --turn-gas, if it had one")
    parser.add_argument("--fail-at", type=float, default=None, help="second of the failure (default: the end of the video)")
    parser.add_argument("--window", type=float, default=3.0, help="seconds before the failure to judge (default 3)")
    parser.add_argument("--out", type=Path, default=Path("outputs/locate"), help="folder for the pictures (default outputs/locate)")
    args = parser.parse_args(argv)
    if not args.video.exists():
        parser.error(f"no such video: {args.video}")

    import run

    pilot = run.car_pilot(args.pilot, args.turn_gas, None)
    pilot.set_max_speed(args.speed)
    rows, outputs = replay(args.video, pilot)
    if not rows:
        parser.error(f"no frames in {args.video}")

    print(f"{args.video.name}: {len(rows)} frames, {rows[-1].t:.1f} s, pilot {args.pilot}, speed {args.speed}"
          + ("" if args.turn_gas is None else f", turn-gas {args.turn_gas:g}"))
    print("Segments (from the replay):")
    for s in segments(rows):
        print(f"  {s.t0:6.2f} - {s.t1:6.2f} s  {s.kind:7s} frames {s.first}-{s.last}")
    if args.csv is not None:
        share = csv_match(rows, read_csv_wheels(args.csv))
        note = "" if share >= CSV_GOOD else "  WARNING: the replay is not a faithful copy (check --speed / --turn-gas / --pilot)"
        print(f"Replay matches the live run: {share:.0%} of frames within {CSV_TOLERANCE} wheel points{note}")
    v = verdict(rows, args.window, args.fail_at)
    print(f"Verdict (last {args.window:g} s, ESTIMATE thresholds): {v.kind} - {v.text}; tight max {v.tight_max:.2f}")
    end = rows[-1].t if args.fail_at is None else args.fail_at
    in_window = [i for i, r in enumerate(rows) if end - args.window < r.t <= end] or [len(rows) - 1]
    picks = sorted({in_window[0], in_window[len(in_window) // 2], in_window[-1]})
    for path in save_pictures(args.video, rows, outputs, picks, args.out):
        print(f"picture: {path}")
    print("Limit: the video is open loop. It shows what the pilot sees and would ask on these frames, not what another drive would do.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
