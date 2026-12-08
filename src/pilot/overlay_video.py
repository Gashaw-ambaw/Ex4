"""Write overlay videos for recorded FPV videos (prerequisite (a), R12-R16, R28).

Usage (from the repository root, macOS and Windows):

    python -m src.pilot.overlay_video                      # every video in data/videos/
    python -m src.pilot.overlay_video data/videos/4.mp4    # one video
    python -m src.pilot.overlay_video --show               # also show a window (press q to stop)
    python -m src.pilot.overlay_video --pilot placeholder  # old proportional pilot (comparison)

For each video it writes ``outputs/overlay/<name>_overlay.mp4`` and ``<name>_frames.csv``
(per-frame detection result and processing time) and prints a short summary:
detection rate, processing time per frame (mean / 95th percentile / max), lost-line ranges and
command statistics (wheel change between consecutive frames, mean speed, frames at speed 0).
"""

from __future__ import annotations

import argparse
import csv
import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from src.common import Pilot
from src.pilot.lane_pilot import LanePilot
from src.pilot.overlay import draw_overlay
from src.pilot.placeholder_pilot import PlaceholderPilot
from src.pilot.video_source import VideoFileSource

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_VIDEOS = ROOT / "data" / "videos"
DEFAULT_OUT = ROOT / "outputs" / "overlay"
PILOTS = {"lane": LanePilot, "placeholder": PlaceholderPilot}


@dataclass
class VideoStats:
    name: str
    frames: int = 0
    found: int = 0
    pilot_ms: list[float] = field(default_factory=list)
    overlay_ms: list[float] = field(default_factory=list)
    lost_frames: list[int] = field(default_factory=list)
    low_conf_frames: list[int] = field(default_factory=list)
    wheels: list[int] = field(default_factory=list)
    speeds: list[int] = field(default_factory=list)

    def command_summary(self) -> str:
        """Smoothness and speed of the commands (the placeholder pilot had 26-44 jumps > 20 points)."""
        if len(self.wheels) < 2:
            return "commands: -"
        dw = np.abs(np.diff(np.array(self.wheels)))
        s = np.array(self.speeds)
        return (
            f"wheel change/frame mean {dw.mean():.2f} max {dw.max()} jumps>20 {int((dw > 20).sum())} | "
            f"speed mean {s.mean():.1f} | frames at speed 0: {int((s == 0).sum())}"
        )

    def summary(self) -> str:
        p = np.array(self.pilot_ms) if self.pilot_ms else np.zeros(1)
        o = np.array(self.overlay_ms) if self.overlay_ms else np.zeros(1)
        rate = 100.0 * self.found / max(1, self.frames)
        return (
            f"{self.name}: {self.frames} frames, line found {rate:.1f}% | pilot ms mean {p.mean():.2f} "
            f"p95 {np.percentile(p, 95):.2f} max {p.max():.2f} | overlay ms mean {o.mean():.2f} | "
            f"lost ranges {ranges(self.lost_frames)}\n    {self.command_summary()}"
        )


def ranges(indices: list[int]) -> str:
    """[3,4,5,9] -> '3-5, 9'."""
    if not indices:
        return "-"
    parts, start, prev = [], indices[0], indices[0]
    for i in indices[1:] + [None]:
        if i is not None and i == prev + 1:
            prev = i
            continue
        parts.append(f"{start}-{prev}" if prev > start else f"{start}")
        if i is not None:
            start = prev = i
    return ", ".join(parts)


def _status(pilot: Pilot, frame_index: int, pilot_ms: float, conf: float) -> str:
    text = f"frame {frame_index}  {pilot_ms:.1f} ms  conf {conf:.2f}"
    controller = getattr(pilot, "controller", None)
    if controller is not None:
        d = controller.debug
        text += f"  {d.state}  target {d.offset:+.1f} cm  curv {d.heading:+.3f}/cm  bend {d.bend:.2f}"
    return text


def process_video(
    path: Path, out_dir: Path, show: bool = False, low_conf: float = 0.5, pilot: Pilot | None = None
) -> VideoStats:
    source = VideoFileSource(path)
    pilot = pilot or LanePilot()
    pilot.reset()
    out_dir.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(
        str(out_dir / f"{path.stem}_overlay.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), source.fps, source.size
    )
    stats = VideoStats(path.name)
    rows = []
    try:
        while (frame := source.latest()) is not None:
            t0 = time.perf_counter()
            output = pilot.process(frame)
            t1 = time.perf_counter()
            pilot_ms = (t1 - t0) * 1000
            conf = pilot.last_estimate.confidence if pilot.last_estimate else 0.0
            image = draw_overlay(frame.image, output, _status(pilot, frame.index, pilot_ms, conf))
            stats.overlay_ms.append((time.perf_counter() - t1) * 1000)
            stats.pilot_ms.append(pilot_ms)
            stats.frames += 1
            stats.wheels.append(output.command.wheel)
            stats.speeds.append(output.command.speed)
            if output.line_found:
                stats.found += 1
                if conf < low_conf:
                    stats.low_conf_frames.append(frame.index)
            else:
                stats.lost_frames.append(frame.index)
            rows.append((frame.index, f"{frame.timestamp:.3f}", int(output.line_found), f"{conf:.2f}",
                         output.command.wheel, output.command.speed, f"{pilot_ms:.2f}"))
            writer.write(image)
            if show:
                cv2.imshow("overlay", image)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    finally:
        source.close()
        writer.release()
        if show:
            cv2.destroyAllWindows()
    with (out_dir / f"{path.stem}_frames.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame", "time", "line_found", "confidence", "wheel", "speed", "pilot_ms"])
        w.writerows(rows)
    return stats


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Write yellow-line + wheel/speed overlay videos.")
    parser.add_argument("videos", nargs="*", type=Path, help="video files (default: all of data/videos/*.mp4)")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output folder")
    parser.add_argument("--show", action="store_true", help="show the overlay in a window while processing")
    parser.add_argument("--pilot", choices=sorted(PILOTS), default="lane", help="pilot to run (default: lane)")
    args = parser.parse_args(argv)
    videos = args.videos or sorted(DEFAULT_VIDEOS.glob("*.mp4"))
    if not videos:
        raise SystemExit(f"no video found (put the FPV videos in {DEFAULT_VIDEOS})")
    for video in videos:
        print(process_video(video, args.out, args.show, pilot=PILOTS[args.pilot]()).summary(), flush=True)


if __name__ == "__main__":
    main()
