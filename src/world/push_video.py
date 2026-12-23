"""Record the car camera while the car is pushed by hand. Nothing is sent to the car, so it cannot move by itself.
Usage: python -m src.world.push_video --name push1 --seconds 90 (Ctrl+C stops earlier)."""

from __future__ import annotations

import argparse
from datetime import date
from pathlib import Path

import cv2

from src.common import FrameSource
from src.world.car import CAR_STREAM_FPS, RTSP_URL, CarFrameSource

PROGRESS_S = 5.0  # print the elapsed time this often, so the person pushing knows it is recording


def record(source: FrameSource, out_dir: Path, name: str, seconds: float, fps: float = CAR_STREAM_FPS) -> int:
    """Write `<name>_original.mp4` and `<name>.csv` (time,frame) until `seconds`, the end of the stream or Ctrl+C.
    Returns the number of video frames written."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    video_path = out_dir / f"{name}_original.mp4"
    log_path = out_dir / f"{name}.csv"
    if video_path.exists() or log_path.exists():
        source.close()
        raise SystemExit(f"{video_path} already exists: choose another --name (a recording is not overwritten)")
    writer = log = None
    start = 0.0
    written = 0
    next_note = 0.0
    try:
        while (frame := source.latest()) is not None:
            if writer is None:
                start = frame.timestamp  # the seconds count from the first frame, not from opening the stream
                h, w = frame.image.shape[:2]
                writer = cv2.VideoWriter(str(video_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
                if not writer.isOpened():  # say so instead of recording nothing
                    raise SystemExit(f"cannot write {video_path}")
                log = log_path.open("w", newline="")
                log.write("time,frame\n")
                print("recording: start pushing", flush=True)
            elapsed = frame.timestamp - start
            if elapsed > seconds + 1e-6:
                break
            # A dropped frame is written as a copy of this one, so the video keeps the real time (D4).
            for t in (*frame.skipped_timestamps, frame.timestamp):
                writer.write(frame.image)
                log.write(f"{t:.3f},{written}\n")
                written += 1
            if elapsed >= next_note:
                print(f"  {elapsed:.0f} s of {seconds:g} s", flush=True)
                next_note += PROGRESS_S
    except KeyboardInterrupt:  # the normal way to stop early
        print("stopped by Ctrl+C")
    finally:
        if writer is not None:
            writer.release()  # without this the file cannot be played
        if log is not None:
            log.close()
        source.close()
    if written == 0:
        raise SystemExit("no frame received: is the camera on and the laptop on the car WiFi?")
    return written


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Record the car camera while the car is pushed by hand (sends nothing).")
    parser.add_argument("--name", default="push", help="name in the file names (default push)")
    parser.add_argument("--seconds", type=float, default=90.0, help="length of the recording (default 90)")
    parser.add_argument("--out", type=Path, default=Path("outputs/push"), help="folder (default outputs/push)")
    parser.add_argument("--video", default=None, help="a video file instead of the car camera (test without the car)")
    args = parser.parse_args(argv)
    try:
        source = CarFrameSource(url=args.video, pace_fps=True) if args.video else CarFrameSource(url=RTSP_URL)
    except ConnectionError as error:
        raise SystemExit(str(error))
    fps = source.fps if args.video else CAR_STREAM_FPS
    name = f"{date.today().isoformat()}_{args.name}"
    written = record(source, args.out, name, args.seconds, fps)
    print(f"written: {args.out / (name + '_original.mp4')} ({written} frames)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
