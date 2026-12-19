"""Car-day tool: how late is the video stream? Shows a live millisecond counter next to the newest camera frame.
Point the car camera at the laptop screen: the camera picture shows the counter as it was when the frame was taken."""

# Use (laptop on the car WiFi, the FFmpeg options, if any, set in the shell before the command, see OPTIONS_ENV in car.py):
#   python -m src.world.stream_latency --name default      saves 10 pictures and outputs/latency/default/shots.csv
#   (fill the seen_ms column: the counter you read INSIDE the camera picture of each shot)
#   python -m src.world.stream_latency --report outputs/latency/default/shots.csv

from __future__ import annotations

import argparse
import csv
import statistics
import threading
import time
from pathlib import Path

import cv2
import numpy as np

CANVAS_W, CANVAS_H = 1280, 360  # left half: live counter; right half: the newest camera frame
COUNTER_WRAP = 100000  # the counter shows 5 digits, so it starts again after 100 s
LIMITS = ("Limits: this is an upper limit of the stream delay: it also holds the delay of the laptop screen "
          "(1-3 refreshes of 16 ms, ESTIMATE) and of the camera looking at it.\n"
          "The gap between this number and the 400 ms measured by A is NOT the motor alone: it also holds the pilot's processing, "
          "the UDP command, the car's firmware, the servo and the motor inertia. Open: how A measured the 400 ms.")


def make_canvas(live_ms: int, camera: np.ndarray | None) -> np.ndarray:
    """The picture on the screen: big live counter on the left, the newest camera frame on the right."""
    canvas = np.zeros((CANVAS_H, CANVAS_W, 3), np.uint8)
    cv2.putText(canvas, f"{live_ms % COUNTER_WRAP}", (20, 230), cv2.FONT_HERSHEY_SIMPLEX, 4.0, (255, 255, 255), 10, cv2.LINE_AA)
    cv2.putText(canvas, "ms (live)", (20, 320), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (160, 160, 160), 2, cv2.LINE_AA)
    if camera is not None:
        half = CANVAS_W // 2
        h, w = camera.shape[:2]
        scale = min(half / w, CANVAS_H / h)
        small = cv2.resize(camera, (round(w * scale), round(h * scale)))
        canvas[: small.shape[0], half : half + small.shape[1]] = small
    return canvas


def run(source, out_dir: Path, shots: int = 10, every_s: float = 1.0, show=None, clock=time.monotonic,
        first_frame_timeout_s: float = 10.0) -> Path:
    """Draw the counter as fast as the screen allows and save `shots` pictures, `every_s` apart. Returns the csv path.
    `show(canvas)` puts the picture on the screen and returns True to stop (the q key)."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    newest: dict = {"image": None}
    stop = threading.Event()

    def read_loop() -> None:
        # The camera is read here, so a slow or late stream never slows the counter (the source blocks until a new frame).
        while not stop.is_set():
            frame = source.latest()
            if frame is None:
                return
            newest["image"] = frame.image

    reader = threading.Thread(target=read_loop, daemon=True)
    reader.start()
    start, next_shot, rows = clock(), 0.0, []
    try:
        while len(rows) < shots:
            now = clock()
            # A wrong address gives no frame, ever: stop with a clear message instead of a counter that runs for ever.
            if newest["image"] is None and (not reader.is_alive() or now - start > first_frame_timeout_s):
                raise RuntimeError(f"no camera frame (waited {now - start:.1f} s): is the laptop on the car WiFi, is the address right?")
            live_ms = round((now - start) * 1000)
            canvas = make_canvas(live_ms, newest["image"])
            if show is not None and show(canvas):
                break
            if newest["image"] is not None and now >= next_shot:  # no picture before the first camera frame
                number = len(rows) + 1
                cv2.imwrite(str(out_dir / f"shot_{number:02d}.png"), canvas)
                rows.append((number, live_ms))
                next_shot = now + every_s
            else:
                time.sleep(0.002)
    finally:
        stop.set()
        source.close()
    path = out_dir / "shots.csv"
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("shot", "live_ms", "seen_ms"))  # seen_ms: filled in by hand from the picture
        writer.writerows((number, live_ms, "") for number, live_ms in rows)
    return path


def report(path: Path) -> dict:
    """Delay of each filled row = live counter minus the counter seen in the camera picture. Returns n, median, min, max in ms."""
    delays = []
    with Path(path).open(newline="", encoding="utf-8") as file:
        for row in csv.DictReader(file):
            seen = (row.get("seen_ms") or "").strip()
            if seen:
                delays.append((int(row["live_ms"]) - int(seen)) % COUNTER_WRAP)  # % : the counter may have started again
    if not delays:
        raise ValueError("no seen_ms filled in: read the counter inside the camera picture of each shot and write it there")
    return {"n": len(delays), "median_ms": statistics.median(delays), "min_ms": min(delays), "max_ms": max(delays)}


def show_window(canvas: np.ndarray) -> bool:
    cv2.imshow("stream delay (q = stop)", canvas)
    return cv2.waitKey(1) & 0xFF == ord("q")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Stream delay tool for car day (see the top of this file).")
    parser.add_argument("--name", default="default", help="folder name under --out")
    parser.add_argument("--out", type=Path, default=Path("outputs/latency"))
    parser.add_argument("--shots", type=int, default=10, help="pictures to save (the median of them is the result)")
    parser.add_argument("--report", type=Path, default=None, help="work out the delay from a filled-in shots.csv")
    args = parser.parse_args(argv)
    if args.report:
        result = report(args.report)
        print(f"stream delay from {result['n']} shots: median {result['median_ms']:g} ms, min {result['min_ms']} ms, max {result['max_ms']} ms")
        print(LIMITS)
        return 0
    from src.world import car

    source = car.CarFrameSource(url=car.RTSP_URL)
    print(f"stream backend: {source.backend}; {car.ffmpeg_options_note()}")
    path = run(source, args.out / args.name, shots=args.shots, show=show_window)
    print(f"saved {path.parent}: fill the seen_ms column of {path.name}, then run again with --report {path}")
    print(LIMITS)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
