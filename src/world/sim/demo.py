"""Simulation demo (prerequisite (b), R18): record a video of a pilot driving the simulator.
Each video frame = the camera view with the pilot overlay (left) + the mat seen from above with the car path (right)."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from src.common import Frame, Pilot, PilotOutput
from src.pilot.overlay import draw_overlay

from .loop import RunScore, drive
from .params import SimParams
from .simulator import Simulator
from .track import Track

PATH_COLOR = (255, 0, 255)  # BGR magenta: easy to see on the dark mat and the white lines
CAR_COLOR = (0, 0, 255)  # BGR red


def map_view(track: Track, path: list[tuple[float, float, float]], height: int) -> np.ndarray:
    """The mat from above, scaled to `height` pixels, with the driven path and a dot on the car."""
    k = height / track.mat.shape[0]  # mat pixels -> map pixels
    img = cv2.resize(track.mat, (round(track.mat.shape[1] * k), height), interpolation=cv2.INTER_AREA)
    if not path:
        return img
    # Path points are in cm: cm -> mat pixels (px_per_cm) -> map pixels (k).
    s = track.p.px_per_cm * k
    pts = np.array([(x * s, y * s) for x, y, _ in path], dtype=np.int32).reshape(-1, 1, 2)
    cv2.polylines(img, [pts], False, PATH_COLOR, 2, cv2.LINE_AA)
    cv2.circle(img, tuple(int(v) for v in pts[-1, 0]), 5, CAR_COLOR, -1, cv2.LINE_AA)
    return img


def demo_frame(frame: Frame, out: PilotOutput, sim: Simulator) -> np.ndarray:
    """One video frame: A's overlay on the camera image, next to the map."""
    status = f"sim  frame {frame.index}  t {frame.timestamp:.1f} s"
    camera = draw_overlay(frame.image, out, status)
    return np.hstack([camera, map_view(sim.track, sim.path, camera.shape[0])])


def record_demo(pilot: Pilot, out_path: Path, params: SimParams | None = None, max_frames: int = 1200,
                track: Track | None = None) -> RunScore:
    """Drive once and write every step to an mp4 file. 1200 frames = 60 s at 20 Hz, the lap limit.
    track = None means the K6 mat."""
    sim = Simulator(params or SimParams(), track)
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    writer = None  # opened at the first frame, when the frame size is known

    def write(frame: Frame, out: PilotOutput, sim: Simulator) -> None:
        nonlocal writer
        image = demo_frame(frame, out, sim)
        if writer is None:
            h, w = image.shape[:2]
            writer = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*"mp4v"), sim.p.control_hz, (w, h))
        writer.write(image)

    try:
        return drive(sim, pilot, max_frames=max_frames, on_step=write)
    finally:
        if writer is not None:
            writer.release()  # always close the file, also after an error, so the video is readable
