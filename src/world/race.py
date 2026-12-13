"""Race loop and recorder (R33/R34, D22): run the contract loop and save the original and the overlay video.
The same loop serves the simulator today and the real car later; only the source and the sinks change."""

from __future__ import annotations

from pathlib import Path

import cv2

from src.common import CommandSink, Frame, FrameSource, Pilot, PilotOutput
from src.pilot.overlay import draw_overlay


class RaceRecorder:
    """Writes `<name>_original.mp4` (camera image) and `<name>_overlay.mp4` (A's overlay) in `out_dir`."""

    def __init__(self, out_dir: Path, name: str, fps: float) -> None:
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        self.original_path = out_dir / f"{name}_original.mp4"
        self.overlay_path = out_dir / f"{name}_overlay.mp4"
        self.fps = fps
        self._writers: tuple[cv2.VideoWriter, cv2.VideoWriter] | None = None  # opened at the first frame

    def write(self, frame: Frame, out: PilotOutput) -> None:
        """Add one frame to both videos: the camera image as it came, and the same image with the overlay."""
        overlay = draw_overlay(frame.image, out, f"race  frame {frame.index}  t {frame.timestamp:.1f} s")
        if self._writers is None:
            h, w = frame.image.shape[:2]
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            self._writers = (cv2.VideoWriter(str(self.original_path), fourcc, self.fps, (w, h)),
                             cv2.VideoWriter(str(self.overlay_path), fourcc, self.fps, (w, h)))
        # A skipped frame is written as a copy of this one, so the video keeps the real time (D4).
        for _ in range(1 + len(frame.skipped_timestamps)):
            self._writers[0].write(frame.image)
            self._writers[1].write(overlay)

    def close(self) -> None:
        # Release the files so the videos are readable; safe to call twice.
        if self._writers is not None:
            for writer in self._writers:
                writer.release()
            self._writers = None


def run_race(source: FrameSource, pilot: Pilot, sinks: list[CommandSink], recorder: RaceRecorder,
             max_frames: int | None = None) -> int:
    """The loop of contract.md. Returns the number of frames the pilot processed."""
    count = 0
    pilot.reset()
    try:
        # One step: newest frame in, pilot decides, command to every sink, frame to both videos.
        while max_frames is None or count < max_frames:
            frame = source.latest()
            if frame is None:
                break
            output = pilot.process(frame)
            for sink in sinks:
                sink.send(output.command, frame)
            recorder.write(frame, output)
            count += 1
    finally:
        # On exit (end, error, Ctrl+C): sinks first (the car receives STOP), then the video files, then the source
        # (so a camera that fails to close cannot leave the videos unreadable).
        # One failing close (e.g. a second Ctrl+C in the STOP burst) must not skip the others: all run, the first error is raised.
        errors = []
        for close in [*(sink.close for sink in sinks), recorder.close, source.close]:
            try:
                close()
            except BaseException as error:
                errors.append(error)
        if errors:
            raise errors[0]
    return count
