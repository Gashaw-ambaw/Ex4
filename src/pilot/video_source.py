"""Recorded FPV video as a :class:`FrameSource` (offline mode: every frame, as fast as possible).

Real-time playback with frame dropping (D7, D21) will be added when the live loop needs it;
for writing an overlay video every frame is wanted.
"""

from __future__ import annotations

from pathlib import Path

import cv2

from src.common import Frame, FrameSource


class VideoFileSource(FrameSource):
    """Reads a video file frame by frame; timestamps come from the file (variable frame timing, R44)."""

    def __init__(self, path: Path | str) -> None:
        self.path = Path(path)
        self._cap = cv2.VideoCapture(str(self.path))
        if not self._cap.isOpened():
            raise FileNotFoundError(f"cannot open video {self.path}")
        self.fps = self._cap.get(cv2.CAP_PROP_FPS) or 25.0
        self.frame_count = int(self._cap.get(cv2.CAP_PROP_FRAME_COUNT))
        self.size = (int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self._index = 0

    def latest(self) -> Frame | None:
        ok, image = self._cap.read()
        if not ok:
            return None
        ms = self._cap.get(cv2.CAP_PROP_POS_MSEC)
        timestamp = ms / 1000.0 if ms > 0 or self._index == 0 else self._index / self.fps
        frame = Frame(image=image, index=self._index, timestamp=timestamp)
        self._index += 1
        return frame

    def close(self) -> None:
        self._cap.release()
