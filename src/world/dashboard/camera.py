"""Opens the car camera for the dashboard and says in one word why it failed, so the page can tell the user what to check."""

from __future__ import annotations

import socket
from urllib.parse import urlparse

import cv2

from src.world import car

OPEN_TIMEOUT_MS = 5000  # ESTIMATE: OpenCV waits 30 s when the laptop is not on the car's WiFi; a retry is better
READ_TIMEOUT_MS = 3000  # ESTIMATE: ends a reader that hangs on a dead stream, so the old connection is freed
NO_NETWORK, NO_VIDEO = "no_network", "no_video"


class CameraError(ConnectionError):
    """`code`: NO_NETWORK = the car does not answer at all, NO_VIDEO = it answers but gives no video."""

    def __init__(self, code: str) -> None:
        super().__init__(code)
        self.code = code


def _answers(url: str, timeout_s: float = 1.0) -> bool:
    parts = urlparse(url)
    try:
        socket.create_connection((parts.hostname, parts.port or 554), timeout_s).close()  # 554 = the RTSP port
        return True
    except OSError:
        return False


def open_camera(timeout_s: float, decode_threads: int = car.DECODE_THREADS) -> car.CarFrameSource:
    """The same stream and decoder setting as a race, with time limits. Raises CameraError."""
    capture = cv2.VideoCapture(car.RTSP_URL, cv2.CAP_FFMPEG, [
        cv2.CAP_PROP_N_THREADS, decode_threads,
        cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, OPEN_TIMEOUT_MS, cv2.CAP_PROP_READ_TIMEOUT_MSEC, READ_TIMEOUT_MS])
    if not capture.isOpened():
        # Asked only after a failure: a working camera never gets an extra connection.
        raise CameraError(NO_VIDEO if _answers(car.RTSP_URL) else NO_NETWORK)
    return car.CarFrameSource(url=car.RTSP_URL, timeout_s=timeout_s, capture=capture)
