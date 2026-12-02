"""Draw the pilot's decision on a camera image (R13, R14, D23): yellow path + wheel/speed text."""

from __future__ import annotations

import cv2
import numpy as np

from src.common import PilotOutput

YELLOW = (0, 255, 255)  # BGR
GREEN = (60, 230, 60)
RED = (40, 40, 255)
BLACK = (0, 0, 0)
WHITE = (255, 255, 255)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def _text(img: np.ndarray, text: str, org: tuple[int, int], scale: float, color: tuple[int, int, int]) -> None:
    """Text with a dark outline so it stays readable on the white track and on a phone screen."""
    thick = max(1, round(2 * scale))
    cv2.putText(img, text, org, FONT, scale, BLACK, thick + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, FONT, scale, color, thick, cv2.LINE_AA)


def draw_overlay(image: np.ndarray, output: PilotOutput, status: str = "") -> np.ndarray:
    """Return a copy of ``image`` with the yellow path, "Wheel: NN%", "Speed: NN%" and a status line."""
    out = image.copy()
    h, w = out.shape[:2]
    scale = w / 848  # 1.0 for the 848x478 FPV videos

    if output.line_found and len(output.path) >= 2:
        pts = np.array(output.path, dtype=np.int32).reshape(-1, 1, 2)
        cv2.polylines(out, [pts], False, YELLOW, max(3, round(8 * scale)), cv2.LINE_AA)

    font_scale = 1.1 * scale
    x = w - round(270 * scale)
    _text(out, f"Wheel: {output.command.wheel}%", (x, round(45 * scale)), font_scale, GREEN)
    _text(out, f"Speed: {output.command.speed}%", (x, round(90 * scale)), font_scale, GREEN)

    if not output.line_found:
        _text(out, "LINE LOST", (round(15 * scale), round(45 * scale)), font_scale, RED)
    if status:
        _text(out, status, (round(15 * scale), h - round(15 * scale)), 0.6 * scale, WHITE)
    return out
