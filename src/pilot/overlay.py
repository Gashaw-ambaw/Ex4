"""Draw the pilot's decision on a camera image (R13, R14, SRS FR-08): yellow path + wheel/speed text."""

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
    """Return a copy of ``image`` with the yellow path, "Wheel: NN%", "Speed: NN%" and a status line (and the red road
    edges when ``output`` carries them, see ``PilotOutputWithEdges``)."""
    out = image.copy()
    h, w = out.shape[:2]
    scale = w / 848  # 1.0 for the 848x478 FPV videos

    for edge in getattr(output, "edges", ()):  # solid road edges (real-car profile only): red, under the yellow line
        if len(edge) >= 2:
            pts = np.array(edge, dtype=np.int32).reshape(-1, 1, 2)
            cv2.polylines(out, [pts], False, RED, max(2, round(4 * scale)), cv2.LINE_AA)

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
        _status_line(out, status, scale)
    return out


def _status_line(img: np.ndarray, text: str, scale: float) -> None:
    """Small debug line bottom-left: plain white text on a dark box (an outline makes small text unreadable)."""
    h, w = img.shape[:2]
    font_scale = max(0.35, 0.55 * scale)
    thick = 1
    (tw, th), base = cv2.getTextSize(text, FONT, font_scale, thick)
    if tw > w - 20:  # too long for one line: shrink to fit
        font_scale *= (w - 20) / tw
        (tw, th), base = cv2.getTextSize(text, FONT, font_scale, thick)
    pad = max(3, round(5 * scale))
    x, y = round(10 * scale), h - round(10 * scale) - base
    x0, y0, x1, y1 = x - pad, y - th - pad, x + tw + pad, y + base + pad
    box = img[max(0, y0) : min(h, y1), max(0, x0) : min(w, x1)]
    box[:] = (box * 0.35).astype(np.uint8)  # darken the background (semi-transparent box)
    cv2.putText(img, text, (x, y), FONT, font_scale, WHITE, thick, cv2.LINE_AA)
