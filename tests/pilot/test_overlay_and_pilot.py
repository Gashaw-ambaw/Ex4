"""Overlay drawing and the real-time budget of the pilot with the overlay."""

from __future__ import annotations

import time

import numpy as np

from src.common import Command, Frame, PilotOutput
from src.pilot.overlay import YELLOW, draw_overlay
from src.pilot.lane_pilot import LanePilot
from tests.pilot.pilot_helpers import load


def test_overlay_draws_yellow_path_and_keeps_input() -> None:
    img = np.full((478, 848, 3), 200, np.uint8)
    out = draw_overlay(img, PilotOutput(Command(55, 60), ((400, 470), (420, 300)), True))
    assert out.shape == img.shape and (img == 200).all()
    assert (out == np.array(YELLOW, np.uint8)).all(axis=2).sum() > 500
    assert not (out[:120, 560:] == 200).all()  # text drawn top-right


def test_overlay_lost_line_draws_no_path() -> None:
    img = np.full((478, 848, 3), 200, np.uint8)
    out = draw_overlay(img, PilotOutput(Command(50, 0), (), False))
    assert (out == np.array(YELLOW, np.uint8)).all(axis=2).sum() == 0


def test_real_time_budget_on_real_frame() -> None:
    """D8: >= 20 frames/s and < 100 ms. Full-size frame, detection + overlay, generous margin."""
    frame = Frame(np.ascontiguousarray(np.repeat(np.repeat(load("curve_left_v8_f270"), 2, 0), 2, 1)), 0, 0.0)
    pilot = LanePilot()
    pilot.process(frame)  # warm-up
    n = 30
    t0 = time.perf_counter()
    for _ in range(n):
        draw_overlay(frame.image, pilot.process(frame))
    ms = (time.perf_counter() - t0) * 1000 / n
    assert ms < 25, f"{ms:.1f} ms per frame"
