"""Overlay drawing and placeholder pilot."""

from __future__ import annotations

import time

import numpy as np

from src.common import Command, Frame, PilotOutput
from src.pilot.overlay import YELLOW, draw_overlay
from src.pilot.placeholder_pilot import PlaceholderPilot
from tests.pilot.pilot_helpers import H, W, load, synthetic_track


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


def test_placeholder_pilot_steers_towards_line() -> None:
    pilot = PlaceholderPilot()
    left = pilot.process(Frame(synthetic_track(120), 0, 0.0))
    pilot.reset()
    right = pilot.process(Frame(synthetic_track(300), 1, 0.04))
    assert left.line_found and right.line_found
    assert left.command.wheel < 50 < right.command.wheel
    assert 0 < left.command.speed <= 100


def test_placeholder_pilot_lost_keeps_wheel_and_slows_down() -> None:
    pilot = PlaceholderPilot()
    seen = pilot.process(Frame(synthetic_track(300), 0, 0.0))
    lost = pilot.process(Frame(np.full((H, W, 3), 200, np.uint8), 1, 0.04))
    assert not lost.line_found and lost.path == ()
    assert lost.command.wheel == seen.command.wheel
    assert lost.command.speed < seen.command.speed


def test_real_time_budget_on_real_frame() -> None:
    """D8: >= 20 frames/s and < 100 ms. Full-size frame, detection + overlay, generous margin."""
    frame = Frame(np.ascontiguousarray(np.repeat(np.repeat(load("curve_left_v8_f270"), 2, 0), 2, 1)), 0, 0.0)
    pilot = PlaceholderPilot()
    pilot.process(frame)  # warm-up
    n = 30
    t0 = time.perf_counter()
    for _ in range(n):
        draw_overlay(frame.image, pilot.process(frame))
    ms = (time.perf_counter() - t0) * 1000 / n
    assert ms < 25, f"{ms:.1f} ms per frame"
