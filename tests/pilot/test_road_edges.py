"""Solid road edges (2026-12-11, races 10-17): detection, never chained as dashes, edge safety in the controller.

The synthetic images are drawn ON THE FLOOR with the camera model (white sheet, black dashes, black solid edges),
so "7 cm to the left" really is 7 cm for the detector and the controller.
"""

from __future__ import annotations

import time

import cv2
import numpy as np
import pytest

from src.common import Command, PilotOutput
from src.pilot.controller import ControllerConfig, LaneController, edge_follow_path, nearest_edge
from src.pilot.ground import CameraModel
from src.pilot.lane_detector import LaneDetector, LaneDetectorConfig, LaneEstimate
from src.pilot.lane_pilot import (
    REAL_CAR_CONTROL,
    REAL_CAR_DETECTOR,
    LanePilot,
    LanePilotConfig,
    PilotOutputWithEdges,
    real_car_config,
)
from src.pilot.overlay import RED, draw_overlay

W, H = 848, 478
CAM = CameraModel()
EDGES = LaneDetectorConfig(edge_detection=True)
WHITE, BLACK = 220, 30


def _sheet() -> np.ndarray:
    img = np.full((H, W, 3), WHITE, np.uint8)
    horizon = CAM.to_pixel(400.0, 0.0, W, H)[1]
    img[: int(horizon) + 2] = (60, 90, 120)  # the room beyond the sheet
    return img


def _strip(img: np.ndarray, r: float, f0: float, f1: float, width: float, grey: int) -> None:
    """A straight floor strip at ``r`` cm to the right, from ``f0`` to ``f1`` cm ahead, ``width`` cm wide."""
    fs = np.linspace(f0, f1, max(2, int((f1 - f0) / 1.0) + 1))
    for a, b in zip(fs, fs[1:]):
        quad = [CAM.to_pixel(a, r - width / 2, W, H), CAM.to_pixel(b, r - width / 2, W, H),
                CAM.to_pixel(b, r + width / 2, W, H), CAM.to_pixel(a, r + width / 2, W, H)]
        cv2.fillPoly(img, [np.array(quad, np.int32)], (grey, grey, grey), cv2.LINE_AA)


def _dashes(img: np.ndarray, r: float, start: float = 5.0, end: float = 60.0, length: float = 6.0,
            gap: float = 6.0) -> None:
    f = start
    while f < end:
        _strip(img, r, f, f + length, 2.0, BLACK)
        f += length + gap


def road(left: float = -7.0, right: float = 7.0) -> np.ndarray:
    """Straight road: dashes on the car's axis, solid black edges at ``left`` / ``right`` cm."""
    img = _sheet()
    _dashes(img, 0.0)
    for r in (left, right):
        if r is not None:
            _strip(img, r, 4.0, 70.0, 1.2, BLACK)
    return img


def _lateral_near(est: LaneEstimate, lo: float = 8.0, hi: float = 20.0) -> list[float]:
    return [r for line in est.edges_ground for f, r in line if lo <= f <= hi]


# ---------------------------------------------------------------- detection
def test_edges_found_on_both_sides_and_dashes_still_followed() -> None:
    est = LaneDetector(EDGES).detect(road())
    assert est.found and est.x_at_row(0.85 * H) == pytest.approx(W / 2, abs=25)
    near = _lateral_near(est)
    assert any(r == pytest.approx(-7.0, abs=1.5) for r in near)
    assert any(r == pytest.approx(7.0, abs=1.5) for r in near)
    assert est.edges and all(len(line) >= 2 for line in est.edges)
    assert all(abs(x - W / 2) < 60 for x, _ in est.dashes)  # no chained "dash" on an edge


def test_edges_off_by_default_and_reported_when_the_line_is_lost() -> None:
    assert LaneDetector().detect(road()).edges == ()
    img = _sheet()
    _strip(img, -7.0, 4.0, 70.0, 1.2, BLACK)  # an edge, no dashes
    est = LaneDetector(EDGES).detect(img)
    assert not est.found and est.edges_ground  # lost, but the edge is still given to the controller


def _broken_line() -> np.ndarray:
    """A solid line broken into dash-sized black pieces joined by faint grey links (a far, blurred edge line)."""
    img = _sheet()
    f = 5.0
    while f < 60.0:
        _strip(img, 1.0, f, f + 6.0, 2.0, BLACK)
        _strip(img, 1.0, f + 6.0, f + 9.0, 2.0, 185)  # faint link: below the dash mask, above the loose one
        f += 9.0
    return img


def test_broken_solid_line_is_not_chained_as_dashes() -> None:
    img = _broken_line()
    before = LaneDetector().detect(img)
    assert before.found and len(before.dashes) >= 3  # documents the failure: the pieces chain like dashes
    est = LaneDetector(EDGES).detect(img)
    assert not est.found and est.edges_ground


def test_dashes_beyond_an_edge_are_not_followed() -> None:
    """Our road: 2 dashes ahead; beyond a solid edge (4 cm right) another road with closer, denser dashes.

    Without edges the chain takes the other road (and even steps across the edge onto our dashes); with edges a
    step across a solid line is forbidden and a chain beyond an edge is penalised: our dashes are followed."""
    img = _sheet()
    _strip(img, 0.0, 14.0, 20.0, 2.0, BLACK)
    _strip(img, 0.0, 24.0, 30.0, 2.0, BLACK)
    _strip(img, 4.0, 4.0, 70.0, 1.2, BLACK)
    _dashes(img, 8.0, start=8.0, end=60.0, length=4.0, gap=4.0)
    x_ours, y = CAM.to_pixel(17.0, 0.0, W, H)
    before = LaneDetector().detect(img)
    assert before.found and any(abs(x - x_ours) > 60 for x, _ in before.dashes)  # documents the failure
    after = LaneDetector(EDGES).detect(img)
    assert after.found and all(abs(x - x_ours) < 15 for x, _ in after.dashes)
    assert after.x_at_row(y) == pytest.approx(x_ours, abs=25)


def test_edge_config_validation() -> None:
    with pytest.raises(ValueError):
        LaneDetectorConfig(edge_detection=True, edge_min_length_cm=0)
    with pytest.raises(ValueError):
        LaneDetectorConfig(edge_detection=True, min_dark_ratio=0.0)


def test_edge_detection_stays_fast_at_1280x720() -> None:
    big = cv2.resize(road(), (1280, 720))
    det = LaneDetector(EDGES)
    det.detect(big)
    t0 = time.perf_counter()
    for _ in range(20):
        det.detect(big)
    assert (time.perf_counter() - t0) / 20 < 0.025  # D8: 50 ms per frame


# ---------------------------------------------------------------- controller
def _pix(floor: list[tuple[float, float]]) -> tuple[tuple[int, int], ...]:
    out = [CAM.to_pixel(f, r, W, H) for f, r in floor]
    return tuple(sorted(((int(round(p[0])), int(round(p[1]))) for p in out if p), key=lambda q: -q[1]))


def _line(r: float, f0: float = 5.0, f1: float = 40.0) -> list[tuple[float, float]]:
    return [(float(f), r) for f in np.linspace(f0, f1, 30)]


def _est(centre_r: float | None, edge_r: float | None) -> LaneEstimate:
    edges = (tuple(_line(edge_r)),) if edge_r is not None else ()
    if centre_r is None:
        return LaneEstimate(False, edges_ground=edges)
    return LaneEstimate(True, _pix(_line(centre_r)), 1.0, edges_ground=edges)


def _run(est: LaneEstimate, n: int = 50, **cfg) -> tuple[list[int], LaneController]:
    ctrl = LaneController(ControllerConfig(**cfg))
    ctrl.set_max_speed(30)
    return [ctrl.update(est, i * 0.04, W, H).wheel for i in range(n)], ctrl


SAFETY = dict(edge_margin_cm=4.0, edge_push_max=12.0, edge_push_rate=40.0)


def test_pure_edge_helpers() -> None:
    assert nearest_edge(((tuple(_line(-3.0)),)), 15.0) == pytest.approx(-3.0)
    assert nearest_edge(((tuple(_line(-3.0, 20.0, 40.0)),)), 15.0) is None  # nothing close ahead
    path = edge_follow_path((tuple(_line(-8.0)),), 6.5, 30.0)
    assert path and all(r == pytest.approx(-1.5, abs=0.1) for _, r in path)  # on the car's side of the edge
    path = edge_follow_path((tuple(_line(9.0)),), 6.5, 30.0)
    assert all(r == pytest.approx(2.5, abs=0.1) for _, r in path)
    assert edge_follow_path((tuple(_line(-8.0, 35.0, 60.0)),), 6.5, 30.0) == []  # edge too far


def test_edge_off_by_default() -> None:
    cfg = ControllerConfig()
    assert cfg.edge_margin_cm is None and cfg.edge_follow_offset_cm is None
    plain, _ = _run(_est(1.0, -2.0))
    none, _ = _run(_est(1.0, None))
    assert plain == none


def test_nudge_is_gentle_bounded_and_rate_limited() -> None:
    est = _est(1.0, -2.0)  # dashes 1 cm right, an edge 2 cm left (inside the 4 cm margin)
    plain, _ = _run(est)
    nudged, ctrl = _run(est, **SAFETY)
    assert nudged[-1] > plain[-1]  # pushed away from the edge (to the right, towards the dashes)
    assert nudged[-1] - plain[-1] <= 12 + 1  # never more than edge_push_max
    assert ctrl.debug.edge_push == pytest.approx(12.0 * (4.0 - 2.0) / 4.0)  # proportional: 6 points
    assert abs(nudged[0] - plain[0]) <= 40.0 * 0.04 + 1  # first frame: at most edge_push_rate x dt


def test_no_nudge_outside_the_margin_or_towards_the_wrong_side() -> None:
    far, _ = _run(_est(1.0, -6.0), **SAFETY)  # edge 6 cm away: outside the margin
    assert far == _run(_est(1.0, -6.0))[0]
    wrong, ctrl = _run(_est(-1.5, -2.0), **SAFETY)  # dashes on the edge's side: never steer past them
    assert wrong == _run(_est(-1.5, -2.0))[0] and ctrl.debug.edge_push == 0.0


def test_edge_follow_when_the_line_is_lost() -> None:
    def lost_wheel(**cfg) -> tuple[int, LaneController]:
        ctrl = LaneController(ControllerConfig(**cfg))
        ctrl.set_max_speed(30)
        t = 0.0
        for _ in range(30):  # a right curve: if lost, the search turns right
            ctrl.update(LaneEstimate(True, _pix([(f, 0.02 * f * f) for f in np.linspace(5, 40, 30)]), 1.0), t, W, H)
            t += 0.04
        for _ in range(25):
            w = ctrl.update(_est(None, -8.0), t, W, H).wheel
            t += 0.04
        return w, ctrl

    search, _ = lost_wheel()
    follow, ctrl = lost_wheel(edge_follow_offset_cm=6.5)
    assert search >= 95  # blind search: full right
    assert 30 < follow < 55 and ctrl.debug.edge_follow and ctrl.state == "SEARCH"  # along the edge, 1.5 cm left


def test_controller_edge_validation() -> None:
    with pytest.raises(ValueError):
        ControllerConfig(edge_margin_cm=0.0)
    with pytest.raises(ValueError):
        ControllerConfig(edge_push_rate=0.0)


# ---------------------------------------------------------------- profile, pilot output, overlay
def test_profile_turns_edges_on_and_default_pilot_output_is_unchanged() -> None:
    cfg = real_car_config(CameraModel(pitch_deg=-2.3))
    assert cfg.detector.edge_detection and REAL_CAR_DETECTOR["edge_detection"]
    assert cfg.controller.edge_margin_cm == REAL_CAR_CONTROL["edge_margin_cm"]
    assert REAL_CAR_CONTROL["edge_push_max"] <= 15  # gentle (Ron, 2026-12-11)
    from src.common import Frame

    frame = Frame(road(), 0, 0.0)
    plain = LanePilot(LanePilotConfig()).process(frame)
    assert type(plain) is PilotOutput
    out = LanePilot(LanePilotConfig(detector=LaneDetectorConfig(edge_detection=True))).process(frame)
    assert isinstance(out, PilotOutput) and isinstance(out, PilotOutputWithEdges) and out.edges


def test_overlay_draws_edges_in_red() -> None:
    img = np.full((H, W, 3), 200, np.uint8)
    out = draw_overlay(img, PilotOutputWithEdges(Command(50, 30), ((424, 470), (424, 300)), True,
                                                 (((100, 470), (200, 300)),)))
    assert tuple(out[385, 150]) == RED or np.abs(out[380:390, 140:160].astype(int) - RED).sum(axis=2).min() < 30
    plain = draw_overlay(img, PilotOutput(Command(50, 30), ((424, 470), (424, 300)), True))
    assert np.abs(plain[380:390, 140:160].astype(int) - RED).sum(axis=2).min() > 100
