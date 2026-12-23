"""Tests for the trial detector: Lab colour, dash blobs on the floor, beam search."""

import math

import numpy as np
import pytest

from src.pilot.trial.lab_detector import LabConfig, LabDetector
from tests.pilot.trial_helpers import CAM, SPACING, bend, floor_image, straight


def detector():
    return LabDetector(LabConfig(), CAM)


def near(chain, truth, tol=1.5):
    """Share of chain points that sit on a true dash."""
    return sum(min(math.hypot(f - tf, r - tr) for tf, tr, _ in truth) < tol for f, r in chain) / len(chain)


def test_straight_line_is_followed():
    truth = straight()
    d = detector()
    est = d.detect(floor_image(truth))
    assert est.found and len(d.chain_ground) >= 4
    assert near(d.chain_ground, truth) == 1.0
    assert est.points[0][1] > est.points[-1][1]  # near (bottom) first, then forward


def test_calibrates_after_10_good_frames():
    d = detector()
    image = floor_image(straight())
    for _ in range(9):
        d.detect(image)
    assert not d.calibrated
    d.detect(image)
    assert d.calibrated
    assert d.spacing_cm == pytest.approx(SPACING, abs=0.6)
    assert d.detect(image).found


def test_not_calibrated_without_dashes():
    d = detector()
    image = floor_image([], lines=[[(6, -7), (40, -7)], [(6, 7), (40, 7)]])
    for _ in range(20):
        assert not d.detect(image).found
    assert not d.calibrated


@pytest.mark.parametrize("sheet,ink", [((190, 160, 235), (30, 30, 30)), ((60, 50, 45), (235, 235, 235))],
                         ids=["pink sheet", "dark sheet"])
def test_same_dashes_on_other_sheets(sheet, ink):
    truth = straight()
    white, other = detector(), detector()
    for _ in range(11):
        white.detect(floor_image(truth))
        other.detect(floor_image(truth, sheet=sheet, ink=ink))
    assert other.calibrated
    a = white.detect(floor_image(truth)).dashes
    b = other.detect(floor_image(truth, sheet=sheet, ink=ink)).dashes
    assert len(a) == len(b)
    assert all(math.dist(p, q) <= 6 for p, q in zip(a, b))  # 848 px wide: 3 px at the working width of 424


def test_solid_border_is_not_a_dash():
    truth = straight()
    d = detector()
    assert d.detect(floor_image(truth, lines=[[(5, -7), (45, -7)]])).found
    assert all(abs(r) < 2 for _, r in d.chain_ground)
    assert all(abs(r + 7) > 2 for _, r in d.dashes_ground)


@pytest.mark.parametrize("side", [-1, 1], ids=["left", "right"])
def test_chain_follows_a_90_degree_bend(side):
    truth = bend(side)
    d = detector()
    assert d.detect(floor_image(truth)).found
    assert near(d.chain_ground, truth) == 1.0
    assert side * d.chain_ground[-1][1] > 4  # it really went round


def test_chain_bridges_one_missing_dash():
    truth = straight()
    del truth[2]
    d = detector()
    assert d.detect(floor_image(truth)).found
    f = [p[0] for p in d.chain_ground]
    assert f[0] < 8 and f[-1] > 22  # dashes on both sides of the hole (at 15 cm) are in one chain
    assert max(b - a for a, b in zip(f, f[1:])) > 1.5 * SPACING


def test_chain_does_not_jump_to_the_next_road_leg():
    mine, other = straight(), straight(right=14.0, first=9.0)
    d = detector()
    assert d.detect(floor_image(mine + other)).found
    assert all(abs(r) < 3 for _, r in d.chain_ground)


def test_two_blobs_are_not_a_new_line():
    d = detector()
    assert not d.detect(floor_image(straight(count=2))).found


def test_two_dashes_are_enough_for_the_line_already_followed():
    d = detector()
    assert d.detect(floor_image(straight())).found
    assert d.detect(floor_image(straight(count=2))).found


def test_image_is_not_modified():
    image = floor_image(straight())
    copy = image.copy()
    detector().detect(image)
    assert np.array_equal(image, copy)


def test_reset_forgets_the_calibration():
    d = detector()
    for _ in range(11):
        d.detect(floor_image(straight()))
    d.reset()
    assert not d.calibrated


def test_a_line_far_from_the_one_followed_is_not_taken_at_once():
    d = detector()
    assert d.detect(floor_image(straight())).found
    other = floor_image(straight(right=10.0, first=8.0))
    assert not d.detect(other).found
    assert any(d.detect(other).found for _ in range(12))  # it stays: then it is the line
