"""Tests for the simulator parameters: the estimates stay as agreed until the real car is measured."""

import dataclasses

import pytest

from src.world.sim.params import SimParams


def test_defaults_are_the_agreed_estimates():
    p = SimParams()
    assert (p.wheelbase_cm, p.max_steer_deg, p.speed_max_cm_s, p.cmd_delay_ms) == (4.5, 30.0, 60.0, 100)
    assert (p.cam_height_cm, p.cam_pitch_deg, p.cam_fov_deg, p.lens_k1) == (3.3, -0.7, 98.2, 0.37)
    assert (p.img_w, p.img_h, p.control_hz) == (640, 360, 20)


def test_params_are_frozen():
    with pytest.raises(dataclasses.FrozenInstanceError):
        SimParams().wheelbase_cm = 9.0


def test_replace_makes_a_changed_copy():
    p = dataclasses.replace(SimParams(), max_steer_deg=45.0)
    assert p.max_steer_deg == 45.0 and SimParams().max_steer_deg == 30.0
