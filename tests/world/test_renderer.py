"""Tests for the camera renderer: image format, repeatability, floor geometry, speed."""

import dataclasses
import math
import time

import numpy as np

from src.world.sim.params import SimParams
from src.world.sim.renderer import Renderer

P = SimParams()
PX = P.px_per_cm


def synthetic_mat(bands=()):
    """60 x 40 cm dark mat. bands: (x0, x1, y0, y1) in cm drawn white."""
    mat = np.full((40 * PX, 60 * PX, 3), 40, np.uint8)
    for x0, x1, y0, y1 in bands:
        mat[int(y0 * PX) : int(y1 * PX), int(x0 * PX) : int(x1 * PX)] = 255
    return mat


def expected_row(forward_cm, p=P):
    """Image row of the floor point straight ahead, from the pinhole + barrel model, solved independently."""
    pitch = math.radians(p.cam_pitch_deg)
    a = forward_cm * math.cos(pitch) + p.cam_height_cm * math.sin(pitch)
    b = -forward_cm * math.sin(pitch) + p.cam_height_cm * math.cos(pitch)
    yn = b / a
    yd = yn
    for _ in range(50):  # Newton: yn = yd * (1 + k1 * yd^2)
        yd -= (yd * (1 + p.lens_k1 * yd * yd) - yn) / (1 + 3 * p.lens_k1 * yd * yd)
    fx = (p.img_w / 2) / math.tan(math.radians(p.cam_fov_deg) / 2)
    return p.img_h / 2 + yd * fx


def bright_rows_and_cols(img):
    ys, xs = np.where(img.min(axis=2) > 200)
    return ys, xs


def test_image_has_the_camera_shape_and_type():
    img = Renderer(P, synthetic_mat()).render(10.0, 20.0, 0.0)
    assert img.shape == (P.img_h, P.img_w, 3) and img.dtype == np.uint8


def test_same_pose_and_seed_give_the_same_image():
    a = Renderer(P, synthetic_mat()).render(10.0, 20.0, 0.0)
    b = Renderer(P, synthetic_mat()).render(10.0, 20.0, 0.0)
    assert np.array_equal(a, b)


def test_numpy_scalars_are_accepted_as_pose():
    img = Renderer(P, synthetic_mat()).render(np.float64(10.0), np.float64(20.0), np.float64(0.1))
    assert img.shape == (P.img_h, P.img_w, 3)


def test_a_band_across_the_floor_appears_on_the_row_the_camera_model_predicts():
    cam_x, band_at = 10.0, 25.0  # band 15 cm ahead of the camera
    mat = synthetic_mat(bands=[(band_at, band_at + 1.0, 0, 40)])
    img = Renderer(P, mat).render(cam_x, 20.0, 0.0, effects=False)
    ys, xs = bright_rows_and_cols(img[:, P.img_w // 2 - 5 : P.img_w // 2 + 5])
    assert len(ys) > 0
    assert abs(ys.mean() - expected_row(band_at + 0.5 - cam_x)) <= 2.0


def test_something_on_the_right_of_the_car_appears_right_of_the_image_centre():
    mat = synthetic_mat(bands=[(25, 27, 28, 30)])  # 8-10 cm to the right (+y) of the camera line y = 20
    img = Renderer(P, mat).render(10.0, 20.0, 0.0, effects=False)
    ys, xs = bright_rows_and_cols(img)
    assert len(xs) > 0 and xs.mean() > P.img_w / 2


def test_turning_the_car_moves_the_scene():
    mat = synthetic_mat(bands=[(25, 26, 0, 40)])
    r = Renderer(P, mat)
    a = r.render(10.0, 20.0, 0.0, effects=False)
    b = r.render(10.0, 20.0, 0.3, effects=False)
    assert np.abs(a.astype(int) - b.astype(int)).mean() > 1.0


def test_above_the_horizon_is_a_plain_wall():
    img = Renderer(P, synthetic_mat()).render(10.0, 20.0, 0.0, effects=False)
    assert img[:20].std(axis=(0, 1)).max() < 1.0  # per colour channel


def test_a_frame_renders_fast_enough_for_the_control_loop():
    r = Renderer(dataclasses.replace(P), synthetic_mat())
    r.render(10.0, 20.0, 0.0)
    best = min(_timed(r) for _ in range(3))
    # Limit 1.0 s (ESTIMATE, about 2x the slowest of 30 idle renders, MEASURED 2026-12-10: min 0.18, median 0.25, max 0.44 s).
    # The old 0.3 s was too close to the normal time and failed when the laptop was busy; this still catches a big slowdown.
    assert best < 1.0


def _timed(r):
    t0 = time.perf_counter()
    r.render(10.0, 20.0, 0.0)
    return time.perf_counter() - t0
