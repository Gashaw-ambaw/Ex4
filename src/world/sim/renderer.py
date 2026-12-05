"""Camera renderer: draws what the car camera sees on a flat mat (pinhole + barrel distortion, K6 look)."""

from __future__ import annotations

import math

import cv2
import numpy as np

from .params import SimParams

FLOOR_BEYOND_BGR = (105, 135, 150)  # carpet outside the mat, ESTIMATE
WALL_BGR = (140, 175, 195)  # beige wall above the horizon, ESTIMATE
FADE_START_CM, FADE_LEN_CM = 60.0, 60.0  # far floor fades to the carpet colour


class Renderer:
    """The floor point behind every camera pixel is computed once; each frame is one remap plus the camera look."""

    def __init__(self, params: SimParams, mat: np.ndarray) -> None:
        self.p = params
        self.mat = mat
        self.rng = np.random.default_rng(params.seed)
        w, h, ss = params.img_w, params.img_h, params.supersample
        fx = (w / 2) / math.tan(math.radians(params.cam_fov_deg) / 2)
        u, v = np.meshgrid((np.arange(w * ss) + 0.5) / ss - 0.5, (np.arange(h * ss) + 0.5) / ss - 0.5)
        xd, yd = (u - w / 2) / fx, (v - h / 2) / fx
        k = 1 + params.lens_k1 * (xd**2 + yd**2)
        xn, yn = xd * k, yd * k
        pitch = math.radians(params.cam_pitch_deg)
        rz = -math.sin(pitch) - yn * math.cos(pitch)
        self._floor = rz < -1e-6
        t = np.where(self._floor, params.cam_height_cm / np.maximum(-rz, 1e-6), 0)
        self._forward = (t * (math.cos(pitch) - yn * math.sin(pitch))).astype(np.float32)  # cm ahead of the car
        self._right = (t * xn).astype(np.float32)  # cm to the right of the car
        self._far = np.clip((t - FADE_START_CM) / FADE_LEN_CM, 0, 1)[..., None].astype(np.float32)

    def render(self, x: float, y: float, th: float, effects: bool = True) -> np.ndarray:
        """BGR uint8 frame for a car at (x, y) cm facing th radians (0 = towards +x)."""
        p = self.p
        x, y, th = float(x), float(y), float(th)
        c, s = math.cos(th), math.sin(th)
        scale = p.px_per_cm
        map_x = ((x + self._forward * c - self._right * s) * scale).astype(np.float32)
        map_y = ((y + self._forward * s + self._right * c) * scale).astype(np.float32)
        img = cv2.remap(self.mat, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                        borderValue=FLOOR_BEYOND_BGR).astype(np.float32)
        img = img * (1 - self._far) + np.array(FLOOR_BEYOND_BGR, np.float32) * self._far
        img[~self._floor] = WALL_BGR
        img = cv2.resize(img, (p.img_w, p.img_h), interpolation=cv2.INTER_AREA)
        if effects:
            img = 255 * (img / 255) ** p.gamma * p.exposure
            if p.blur_sigma > 0:
                img = cv2.GaussianBlur(img, (0, 0), p.blur_sigma)
            img = img + self.rng.normal(0, p.noise_sigma, img.shape)
        return np.clip(img, 0, 255).astype(np.uint8)
