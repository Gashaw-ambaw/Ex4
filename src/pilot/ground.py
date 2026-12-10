"""Image pixel -> point on the floor, from the camera height, pitch, field of view and lens (D37).

The camera is a pinhole with a simple barrel distortion (one coefficient K1), looking forward and
slightly down from ``height_cm`` above a flat floor. The values are the ones fitted on the real K6
video (D37), the same the simulator uses; they only need to be re-fitted if the camera changes.
Everything is relative to the image size, so it works for 640x360 (simulator) and 848x478 (videos).

Result: ``(forward_cm, right_cm)`` from the point of the floor right below the camera
(+forward = ahead of the car, +right = to the car's right), or ``None`` above the horizon.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class CameraModel:
    """Camera mounting and lens (D37, fitted on the real K6 video)."""

    height_cm: float = 3.3  # camera height above the floor
    # Negative = looking slightly up (to_ground: down = sin(pitch) + yn*cos(pitch)). -0.7 is D37's value for
    # the lecturer's K6 videos and the simulator; the real car uses -2.3 (CAR_CAMERA_PITCH_DEG in
    # src/world/car.py, applied by run.py car_pilot).
    pitch_deg: float = -0.7  # negative = looking slightly up
    fov_deg: float = 98.2  # horizontal field of view
    k1: float = 0.37  # barrel distortion

    def to_ground(self, u: float, v: float, width: int, height: int) -> tuple[float, float] | None:
        """Floor point (forward_cm, right_cm) seen at pixel (u, v), or None if the pixel sees no floor."""
        fx = (width / 2.0) / math.tan(math.radians(self.fov_deg) / 2.0)
        xd, yd = (u - width / 2.0) / fx, (v - height / 2.0) / fx
        k = 1.0 + self.k1 * (xd * xd + yd * yd)
        xn, yn = xd * k, yd * k
        pitch = math.radians(self.pitch_deg)
        down = math.sin(pitch) + yn * math.cos(pitch)  # downward part of the viewing ray
        if down <= 1e-6:
            return None  # horizon or above: the ray never meets the floor
        t = self.height_cm / down
        return t * (math.cos(pitch) - yn * math.sin(pitch)), t * xn

    def to_pixel(self, forward_cm: float, right_cm: float, width: int, height: int) -> tuple[float, float] | None:
        """Pixel (u, v) where the floor point (forward_cm, right_cm) appears (inverse of to_ground; tests, drawing)."""
        pitch = math.radians(self.pitch_deg)
        # The floor point is forward_cm ahead, right_cm to the right and height_cm below the camera.
        depth = forward_cm * math.cos(pitch) + self.height_cm * math.sin(pitch)  # along the optical axis
        if depth <= 1e-6:
            return None
        xn, yn = right_cm / depth, (self.height_cm * math.cos(pitch) - forward_cm * math.sin(pitch)) / depth
        xd, yd = xn, yn
        for _ in range(20):  # undo the barrel distortion: xn = xd * (1 + k1 * r^2), solved by iteration
            k = 1.0 + self.k1 * (xd * xd + yd * yd)
            xd, yd = xn / k, yn / k
        fx = (width / 2.0) / math.tan(math.radians(self.fov_deg) / 2.0)
        return width / 2.0 + xd * fx, height / 2.0 + yd * fx
