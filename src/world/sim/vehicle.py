"""Car motion model: kinematic bicycle with a delay between a command and its effect."""

from __future__ import annotations

import math

from .params import SimParams


class Vehicle:
    """Pose (x, y in cm on the mat, th in radians, 0 = towards +x). Wheel 0..100, 50 = straight."""

    def __init__(self, params: SimParams) -> None:
        self.p = params
        self.reset()

    def reset(self, x: float = 0.0, y: float = 0.0, th: float = 0.0) -> None:
        self.x, self.y, self.th = x, y, th
        self._queue: list[tuple[int, int]] = []

    def step(self, wheel: int, speed: int) -> float:
        """Take one command, run the one that is due (stopped while the delay is filling), return speed in cm/s."""
        p = self.p
        dt = 1.0 / p.control_hz
        delay_steps = round(p.cmd_delay_ms / 1000 * p.control_hz)
        self._queue.append((wheel, speed))
        w, sp = self._queue.pop(0) if len(self._queue) > delay_steps else (50, 0)
        steer = math.radians((w - 50) / 50 * p.max_steer_deg)
        v = sp / 100 * p.speed_max_cm_s
        self.x += v * dt * math.cos(self.th)
        self.y += v * dt * math.sin(self.th)
        self.th += v / p.wheelbase_cm * math.tan(steer) * dt
        return v
