"""Car motion model: kinematic bicycle with a command delay, and optional real-car effects (see SimParams)."""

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
        self.v = 0.0  # speed now, cm/s

    def step(self, wheel: int, speed: int) -> float:
        """Take one command, run the one that is due (stopped while the delay is filling), return speed in cm/s."""
        p = self.p
        dt = 1.0 / p.control_hz
        delay_steps = round(p.cmd_delay_ms / 1000 * p.control_hz)
        self._queue.append((wheel, speed))
        w, sp = self._queue.pop(0) if len(self._queue) > delay_steps else (50, 0)
        d = w - 50
        # 0 = straight, 1 = full lock. Nothing turns inside the dead zone; past it linear, so full lock stays full.
        lock = max(0.0, abs(d) - p.steer_dead_zone) / (50 - p.steer_dead_zone)
        steer = math.radians(math.copysign(lock * p.max_steer_deg, d))
        target = sp / 100 * p.speed_max_cm_s * (1 - p.turn_speed_loss * lock)  # turned wheels slow the car
        tau = p.speed_tau_up_s if target > self.v else p.speed_tau_down_s
        # No lag (tau 0): the speed follows at once. Otherwise it closes part of the gap each step.
        self.v = target if tau <= 0 else self.v + (target - self.v) * (1 - math.exp(-dt / tau))
        self.x += self.v * dt * math.cos(self.th)
        self.y += self.v * dt * math.sin(self.th)
        self.th += self.v / p.wheelbase_cm * math.tan(steer) * dt
        return self.v
