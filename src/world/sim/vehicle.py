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
        target = self._target_speed(w, sp)
        tau = self._tau(target, sp)
        # No lag (tau 0): the speed follows at once. Otherwise it closes part of the gap each step.
        self.v = target if tau <= 0 else self.v + (target - self.v) * (1 - math.exp(-dt / tau))
        self.x += self.v * dt * math.cos(self.th)
        self.y += self.v * dt * math.sin(self.th)
        self.th += self._yaw_rate(w) * dt
        return self.v

    # The three methods below are what a different car model replaces (see measured_car.py).

    def _lock(self, wheel: int) -> float:
        """0 = straight, 1 = full lock. Nothing turns inside the dead zone; past it linear, so full lock stays full."""
        dz = self.p.steer_dead_zone
        return max(0.0, abs(wheel - 50) - dz) / (50 - dz)

    def _target_speed(self, wheel: int, speed: int) -> float:
        """The speed this command aims for, cm/s. Turned wheels slow the car."""
        return speed / 100 * self.p.speed_max_cm_s * (1 - self.p.turn_speed_loss * self._lock(wheel))

    def _tau(self, target: float, speed: int) -> float:
        """Time constant of the speed lag, seconds. speed is the command (0 = STOP)."""
        return self.p.speed_tau_up_s if target > self.v else self.p.speed_tau_down_s

    def _yaw_rate(self, wheel: int) -> float:
        """Heading change in rad/s at the speed now (bicycle model), + = right."""
        steer = math.radians(math.copysign(self._lock(wheel) * self.p.max_steer_deg, wheel - 50))
        return self.v / self.p.wheelbase_cm * math.tan(steer)
