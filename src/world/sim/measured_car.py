"""The real car as measured, for `--car real`: its numbers and how it turns and gathers speed.
Source of the numbers: A's overhead videos of 2026-12-13, on A's white sheet (MEASURED unless marked ESTIMATE)."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from src.world.car import (CAR_CAMERA_PITCH_DEG, STEER_CENTER, STEER_LEFT, STEER_RIGHT, THROTTLE_MAX,
                           speed_to_byte)

from .params import SimParams
from .vehicle import Vehicle

# Straight speed in cm/s per throttle byte (+-5 % from run to run).
SPEED_TABLE_BYTES = (0x8E, 0x93, 0x96, 0x99, 0x9A, 0x9B)
SPEED_TABLE_CM_S = (5.0, 16.3, 23.7, 29.3, 31.3, 32.8)  # 0x8E: ESTIMATE, not measured; above 0x9B held (ESTIMATE)
# A wheel point left of 50 is more bytes than one right of 50; the steering numbers below are per right-side point.
LEFT_POINT_SCALE = (STEER_CENTER - STEER_LEFT) / (STEER_RIGHT - STEER_CENTER)
# Turn loss and speed-up lag were measured at 0x93 and from 0x96 up; in between is a straight line (ESTIMATE).
LOW_HIGH_BYTES = (0x93, 0x96)


@dataclass(frozen=True)
class MeasuredParams(SimParams):
    """SimParams with the measured car. The stock steering and speed fields are not used by MeasuredVehicle."""

    wheelbase_cm: float = 4.0  # photo with a bank card, +-10 %
    cam_height_cm: float = 3.4  # measured with the same card
    cam_pitch_deg: float = CAR_CAMERA_PITCH_DEG  # the camera the pilot uses on the car
    cmd_delay_ms: int = 400  # command to first motion in the car video; the motor spin-up is in tau_up
    throttle_max: int = THROTTLE_MAX  # byte at speed 100 %, like `run.py race --throttle-max`
    speed_scale: float = 1.0  # times the speed table: the real car differs from run to run
    steer_trim: float = 4.5  # wheel points: the car's real straight is at wheel 45.5
    steer_dead_band: float = 3.7  # wheel points around the real straight that do not turn the car
    curv_per_point: float = 0.00153  # 1/cm of curvature per wheel point past the dead band, same both sides
    left_full_radius_cm: float = 13.6  # full left, byte 0x30, rear axle: overhead video of 2026-12-24
    turn_loss_low: float = 0.45  # part of the speed lost at full lock, at 0x93 and below
    turn_loss_high: float = 0.20  # the same at 0x96 and above
    tau_up_low_s: float = 0.5  # speed-up time constant at 0x93 and below
    tau_up_high_s: float = 0.2  # the same at 0x96 and above
    tau_stop_s: float = 0.08  # STOP brakes: the car stands within 1-2 cm
    tau_slow_s: float = 0.3  # less throttle without STOP: ESTIMATE, not measured


class MeasuredVehicle(Vehicle):
    """Vehicle (same delay and motion) with the measured steering, speed table and lag."""

    p: MeasuredParams

    def _curvature(self, wheel: int) -> float:
        """1/cm, + = right. Linear past the dead band; left of byte 0x40 the car gains less per byte."""
        p = self.p
        e = p.steer_trim + (wheel - 50) * (LEFT_POINT_SCALE if wheel < 50 else 1.0)
        a = max(0.0, abs(e) - p.steer_dead_band)
        if e >= 0:
            return p.curv_per_point * a
        at_0x40 = 50 - p.steer_trim - p.steer_dead_band  # up to here: as measured on 2026-12-13
        at_full = 50 * LEFT_POINT_SCALE - p.steer_trim - p.steer_dead_band
        return -float(np.interp(a, (0.0, at_0x40, at_full),
                                (0.0, p.curv_per_point * at_0x40, 1.0 / p.left_full_radius_cm)))

    def _by_byte(self, speed: int, low: float, high: float) -> float:
        """A value measured at low and at high throttle, read for the byte this speed sends."""
        return float(np.interp(speed_to_byte(speed, self.p.throttle_max), LOW_HIGH_BYTES, (low, high)))

    def _target_speed(self, wheel: int, speed: int) -> float:
        if speed <= 0:
            return 0.0
        p = self.p
        straight = float(np.interp(speed_to_byte(speed, p.throttle_max), SPEED_TABLE_BYTES, SPEED_TABLE_CM_S))
        curv = self._curvature(wheel)
        # f = share of this side's full lock (the trim makes the two sides different). The loss grows with f squared.
        full_lock_points = 50 + math.copysign(p.steer_trim, curv) - p.steer_dead_band
        f = min(1.0, abs(curv) / (p.curv_per_point * full_lock_points))  # loss past byte 0x40: not measured, held
        return p.speed_scale * straight * (1 - self._by_byte(speed, p.turn_loss_low, p.turn_loss_high) * f * f)

    def _tau(self, target: float, speed: int) -> float:
        p = self.p
        if speed <= 0:
            return p.tau_stop_s
        if target > self.v:
            return self._by_byte(speed, p.tau_up_low_s, p.tau_up_high_s)
        return p.tau_slow_s

    def _yaw_rate(self, wheel: int) -> float:
        return self.v * self._curvature(wheel)
