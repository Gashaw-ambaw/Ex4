"""All simulator numbers in one place. The normal car is ESTIMATE; real_car_params() is the car as measured so far."""

import math
from dataclasses import dataclass, replace


@dataclass(frozen=True)
class SimParams:
    # Mat (USER: product size) and texture resolution.
    track_w_cm: float = 152.0
    track_h_cm: float = 101.0
    px_per_cm: int = 10
    # Camera: FITTED on the start frame of a real K6 video. The real car measured pitch -2.3 (src/world/car.py); to be re-fitted.
    cam_height_cm: float = 3.3
    cam_pitch_deg: float = -0.7
    cam_fov_deg: float = 98.2
    lens_k1: float = 0.37  # barrel distortion
    img_w: int = 640
    img_h: int = 360
    # Car: ESTIMATE until measured on the real car.
    wheelbase_cm: float = 4.5  # ESTIMATE from a photo of another model (Wltoys 6405, 3.8-5.0 cm); the car is a Telecar FPV 6401, check on the car; agreed with A 2026-12-08
    max_steer_deg: float = 30.0
    speed_max_cm_s: float = 60.0
    cmd_delay_ms: int = 100  # D8 bound for camera-to-motor delay
    control_hz: int = 20  # heartbeat of the lecturer's car-control code
    # Real-car effects, all off (0) in the normal car. real_car_params() turns them on.
    steer_dead_zone: float = 0.0  # wheel points around 50 that do not turn the car
    turn_speed_loss: float = 0.0  # part of the speed lost at full lock (0..1)
    speed_tau_up_s: float = 0.0  # time constant of speeding up, seconds
    speed_tau_down_s: float = 0.0  # time constant of slowing down (the car has no brake)
    # Image look: ESTIMATE, tuned against real K6 video.
    blur_sigma: float = 0.8
    exposure: float = 0.9
    gamma: float = 1.8
    noise_sigma: float = 4.0
    supersample: int = 2
    seed: int = 1


def steer_deg_for_radius(wheelbase_cm: float, radius_cm: float) -> float:
    """The full-lock wheel angle that drives a circle of this radius (bicycle model)."""
    return math.degrees(math.atan(wheelbase_cm / radius_cm))


def real_car_params(base: SimParams | None = None) -> SimParams:
    """The base settings with the car changed to behave like the real one."""
    p = base or SimParams()
    return replace(
        p,
        max_steer_deg=steer_deg_for_radius(p.wheelbase_cm, 12.0),  # MEASURED by A 2026-12-10 (10-15 cm at 0x96)
        cmd_delay_ms=250,  # MEASURED by A on the 2026-12-09 races (0.2-0.3 s)
        steer_dead_zone=10.0,  # MEASURED by A to the left; the right side is an ESTIMATE
        turn_speed_loss=0.12,  # ESTIMATE from A's scratch benchmark; to be measured (straight vs full lock)
        speed_tau_up_s=0.3,  # ESTIMATE from A's scratch benchmark
        speed_tau_down_s=0.6,  # ESTIMATE from A's scratch benchmark
    )
