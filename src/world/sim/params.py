"""All simulator numbers in one place. This is the stock car (ESTIMATE); the measured car is in measured_car.py."""

from dataclasses import dataclass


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
    cam_ahead_cm: float = 0.0  # camera in front of the rear axle (the car: 3.5, ruler); 0 = over the axle
    img_w: int = 640
    img_h: int = 360
    # Car: ESTIMATE until measured on the real car.
    wheelbase_cm: float = 4.5  # ESTIMATE from a photo of another model (Wltoys 6405, 3.8-5.0 cm); the car is a Telecar FPV 6401, check on the car; agreed with A 2026-12-08
    max_steer_deg: float = 30.0
    speed_max_cm_s: float = 60.0
    cmd_delay_ms: int = 100  # D8 bound for camera-to-motor delay
    control_hz: int = 20  # heartbeat of the lecturer's car-control code
    # Optional effects, all off (0) in the stock car.
    steer_dead_zone: float = 0.0  # wheel points around 50 that do not turn the car
    turn_speed_loss: float = 0.0  # part of the speed lost at full lock (0..1)
    speed_tau_up_s: float = 0.0  # time constant of speeding up, seconds
    speed_tau_down_s: float = 0.0  # time constant of slowing down
    # Image look: ESTIMATE, tuned against real K6 video.
    blur_sigma: float = 0.8
    exposure: float = 0.9
    gamma: float = 1.8
    noise_sigma: float = 4.0
    supersample: int = 2
    seed: int = 1
