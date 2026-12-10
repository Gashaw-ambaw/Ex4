"""Controller tests with synthetic lane estimates (deterministic, no images) + LanePilot on real frames."""

from __future__ import annotations

import math
import statistics
import time

import numpy as np
import pytest

from src.common import Frame
from src.pilot.controller import FOLLOW, RETRY, SEARCH, STOPPED, ControllerConfig, LaneController
from src.pilot.lane_detector import LaneEstimate
from src.pilot.lane_pilot import LanePilot
from tests.pilot.pilot_helpers import load, synthetic_track

W, H = 848, 478
DT = 0.04  # 25 fps
LOST = LaneEstimate(False)


def path(x0: float = W / 2, curve: float = 0.0, slope: float = 0.0, conf: float = 1.0) -> LaneEstimate:
    """Path from the bottom of the image upwards: x = x0 + slope*u + curve*u^2 (u = rows above the bottom)."""
    pts = []
    for u in np.linspace(0, 0.5 * H, 20):
        pts.append((int(round(x0 + slope * u + curve * u * u)), int(round(H - 1 - u))))
    return LaneEstimate(True, tuple(pts), conf)


def run(ctrl: LaneController, est: LaneEstimate, n: int, t0: float = 0.0, dt: float = DT):
    """Feed the same estimate n times; return the list of commands and the next timestamp."""
    cmds = [ctrl.update(est, t0 + i * dt, W, H) for i in range(n)]
    return cmds, t0 + n * dt


def settled(est: LaneEstimate, config: ControllerConfig | None = None, n: int = 75):
    ctrl = LaneController(config)
    cmds, _ = run(ctrl, est, n)
    return cmds[-1], ctrl


def test_straight_centred_line_goes_straight() -> None:
    cmd, ctrl = settled(path())
    assert cmd.wheel == 50
    assert cmd.speed == pytest.approx(60, abs=1)  # full max speed on a straight, confident line
    assert ctrl.state == FOLLOW


@pytest.mark.parametrize(("x0", "side"), [(W / 2 - 150, -1), (W / 2 + 150, +1)])
def test_line_offset_steers_towards_it(x0: float, side: int) -> None:
    cmd, _ = settled(path(x0))
    assert side * (cmd.wheel - 50) > 5  # line on the left -> wheel < 50, on the right -> wheel > 50


@pytest.mark.parametrize(("curve", "side"), [(-0.004, -1), (+0.004, +1)])
def test_curves_steer_into_the_curve_and_slow_down(curve: float, side: int) -> None:
    straight, _ = settled(path())
    cmd, ctrl = settled(path(curve=curve))
    assert side * (cmd.wheel - 50) > 15
    assert cmd.speed < straight.speed
    assert ctrl.debug.bend > 0.2


def test_sharp_curve_saturates_but_stays_in_range() -> None:
    cmd, _ = settled(path(curve=-0.02))
    assert cmd.wheel <= 10
    assert cmd.speed >= ControllerConfig().min_speed - 1  # still moving while the line is seen


def test_wheel_change_is_rate_limited_per_second_not_per_frame() -> None:
    cfg = ControllerConfig()
    for dt in (0.02, 0.04, 0.1):
        ctrl = LaneController(cfg)
        run(ctrl, path(), 10, dt=dt)
        before = ctrl.update(path(), 10 * dt, W, H).wheel
        after = ctrl.update(path(x0=W - 1, curve=0.01), 11 * dt, W, H).wheel
        assert abs(after - before) <= math.ceil(cfg.max_wheel_rate * dt) + 1


def test_time_gap_is_clipped() -> None:
    ctrl = LaneController()
    run(ctrl, path(), 5)
    w0 = ctrl.update(path(), 0.2, W, H).wheel
    w1 = ctrl.update(path(x0=W - 1, curve=0.01), 10.0, W, H).wheel  # 10 s gap: treated as max_dt
    assert abs(w1 - w0) <= ControllerConfig().max_wheel_rate * ControllerConfig().max_dt + 1


def test_speed_ramps_up_gradually_from_stop() -> None:
    ctrl = LaneController()
    cmds, _ = run(ctrl, path(), 30)
    speeds = [c.speed for c in cmds]
    assert speeds[0] <= 3
    assert all(b >= a for a, b in zip(speeds, speeds[1:]))
    assert max(b - a for a, b in zip(speeds, speeds[1:])) <= ControllerConfig().accel * DT + 1


@pytest.mark.parametrize(("x0", "curve", "side"), [(W / 2 + 60, 0.004, +1), (W / 2 - 60, -0.004, -1)])
def test_lost_line_searches_towards_its_side_slowly(x0: float, curve: float, side: int) -> None:
    cfg = ControllerConfig()
    ctrl = LaneController(cfg)
    cmds, t = run(ctrl, path(x0=x0, curve=curve), 75)
    seen = cmds[-1]
    lost, t = run(ctrl, LOST, int(0.8 / DT), t0=t)
    assert ctrl.state == SEARCH
    # the wheel turns further towards the side where the line went (at least search_turn from 50)
    assert all(side * (c.wheel - 50) >= side * (seen.wheel - 50) for c in lost)
    assert side * (lost[-1].wheel - 50) >= cfg.search_turn - 1
    assert all(b.speed <= a.speed for a, b in zip(lost, lost[1:]))  # never speeds up while searching
    assert 0 < lost[-1].speed <= cfg.search_speed  # slow, but still moving during the search


def test_search_timeout_stops_the_car() -> None:
    cfg = ControllerConfig()
    ctrl = LaneController(cfg)
    _, t = run(ctrl, path(curve=0.004), 75)
    lost, _ = run(ctrl, LOST, int((cfg.search_s + 1.0) / DT), t0=t)
    times = [(i + 1) * DT for i in range(len(lost))]
    assert all(c.speed > 0 for c, s in zip(lost, times) if s < cfg.search_s - DT)
    assert all(c.speed == 0 for c, s in zip(lost, times) if s >= cfg.search_s + 1e-9)
    assert ctrl.state == STOPPED


def test_short_gap_recovers_without_stopping() -> None:
    ctrl = LaneController()
    _, t = run(ctrl, path(), 50)
    lost, t = run(ctrl, LOST, 3, t0=t)
    assert ctrl.state == SEARCH and lost[-1].speed > 0
    back, _ = run(ctrl, path(), 40, t0=t)
    assert ctrl.state == FOLLOW
    assert back[-1].speed == pytest.approx(60, abs=1)
    assert all(b.speed - a.speed <= ControllerConfig().accel * DT + 1 for a, b in zip(back, back[1:]))


def test_brief_detections_do_not_restart_the_search_timer() -> None:
    cfg = ControllerConfig()
    ctrl = LaneController(cfg)
    _, t = run(ctrl, path(curve=0.004), 50)
    # lost 60 % of search_s, one false detection, lost again: the search still ends ~search_s after the first loss
    first = int(0.6 * cfg.search_s / DT)
    _, t = run(ctrl, LOST, first, t0=t)
    _, t = run(ctrl, path(), 1, t0=t)
    _, t = run(ctrl, LOST, int(cfg.search_s / DT) - first + 2, t0=t)
    assert ctrl.state == STOPPED


def test_one_false_detection_does_not_flip_the_search_side() -> None:
    ctrl = LaneController()
    _, t = run(ctrl, path(x0=W / 2 - 60, curve=-0.004), 75)  # line going left
    _, t = run(ctrl, LOST, 2, t0=t)
    _, t = run(ctrl, path(x0=W - 50, curve=0.01), 1, t0=t)  # one odd detection far right
    lost, _ = run(ctrl, LOST, 10, t0=t)
    assert lost[-1].wheel <= 50 - ControllerConfig().search_turn + 1  # still searching on the left


def _stop(ctrl: LaneController) -> float:
    _, t = run(ctrl, path(), 30)
    _, t = run(ctrl, LOST, int((ctrl.config.search_s + 0.5) / DT), t0=t)
    assert ctrl.state == STOPPED
    return t


def test_no_restart_on_one_or_two_frames() -> None:
    ctrl = LaneController()
    t = _stop(ctrl)
    for n in (1, 2):
        flash, t = run(ctrl, path(), n, t0=t)
        lost, t = run(ctrl, LOST, 3, t0=t)
        assert all(c.speed == 0 for c in flash + lost) and ctrl.state == STOPPED


def test_restart_after_stable_line_with_gentle_ramp() -> None:
    cfg = ControllerConfig()
    ctrl = LaneController(cfg)
    t = _stop(ctrl)
    cmds, _ = run(ctrl, path(), int(1.5 / DT), t0=t)
    times = [i * DT for i in range(len(cmds))]  # time since the line came back
    assert all(c.speed == 0 for c, s in zip(cmds, times) if s < cfg.resume_s - 1e-9)
    moving = [c.speed for c in cmds if c.speed > 0]
    assert moving and moving[0] <= cfg.restart_speed + cfg.accel * DT + 1  # starts low
    assert all(b - a <= cfg.accel * DT + 1 for a, b in zip(moving, moving[1:]))  # gentle ramp
    assert ctrl.state == FOLLOW


def test_latch_stop_option_needs_reset() -> None:
    latched = LaneController(ControllerConfig(latch_stop=True))
    t = _stop(latched)
    after, _ = run(latched, path(), 50, t0=t)
    assert all(c.speed == 0 for c in after) and latched.state == STOPPED
    latched.reset()
    assert run(latched, path(), 5)[0][-1].speed > 0


def test_low_confidence_is_slower() -> None:
    sure, _ = settled(path(conf=1.0))
    unsure, _ = settled(path(conf=0.25))
    assert unsure.speed < sure.speed
    assert unsure.speed >= ControllerConfig().min_speed - 1


def test_max_speed_can_change_at_runtime_and_is_clamped() -> None:
    ctrl = LaneController()
    ctrl.set_max_speed(30)
    cmds, t = run(ctrl, path(), 75)
    assert cmds[-1].speed == 30
    ctrl.set_max_speed(500)
    assert ctrl.max_speed == 100
    ctrl.set_max_speed(0)
    cmds, _ = run(ctrl, path(), 50, t0=t)
    assert cmds[-1].speed == 0  # cap 0 = stop, never reverse


def test_commands_always_in_range_on_random_inputs() -> None:
    rng = np.random.default_rng(0)
    ctrl = LaneController(ControllerConfig(lookahead_cm=3.0, max_steer_deg=5.0, jump_cm=1000.0))
    t = 0.0
    for _ in range(500):
        t += float(rng.uniform(0.0, 0.3))
        if rng.random() < 0.2:
            est = LOST
        else:
            pts = tuple((int(x), int(y)) for x, y in zip(rng.integers(0, W, 5), sorted(rng.integers(0, H, 5))[::-1]))
            est = LaneEstimate(True, pts, float(rng.random()))
        cmd = ctrl.update(est, t, W, H)
        assert 0 <= cmd.wheel <= 100 and 0 <= cmd.speed <= 100


def test_wheel_limits_and_bad_config() -> None:
    cmd, _ = settled(path(curve=0.02), ControllerConfig(wheel_min=20, wheel_max=80))
    assert cmd.wheel <= 80
    with pytest.raises(ValueError):
        ControllerConfig(wheel_min=60)
    with pytest.raises(ValueError):
        ControllerConfig(min_speed=80, max_speed=50)


def test_reset_clears_state() -> None:
    ctrl = LaneController()
    _, t = run(ctrl, path(curve=0.01), 50)
    run(ctrl, LOST, 40, t0=t)
    ctrl.reset()
    assert ctrl.state == FOLLOW
    first = ctrl.update(path(), 0.0, W, H)
    assert first.wheel == 50 and first.speed <= 3


# ---------------------------------------------------------------- LanePilot (detector + controller)
def _drive(pilot: LanePilot, image: np.ndarray, n: int = 30):
    out = None
    for i in range(n):
        out = pilot.process(Frame(image, i, i * DT))
    return out


@pytest.mark.parametrize(
    ("name", "side"),
    [("curve_left_v8_f270", -1), ("curve_left_v4_f204", -1), ("curve_right_v5_f1023", +1), ("curve_right_v6_f222", +1)],
)
def test_lane_pilot_real_curves(name: str, side: int) -> None:
    out = _drive(LanePilot(), load(name))
    assert out.line_found and len(out.path) >= 2
    # > 5, not more: in 8:270 the line is still under the right half of the car (the human drove left of
    # it), which pure pursuit partly cancels against the left bend ahead (wheel 41, target 1.6 cm left)
    assert side * (out.command.wheel - 50) > 5
    assert 0 < out.command.speed < 60  # slower than on a straight


def test_lane_pilot_restarts_after_a_long_loss_on_real_frames() -> None:
    # Real race 2026-12-09: lost line -> stopped -> never moved again. Now: line back after 12 s -> drives.
    pilot = LanePilot()
    pilot.set_max_speed(50)
    out = _drive(pilot, load("straight_v7_f0"))
    i0 = 30
    speeds = []
    for i in range(i0, i0 + int(12.0 / DT)):
        speeds.append(pilot.process(Frame(load("no_line_v5_f1076"), i, i * DT)).command.speed)
    assert 0 in speeds and max(speeds[-int(4.0 / DT):]) > 0  # stopped for safety, but retry steps go on
    i0 += len(speeds)
    for i in range(i0, i0 + int(1.5 / DT)):
        out = pilot.process(Frame(load("straight_v7_f0"), i, i * DT))
    assert out.line_found and out.command.speed > 0 and pilot.controller.state == FOLLOW


def test_lane_pilot_real_straight_and_lost() -> None:
    pilot = LanePilot()
    out = _drive(pilot, load("straight_v7_f0"))
    assert out.line_found and 50 <= out.command.wheel <= 75  # line slightly right of the car (left lane)
    assert out.command.speed >= 40
    n_lost = int((pilot.controller.config.search_s + 0.6) / DT)
    for i in range(30, 30 + n_lost):  # without the line: search, then automatic stop
        lost = pilot.process(Frame(load("no_line_v5_f1076"), i, i * DT))
    assert not lost.line_found and lost.path == () and lost.command.speed == 0


def test_lane_pilot_synthetic_sides_and_reset() -> None:
    pilot = LanePilot()
    left = _drive(pilot, synthetic_track(120), 20)
    pilot.reset()
    right = _drive(pilot, synthetic_track(300), 20)
    assert left.command.wheel < 50 < right.command.wheel
    pilot.reset()
    first = pilot.process(Frame(synthetic_track(212), 0, 0.0))
    assert first.command.speed <= 3  # starts from standstill after reset
    pilot.set_max_speed(20)
    assert pilot.controller.max_speed == 20


def test_lane_pilot_budget() -> None:
    """D8 (>= 20 frames/s): median time of one full-size frame through detection + control < 50 ms.

    Each frame is timed separately and the median is checked, so one slow frame on a busy machine
    (seen on the teammate's Windows laptop) cannot fail the test. Typical value: about 2.4 ms median
    on A's Mac (measured 2026-12-10, 1280x720 frame).
    """
    image = np.ascontiguousarray(np.repeat(np.repeat(load("curve_left_v8_f270"), 2, 0), 2, 1))
    pilot = LanePilot()
    pilot.process(Frame(image, 0, 0.0))  # warm-up: first call is not timed
    times_ms = []
    for i in range(1, 31):
        t0 = time.perf_counter()
        pilot.process(Frame(image, i, i * DT))
        times_ms.append((time.perf_counter() - t0) * 1000)
    assert statistics.median(times_ms) < 50



# ---------------------------------------------------------------- pure pursuit on the floor (ground.py)
def floor_path(points_cm, conf: float = 1.0) -> LaneEstimate:
    """A detected path given on the floor: (forward_cm, right_cm) points, drawn into the W x H image."""
    cam = ControllerConfig().camera
    pix = [cam.to_pixel(f, r, W, H) for f, r in points_cm]
    return LaneEstimate(True, tuple((int(round(u)), int(round(v))) for u, v in pix if 0 <= u < W and v < H), conf)


def test_ground_projection_round_trip() -> None:
    cam = ControllerConfig().camera
    for f, r in [(5.0, 0.0), (12.0, -4.0), (30.0, 10.0)]:
        u, v = cam.to_pixel(f, r, W, H)
        assert cam.to_ground(u, v, W, H) == pytest.approx((f, r), abs=1e-3)
    assert cam.to_ground(W / 2, 0, W, H) is None  # above the horizon: no floor


@pytest.mark.parametrize("side", [-1, +1])
def test_line_parallel_beside_the_car_steers_onto_it(side: int) -> None:
    # Regression: the old image-space law balanced offset and (perspective) heading and drove parallel
    # to the line, 6 cm beside it. A straight line 5 cm to the side must clearly pull the car onto it.
    cmd, ctrl = settled(floor_path([(f, side * 5.0) for f in range(5, 50, 2)]))
    assert side * (cmd.wheel - 50) > 10
    assert ctrl.debug.offset == pytest.approx(side * 5.0, abs=0.5)


@pytest.mark.parametrize("side", [-1, +1])
def test_pure_pursuit_drives_the_circle_of_the_line(side: int) -> None:
    # On a circle of radius R tangent to the car, pure pursuit asks for curvature 1/R whatever the target:
    # steering angle atan(wheelbase / R), i.e. wheel 50 + 50 * angle / max_steer.
    cfg, radius = ControllerConfig(), 30.0
    arc = [(radius * math.sin(a), side * radius * (1 - math.cos(a))) for a in np.linspace(0.15, 1.2, 25)]
    cmd, ctrl = settled(floor_path(arc), cfg)
    expected = 50 + side * 50 * math.degrees(math.atan(cfg.wheelbase_cm / radius)) / cfg.max_steer_deg
    assert cmd.wheel == pytest.approx(expected, abs=1.5)
    assert ctrl.debug.heading == pytest.approx(side / radius, rel=0.1)


def test_short_jump_of_the_line_is_ignored() -> None:
    ctrl = LaneController()
    straight = floor_path([(f, 0.0) for f in range(5, 50, 2)])
    cmds, t = run(ctrl, straight, 50)
    jumped = floor_path([(f, 15.0) for f in range(5, 50, 2)])  # kerb 15 cm to the right, two frames
    held, t = run(ctrl, jumped, 2, t0=t)
    assert all(abs(c.wheel - 50) <= 2 for c in held) and ctrl.state == FOLLOW
    back, _ = run(ctrl, straight, 5, t0=t)
    assert back[-1].wheel == 50


def test_lasting_jump_is_accepted_after_the_hold_time() -> None:
    cfg = ControllerConfig()
    ctrl = LaneController(cfg)
    _, t = run(ctrl, floor_path([(f, 0.0) for f in range(5, 50, 2)]), 50)
    moved, _ = run(ctrl, floor_path([(f, 6.0 + f * 0.3) for f in range(5, 50, 2)]), int(1.0 / DT), t0=t)
    assert moved[-1].wheel > 60  # the new line is real (it stayed): followed after jump_hold_s


def test_line_back_after_a_long_loss_drives_again() -> None:
    # Long loss (past the search, into the stop with retry steps), then the line comes back: drive on.
    cfg = ControllerConfig()
    for lost_s in (3.0, cfg.search_s + 1.0, cfg.search_s + cfg.retry_pause_s + 0.2, 20.0):
        ctrl = LaneController(cfg)
        _, t = run(ctrl, path(curve=0.004), 50)
        lost, t = run(ctrl, LOST, int(lost_s / DT), t0=t)
        back, _ = run(ctrl, path(), int(1.5 / DT), t0=t)
        assert ctrl.state == FOLLOW and back[-1].speed > 20, lost_s
        moving = [c.speed for c in back if c.speed > 0]
        assert moving[0] <= max(cfg.restart_speed, cfg.search_speed) + cfg.accel * DT + 1  # restarts slowly...
        assert all(b - a <= cfg.accel * DT + 1 for a, b in zip(moving, moving[1:]))  # ...then a gentle ramp


def test_long_search_keeps_moving_slowly_then_stops_with_retry_steps() -> None:
    cfg = ControllerConfig()
    ctrl = LaneController(cfg)
    _, t = run(ctrl, path(curve=0.004), 75)
    n = int((cfg.search_s + 3 * (cfg.retry_pause_s + cfg.retry_step_s)) / DT)
    states, speeds, wheels = [], [], []
    for i in range(n):
        c = ctrl.update(LOST, t + (i + 1) * DT, W, H)
        states.append(ctrl.state), speeds.append(c.speed), wheels.append(c.wheel)
    in_search = [s for s, st in zip(speeds, states) if st == SEARCH]
    assert len(in_search) >= int(cfg.search_s / DT) - 3 and min(in_search[5:]) > 0  # moving during the search
    assert max(speeds) <= cfg.search_speed
    assert STOPPED in states and RETRY in states
    steps = [s for s, st in zip(speeds, states) if st == RETRY]
    assert all(s == cfg.search_speed for s in steps)  # retry steps at the slow search speed
    assert len(steps) == pytest.approx(3 * cfg.retry_step_s / DT, abs=3)  # one step per pause+step period
    assert all(w >= 50 + cfg.search_turn - 1 for w in wheels[10:])  # wheel towards the line's side (right)


def test_latch_stop_has_no_retry_steps() -> None:
    ctrl = LaneController(ControllerConfig(latch_stop=True))
    t = _stop(ctrl)
    lost, _ = run(ctrl, LOST, int(10.0 / DT), t0=t)
    assert all(c.speed == 0 for c in lost) and ctrl.state == STOPPED


def test_false_line_against_the_search_side_needs_to_stay() -> None:
    cfg = ControllerConfig()
    ctrl = LaneController(cfg)
    _, t = run(ctrl, path(x0=W / 2 - 60, curve=-0.004), 75)  # line going left
    _, t = run(ctrl, LOST, 10, t0=t)
    blob = floor_path([(f, 12.0) for f in range(5, 50, 2)])  # something 12 cm to the right
    short, t = run(ctrl, blob, int(0.25 / DT), t0=t)  # a blob or a kerb seen a few frames
    assert ctrl.state == SEARCH and all(c.wheel < 50 for c in short)  # not followed: still searching left
    longer, _ = run(ctrl, blob, int(0.5 / DT), t0=t)  # it stays: it is the line after all
    assert ctrl.state == FOLLOW and longer[-1].wheel > 50


def test_line_on_the_search_side_is_taken_back_quickly() -> None:
    cfg = ControllerConfig()
    ctrl = LaneController(cfg)
    _, t = run(ctrl, path(x0=W / 2 - 60, curve=-0.004), 75)  # line going left
    _, t = run(ctrl, LOST, 10, t0=t)
    back, _ = run(ctrl, path(x0=W / 2 - 60, curve=-0.004), int(cfg.reacquire_s / DT) + 2, t0=t)
    assert ctrl.state == FOLLOW and back[-1].speed > 0


def test_line_seen_only_far_away_counts_as_lost() -> None:
    # Regression (essai4 replay): a path with no point closer than max_range_cm was taken as a centred
    # line (offset 0) and kept resetting the jump check and the restart timer.
    ctrl = LaneController()
    _, t = run(ctrl, path(), 50)
    far = floor_path([(f, 0.0) for f in range(70, 120, 5)])
    assert len(far.points) >= 2
    run(ctrl, far, 10, t0=t)
    assert ctrl.state == SEARCH


def test_line_lost_on_a_straight_searches_straight_on() -> None:
    ctrl = LaneController()
    _, t = run(ctrl, path(), 50)
    lost, _ = run(ctrl, LOST, 10, t0=t)
    assert ctrl.state == SEARCH and all(c.wheel == 50 for c in lost)


# ---------------------------------------------------------------- slowing down early (real car, 2026-12-10)
def _turn_ahead(straight_cm: float, side: int = +1, radius: float = 10.0) -> LaneEstimate:
    """Straight line ahead of the car for ``straight_cm``, then a sharp 90-degree turn (radius cm) to one side."""
    pts = [(f, 0.0) for f in np.arange(5.0, straight_cm, 1.5)]
    for a in np.linspace(0.0, math.pi / 2, 12)[1:]:
        pts.append((straight_cm + radius * math.sin(a), side * radius * (1 - math.cos(a))))
    return floor_path(pts)


STRAIGHT = floor_path([(f, 0.0) for f in np.arange(5.0, 40.0, 1.5)])
EARLY = dict(ahead_max_speed=40.0, turn_ahead_full_deg=45.0, k_curve_slow=0.0, k_steer_slow=0.0, latency_s=0.0)


@pytest.mark.parametrize("side", [-1, +1])
def test_sharp_turn_far_ahead_slows_down_before_reaching_it(side: int) -> None:
    cfg = ControllerConfig(max_speed=100, **EARLY)
    straight, _ = settled(STRAIGHT, cfg)
    early, ctrl = settled(_turn_ahead(22.0, side), cfg)
    assert straight.speed >= 99
    assert abs(early.wheel - 50) <= 2  # the target point is still on the straight part: wheel straight...
    assert early.speed <= 41  # ...but the car already slows down to ahead_max_speed for the turn it sees
    assert ctrl.debug.ahead == pytest.approx(1.0)


def test_turn_ahead_cap_is_off_by_default_and_never_slows_a_low_max_speed() -> None:
    off = ControllerConfig(max_speed=100, k_curve_slow=0.0, k_steer_slow=0.0, latency_s=0.0)
    assert settled(_turn_ahead(22.0), off)[0].speed >= 99  # default: only wheel and bend slow the car
    low = ControllerConfig(max_speed=35, **EARLY)
    assert settled(_turn_ahead(22.0), low)[0].speed == 35  # absolute cap: already below it, nothing changes


def test_no_speeding_up_while_a_turn_is_ahead() -> None:
    cfg = ControllerConfig(max_speed=100, accel=60.0, accel_turning=10.0, latency_s=0.0)
    cmds, _ = run(LaneController(cfg), _turn_ahead(22.0), 50)  # 2 s from a standing start
    assert cmds[-1].speed <= 10.0 * 2.0 + 2  # ramped at accel_turning, not at accel
    cmds, _ = run(LaneController(cfg), STRAIGHT, 50)
    assert cmds[-1].speed >= 90  # on a straight line the normal accel applies


def test_slowing_down_for_a_turn_is_immediate() -> None:
    cfg = ControllerConfig(max_speed=100, **EARLY)
    ctrl = LaneController(cfg)
    cmds, t = run(ctrl, STRAIGHT, 75)
    slow, t = run(ctrl, _turn_ahead(22.0), 7, t0=t)
    assert cmds[-1].speed >= 99 and slow[-1].speed <= 41  # within 0.28 s (decel 250 %/s)
    fast, _ = run(ctrl, STRAIGHT, 5, t0=t)
    assert all(b.speed - a.speed <= cfg.accel * DT + 1 for a, b in zip(fast, fast[1:]))  # gentle ramp up


@pytest.mark.parametrize("side", [-1, +1])
def test_predicted_pose_keeps_the_circle_and_the_straight_line(side: int) -> None:
    cfg, radius = ControllerConfig(predict_pose=True, latency_s=0.25), 30.0
    arc = [(radius * math.sin(a), side * radius * (1 - math.cos(a))) for a in np.linspace(0.15, 1.6, 30)]
    cmd, _ = settled(floor_path(arc), cfg)
    expected = 50 + side * 50 * math.degrees(math.atan(cfg.wheelbase_cm / radius)) / cfg.max_steer_deg
    assert cmd.wheel == pytest.approx(expected, abs=2.5)  # already on the circle: keep driving it
    assert settled(STRAIGHT, cfg)[0].wheel == 50


def test_real_car_profile_uses_the_camera_and_the_early_slowdown() -> None:
    from src.pilot.ground import CameraModel
    from src.pilot.lane_pilot import REAL_CAR_CONTROL, real_car_config

    cfg = real_car_config(CameraModel(pitch_deg=-2.3))
    assert cfg.detector.camera.pitch_deg == cfg.controller.camera.pitch_deg == -2.3
    assert cfg.controller.ahead_max_speed == REAL_CAR_CONTROL["ahead_max_speed"] < 100
    assert cfg.controller.predict_pose
