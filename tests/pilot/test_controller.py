"""Controller tests with synthetic lane estimates (deterministic, no images) + LanePilot on real frames."""

from __future__ import annotations

import math

import numpy as np
import pytest

from src.common import Frame
from src.pilot.controller import FOLLOW, SEARCH, STOPPED, ControllerConfig, LaneController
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
    lost, _ = run(ctrl, LOST, int(2.0 / DT), t0=t)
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
    # lost 0.6 s, one false detection, lost again: the search still ends ~search_s after the first loss
    _, t = run(ctrl, LOST, 15, t0=t)
    _, t = run(ctrl, path(), 1, t0=t)
    _, t = run(ctrl, LOST, 12, t0=t)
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
    _, t = run(ctrl, LOST, int(1.5 / DT), t0=t)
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
    ctrl = LaneController(ControllerConfig(kp=5.0, kh=3.0, kd=1.0))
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
    assert side * (out.command.wheel - 50) > 10
    assert 0 < out.command.speed < 60  # slower than on a straight


def test_lane_pilot_real_straight_and_lost() -> None:
    pilot = LanePilot()
    out = _drive(pilot, load("straight_v7_f0"))
    assert out.line_found and 50 <= out.command.wheel <= 75  # line slightly right of the car (left lane)
    assert out.command.speed >= 40
    for i in range(30, 70):  # 1.6 s without the line: search, then automatic stop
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
    """D8: one full-size frame through detection + control well under 50 ms."""
    import time

    image = np.ascontiguousarray(np.repeat(np.repeat(load("curve_left_v8_f270"), 2, 0), 2, 1))
    pilot = LanePilot()
    pilot.process(Frame(image, 0, 0.0))
    t0 = time.perf_counter()
    for i in range(1, 31):
        pilot.process(Frame(image, i, i * DT))
    assert (time.perf_counter() - t0) * 1000 / 30 < 25

