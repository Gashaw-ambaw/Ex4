"""Tests of the dashboard's driving rules: start/stop, WASD manual driving, safety watchdog."""

from src.common import STOP, Command
from src.world.dashboard.drive import DriveControl

AUTO = Command(wheel=70, speed=40)


def manual(cap=30):
    drive = DriveControl(manual_speed=cap)
    assert drive.set_mode("manual")
    drive.start("tab1", now=0.0)
    return drive


def test_starts_stopped():
    drive = DriveControl()
    assert drive.command(AUTO, now=0.0) == STOP and not drive.running


def test_auto_sends_the_pilot_command_and_ignores_keys():
    drive = DriveControl()
    drive.start("tab1", now=0.0)
    drive.heartbeat("tab1", ["KeyA", "KeyS"], now=0.1)
    assert drive.command(AUTO, now=0.1) == AUTO


def test_stop_is_latched():
    drive = DriveControl()
    drive.start("tab1", now=0.0)
    drive.stop("stop button")
    drive.heartbeat("tab1", [], now=0.1)
    assert drive.command(AUTO, now=0.1) == STOP and drive.reason == "stop button"


def test_mode_cannot_change_while_driving():
    drive = DriveControl()
    drive.start("tab1", now=0.0)
    assert not drive.set_mode("manual") and drive.mode == "auto"


def test_w_drives_at_the_manual_cap_and_release_stops():
    drive = manual(cap=30)
    drive.heartbeat("tab1", ["KeyW"], now=0.1)
    assert drive.command(AUTO, now=0.1) == Command(50, 30)
    drive.heartbeat("tab1", [], now=0.2)
    assert drive.command(AUTO, now=0.2).speed == 0


def test_s_brakes_even_with_w_held():
    drive = manual()
    drive.heartbeat("tab1", ["KeyW", "KeyS"], now=0.1)
    assert drive.command(AUTO, now=0.1).speed == 0


def test_a_and_d_turn_gradually_and_release_centres():
    drive = manual()
    drive.command(AUTO, now=0.0)
    drive.heartbeat("tab1", ["KeyA"], now=0.1)
    first = drive.command(AUTO, now=0.1).wheel
    assert 0 < first < 50

    def hold(keys, start):  # ten frames, 0.04 s apart, like the camera
        for i in range(10):
            now = start + i * 0.04
            drive.heartbeat("tab1", keys, now=now)
            wheel = drive.command(AUTO, now=now).wheel
        return wheel

    assert hold(["KeyA"], 0.2) == 0
    assert hold(["KeyD"], 0.6) == 100
    assert hold([], 1.0) == 50


def test_a_slow_frame_does_not_jump_to_full_lock():
    drive = manual()
    drive.command(AUTO, now=0.0)
    drive.heartbeat("tab1", ["KeyD"], now=0.4)
    assert drive.command(AUTO, now=0.4).wheel == 80


def test_silent_page_stops_the_car():
    drive = manual()
    drive.heartbeat("tab1", ["KeyW"], now=0.1)
    assert drive.command(AUTO, now=0.7) == STOP and not drive.running


def test_auto_also_stops_when_the_page_is_gone():
    drive = DriveControl()
    drive.start("tab1", now=0.0)
    assert drive.command(AUTO, now=1.0) == AUTO
    assert drive.command(AUTO, now=2.0) == STOP


def test_another_tab_cannot_steer_or_keep_the_car_alive():
    drive = manual()
    drive.heartbeat("tab2", ["KeyW"], now=0.1)
    assert drive.command(AUTO, now=0.2).speed == 0
    drive.heartbeat("tab2", ["KeyW"], now=0.6)
    assert drive.command(AUTO, now=0.7) == STOP and not drive.running


def test_manual_speed_is_clamped():
    drive = DriveControl()
    drive.set_manual_speed(400)
    assert drive.manual_speed == 100


def test_coast_takes_the_throttle_off_as_soon_as_w_is_released():
    drive = manual()
    drive.heartbeat("tab1", ["KeyW"], now=0.1)
    assert drive.coast() is None  # W held: the loop's command stands
    drive.heartbeat("tab1", [], now=0.2)
    assert drive.coast() == Command(50, 0)
