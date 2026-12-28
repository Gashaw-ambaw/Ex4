"""Tests for run.py, the single entry point (D28): the `sim` sub-command records a short demo."""

import socket

import pytest

import cv2
import numpy as np

import run
from src.common import Frame


def test_sim_subcommand_writes_the_demo_video_and_returns_the_score(tmp_path, capsys):
    out = tmp_path / "demo.mp4"
    score = run.main(["sim", "--speed", "10", "--max-frames", "3", "--out", str(out)])
    assert out.exists() and score.frames == 3
    printed = capsys.readouterr().out
    assert "departures" in printed  # the result line is printed
    # passed/total from the track, then a space before the next field
    assert f"checkpoints=0/{score.checkpoints_total} frames=3" in printed


def test_race_subcommand_writes_original_and_overlay_videos(tmp_path, capsys):
    frames = run.main(["race", "--source", "sim", "--max-frames", "3", "--name", "t", "--out", str(tmp_path)])
    assert frames == 3
    assert len(list(tmp_path.glob("*/*_t_original.mp4"))) == 1 and len(list(tmp_path.glob("*/*_t_overlay.mp4"))) == 1
    assert "original" in capsys.readouterr().out


def test_race_writes_the_csv_with_one_row_per_frame(tmp_path):
    # A's CSV sink (D22, FR-13): <date>_<name>.csv next to the two videos, one row per frame of the original video.
    frames = run.main(["race", "--source", "sim", "--max-frames", "3", "--name", "t", "--out", str(tmp_path)])
    files = list(tmp_path.glob("*/*_t.csv"))
    assert len(files) == 1
    lines = files[0].read_text(encoding="utf-8").splitlines()
    assert lines[0] == "time,frame,wheel,speed"
    assert len(lines) - 1 == frames  # the simulator skips no frame, so rows = processed frames


def test_race_csv_sink_comes_after_the_car_sink(tmp_path, monkeypatch):
    # Sinks close in list order: the car/sim sink must be first, so the car gets STOP before the CSV file closes.
    import src.world.race as race
    from src.pilot.race_csv import CsvCommandSink
    from src.world.sim.simulator import SimCommandSink

    seen = {}
    real = race.run_race

    def spy(source, pilot, sinks, recorder, max_frames):
        seen["types"] = [type(s) for s in sinks]
        return real(source, pilot, sinks, recorder, max_frames=max_frames)

    monkeypatch.setattr(race, "run_race", spy)
    run.main(["race", "--source", "sim", "--max-frames", "2", "--name", "t", "--out", str(tmp_path)])
    assert seen["types"] == [SimCommandSink, CsvCommandSink]


def test_race_default_name_has_speed_and_seed():
    args = run.parse_args(["race", "--source", "sim", "--pilot", "default", "--speed", "15", "--seed", "2"])
    assert args.name == "sim_s15_seed2" and args.out.name == "races"


def test_race_on_the_car_path_with_a_video_file_and_a_local_receiver(tmp_path):
    from src.world import car

    # No car needed: a video file stands in for the camera, a local UDP socket for the car.
    video = tmp_path / "cam.mp4"
    writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"mp4v"), 20, (160, 96))
    for i in range(10):
        writer.write(np.full((96, 160, 3), 20 * i, np.uint8))
    writer.release()
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(1.0)
    out = tmp_path / "races"
    frames = run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--car-ip", "127.0.0.1",
                       "--car-port", str(rx.getsockname()[1]), "--name", "t", "--out", str(out)])
    packets = []
    try:
        while True:
            packets.append(rx.recv(64))
    except socket.timeout:
        pass
    rx.close()
    assert frames >= 1 and all(len(p) == 16 for p in packets)  # drive packets reached the "car"
    throttles = [p[10] for p in packets[:-10]]
    assert throttles and all(t == 0x80 or 0x8E <= t <= 0x96 for t in throttles)  # never above THROTTLE_MAX
    assert packets[-10:] == [car.packet_from_bytes(0x80, 0x80)] * 10  # the race always ends with the STOP burst
    assert len(list(out.glob("*/*_t_original.mp4"))) == 1 and len(list(out.glob("*/*_t_overlay.mp4"))) == 1
    assert len(list(out.glob("*/*_t.csv"))) == 1  # the car race writes the CSV too


def test_race_car_default_name_has_speed():
    args = run.parse_args(["race", "--source", "car", "--pilot", "default", "--speed", "10"])
    assert args.name == "car_s10"


def test_sim_default_file_name_has_speed_and_seed():
    args = run.parse_args(["sim", "--pilot", "default", "--speed", "15", "--seed", "2"])
    assert args.out.name == "demo_s15_seed2.mp4" and args.out.parent.name == "sim"


def test_probe_bytes_are_hex():
    assert run.parse_args(["probe", "--throttle", "0x90"]).throttle == 144
    args = run.parse_args(["probe", "--throttle", "0x90"])
    assert args.steer == 0x80 and args.seconds == 2.0  # defaults: straight, 2 s


def test_probe_byte_above_255_is_rejected():
    with pytest.raises(SystemExit):
        run.parse_args(["probe", "--throttle", "256"])


def test_probe_subcommand_drives_a_local_receiver_then_stops():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(0.5)
    port = rx.getsockname()[1]
    sent = run.main(["probe", "--throttle", "0x88", "--seconds", "0.1", "--car-ip", "127.0.0.1", "--car-port", str(port)])
    packets = []
    try:
        while True:
            packets.append(rx.recv(64))
    except socket.timeout:
        pass
    rx.close()
    assert sent >= 1 and packets[0][10] == 0x88 and packets[-1][10] == 0x80


@pytest.mark.parametrize("args", [
    ["--throttle", "90"],  # decimal: meant 0x90, would be 0x5A (below stop)
    ["--throttle", "0x7F"],  # below stop (reverse?)
    ["--throttle", "0xC1"],  # above the limit measured on car day (0xC0)
    ["--throttle", "0x80", "--steer", "0x2F"],  # past full left
    ["--throttle", "0x80", "--steer", "0xC1"],  # past full right
])
def test_probe_rejects_unsafe_or_decimal_bytes(args):
    with pytest.raises(SystemExit):
        run.parse_args(["probe", *args])


def test_probe_accepts_the_edges_of_the_safe_range():
    args = run.parse_args(["probe", "--throttle", "0xC0", "--steer", "0x40"])
    assert args.throttle == 0xC0 and args.steer == 0x40
    assert run.parse_args(["probe", "--throttle", "0x80", "--steer", "0xC0"]).steer == 0xC0


def test_video_dry_run_never_sends_to_the_car_ip(tmp_path, monkeypatch):
    from src.world import car

    video = tmp_path / "v.mp4"
    w = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"mp4v"), 20, (64, 36))
    for _ in range(3):
        w.write(np.zeros((36, 64, 3), np.uint8))
    w.release()
    addresses = []
    real_sink = car.CarCommandSink

    def spy(ip=car.CAR_IP, port=car.CONTROL_PORT, stop_gap_s=0.05, throttle_max=car.THROTTLE_MAX):
        addresses.append(ip)
        return real_sink("127.0.0.1", 9, 0)  # port 9 (discard): nothing listens

    monkeypatch.setattr(car, "CarCommandSink", spy)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--max-frames", "2", "--out", str(tmp_path)])
    assert addresses == ["127.0.0.1"]  # no --car-ip with --video: the laptop itself, never the real car


def test_race_throttle_max_is_hex_with_the_measured_default():
    assert run.parse_args(["race", "--source", "car", "--pilot", "default"]).throttle_max == 0x96
    assert run.parse_args(["race", "--source", "car", "--pilot", "default", "--throttle-max", "0xA0"]).throttle_max == 0xA0
    # The edges of the range are accepted (an off-by-one range would fail here).
    assert run.parse_args(["race", "--source", "car", "--pilot", "default", "--throttle-max", "0x8E"]).throttle_max == 0x8E
    assert run.parse_args(["race", "--source", "car", "--pilot", "default", "--throttle-max", "0xC0"]).throttle_max == 0xC0


@pytest.mark.parametrize("value", ["96", "0x8D", "0xC1"])  # decimal, below MIN_MOVE, above the probe limit
def test_race_throttle_max_rejects_unsafe_or_decimal(value):
    with pytest.raises(SystemExit):
        run.parse_args(["race", "--source", "car", "--throttle-max", value])


def write_video(path, fps, n=3):
    w = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (64, 36))
    for _ in range(n):
        w.write(np.zeros((36, 64, 3), np.uint8))
    w.release()


def spy_race(monkeypatch):
    """Catch what run.py gives to run_race and RaceRecorder, without running a race."""
    import src.world.race as race

    seen = {}

    def fake_run_race(source, pilot, sinks, recorder, max_frames):
        seen.update(pilot=pilot, sinks=sinks, recorder=recorder, source=source, max_frames=max_frames)
        for s in sinks:
            s.close()
        source.close()
        return 0

    monkeypatch.setattr(race, "run_race", fake_run_race)
    return seen


def test_race_car_sink_gets_the_throttle_max(tmp_path, monkeypatch):
    video = tmp_path / "v.mp4"
    write_video(video, 20)
    seen = spy_race(monkeypatch)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--car-port", "9", "--throttle-max", "0xA0",
              "--out", str(tmp_path)])
    assert seen["sinks"][0].throttle_max == 0xA0


def test_race_car_fps_comes_from_the_stream(tmp_path, monkeypatch):
    video = tmp_path / "v.mp4"
    write_video(video, 30)
    seen = spy_race(monkeypatch)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--car-port", "9", "--out", str(tmp_path)])
    assert seen["recorder"].fps == 30
    assert seen["source"].pace_fps == 30  # the file is played at its own rate, like a camera


def test_race_car_pilot_uses_one_camera_with_the_measured_pitch(tmp_path, monkeypatch):
    from src.world import car

    video = tmp_path / "v.mp4"
    write_video(video, 20)
    seen = spy_race(monkeypatch)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--car-port", "9", "--out", str(tmp_path)])
    cfg = seen["pilot"].config
    assert cfg.detector.camera is cfg.controller.camera  # detector and controller see the same floor
    assert cfg.detector.camera.pitch_deg == car.CAR_CAMERA_PITCH_DEG
    from src.pilot.controller import ControllerConfig

    assert cfg.controller.latency_s == ControllerConfig().latency_s  # without --pilot real: A's default settings


def test_race_car_pilot_real_uses_a_real_car_set_and_the_car_camera(tmp_path, monkeypatch):
    # --pilot real on the car = A's real_car_config (REAL_CAR_CONTROL), with the measured car camera (opt-in, D37).
    from src.pilot.lane_pilot import REAL_CAR_CONTROL
    from src.world import car

    video = tmp_path / "v.mp4"
    write_video(video, 20)
    seen = spy_race(monkeypatch)
    run.main(["race", "--source", "car", "--video", str(video), "--car-port", "9", "--pilot", "real",
              "--speed", "30", "--throttle-max", "0xA0", "--out", str(tmp_path)])
    cfg = seen["pilot"].config
    assert cfg.controller.latency_s == REAL_CAR_CONTROL["latency_s"]
    assert cfg.detector.camera is cfg.controller.camera
    assert cfg.detector.camera.pitch_deg == car.CAR_CAMERA_PITCH_DEG


def test_race_car_default_name_says_real_pilot():
    args = ["race", "--source", "car", "--pilot", "real", "--speed", "30", "--throttle-max", "0xA0"]
    assert run.parse_args(args).name == "car_s30_tmA0_realpilot"


def test_race_car_takes_turn_gas_and_keeps_the_measured_dead_zones(tmp_path, monkeypatch):
    # --turn-gas = A's turn throttle boost. The real profile keeps its measured per-side dead zones (8.2 left, 0 right).
    video = tmp_path / "v.mp4"
    write_video(video, 20)
    seen = spy_race(monkeypatch)
    run.main(["race", "--source", "car", "--video", str(video), "--car-port", "9", "--pilot", "real",
              "--speed", "30", "--throttle-max", "0xA0", "--turn-gas", "60", "--out", str(tmp_path)])
    controller = seen["pilot"].config.controller
    assert controller.turn_boost_speed == 60
    assert (controller.dead_zone_left, controller.dead_zone_right) == (8.2, 0.0)


def test_race_car_default_pilot_still_takes_the_dead_zone(tmp_path, monkeypatch):
    # Only the real profile refuses --dead-zone; A's default pilot has one value for both sides.
    video = tmp_path / "v.mp4"
    write_video(video, 20)
    seen = spy_race(monkeypatch)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--car-port", "9", "--dead-zone", "5",
              "--out", str(tmp_path)])
    controller = seen["pilot"].config.controller
    assert (controller.dead_zone_left, controller.dead_zone_right) == (5, 5)


def test_race_sim_real_pilot_is_the_same_as_on_the_car(tmp_path, monkeypatch):
    # A's real_car_config includes road-edge detection, not only the controller values.
    seen = spy_race(monkeypatch)
    run.main(["race", "--source", "sim", "--pilot", "real", "--turn-gas", "60", "--out", str(tmp_path)])
    config = seen["pilot"].config
    assert config.detector.edge_detection
    assert config.controller.turn_boost_speed == 60


def test_race_car_frame_timeout_reaches_the_camera(tmp_path, monkeypatch):
    from src.world import car

    video = tmp_path / "v.mp4"
    write_video(video, 20)
    seen = spy_race(monkeypatch)
    command = ["race", "--source", "car", "--pilot", "default", "--video", str(video), "--car-port", "9", "--out", str(tmp_path)]
    run.main(command)
    assert seen["source"].timeout_s == car.FRAME_TIMEOUT_S  # without the option: D41's 1.0 s
    run.main([*command, "--frame-timeout", "3"])
    assert seen["source"].timeout_s == 3


@pytest.mark.parametrize("bad", ["0", "-1", "11", "nan", "inf"])
def test_impossible_frame_timeouts_are_rejected(bad, capsys):
    # The car may keep driving while we wait for a frame, so the wait has an upper limit.
    with pytest.raises(SystemExit):
        run.parse_args(["race", "--source", "car", "--frame-timeout", bad])
    assert "argument --frame-timeout" in capsys.readouterr().err


def test_race_car_name_says_the_pilot_options():
    args = run.parse_args(["race", "--source", "car", "--speed", "30", "--pilot", "real", "--turn-gas", "60",
                           "--throttle-max", "0xA0"])
    assert args.name == "car_s30_tmA0_realpilot_gas60"


def test_turn_gas_above_100_is_rejected(capsys):
    with pytest.raises(SystemExit):
        run.parse_args(["sim", "--turn-gas", "101"])
    assert "argument --turn-gas" in capsys.readouterr().err


def test_race_sim_pilot_keeps_the_default_camera(tmp_path, monkeypatch):
    from src.pilot.ground import CameraModel

    seen = spy_race(monkeypatch)
    run.main(["race", "--source", "sim", "--pilot", "default", "--out", str(tmp_path)])
    assert seen["pilot"].config.detector.camera.pitch_deg == CameraModel().pitch_deg


def test_video_dry_run_refuses_the_real_car_ip():
    # A recorded video must never steer the real car: copy a car-day command line, add --video, the car would move.
    with pytest.raises(SystemExit):
        run.parse_args(["race", "--source", "car", "--pilot", "default", "--video", "x.mp4", "--car-ip", "172.16.11.1"])
    run.parse_args(["race", "--source", "car", "--pilot", "default", "--video", "x.mp4", "--car-ip", "127.0.0.1"])  # the laptop itself is fine
    run.parse_args(["race", "--source", "car", "--pilot", "default", "--car-ip", "172.16.11.1"])  # the real car without --video is the real race


@pytest.mark.parametrize("port", ["0", "-1", "65536"])
def test_car_port_must_be_a_real_port(port):
    with pytest.raises(SystemExit):
        run.parse_args(["race", "--source", "car", "--car-port", port])
    with pytest.raises(SystemExit):
        run.parse_args(["probe", "--throttle", "0x90", "--car-port", port])


def test_race_prints_the_fps_it_uses(tmp_path, monkeypatch, capsys):
    video = tmp_path / "v.mp4"
    write_video(video, 30)
    spy_race(monkeypatch)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--car-port", "9", "--out", str(tmp_path)])
    assert "fps=30" in capsys.readouterr().out  # on car day: compare with the real rate (frames / seconds)


def test_video_that_does_not_exist_gives_a_clean_error(tmp_path, capsys):
    with pytest.raises(SystemExit) as stop:
        run.main(["race", "--source", "car", "--pilot", "default", "--video", str(tmp_path / "missing.mp4"), "--car-port", "9",
                  "--out", str(tmp_path)])
    assert stop.value.code == 2 and "cannot open" in capsys.readouterr().err


def test_race_prints_why_it_ended(tmp_path, capsys):
    video = tmp_path / "v.mp4"
    write_video(video, 30)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--car-port", "9", "--out", str(tmp_path)])
    assert "race ended: end of stream (STOP sent)" in capsys.readouterr().out


def test_ctrl_c_in_a_car_race_still_prints_the_summary_without_a_stack_trace(tmp_path, monkeypatch, capsys):
    import src.world.race as race
    from src.common import Command, PilotOutput

    def interrupted_race(source, pilot, sinks, recorder, max_frames):
        for i in range(4):  # four frames are processed, then the user presses Ctrl+C
            recorder.write(Frame(image=np.zeros((36, 64, 3), np.uint8), index=i, timestamp=i / 25),
                           PilotOutput(Command(60, 30), path=[], line_found=False))
        for sink in sinks:
            sink.close()
        recorder.close()
        source.close()
        raise KeyboardInterrupt

    monkeypatch.setattr(race, "run_race", interrupted_race)
    video = tmp_path / "v.mp4"
    write_video(video, 30)
    frames = run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--car-port", "9", "--name", "c", "--out", str(tmp_path)])
    out = capsys.readouterr().out
    assert frames == 4 and "race stopped by Ctrl+C" in out
    assert "recorder: processed 4" in out  # the summary is the reason for this test: it was missing after Ctrl+C
    assert len(list(tmp_path.glob("*/*_c_original.mp4"))) == 1


class FakeCarSink:
    """Stands for CarCommandSink: the first close() is cut by a second Ctrl+C before the STOP burst, like the real one can be."""
    instances: list = []

    def __init__(self, *args, **kwargs):
        self.close_calls = 0
        FakeCarSink.instances.append(self)

    def send(self, command, frame):
        pass

    def close(self):
        self.close_calls += 1
        if self.close_calls == 1:
            raise KeyboardInterrupt


def test_ctrl_c_in_a_car_race_closes_the_car_sink_again_so_the_car_gets_stop(tmp_path, monkeypatch, capsys):
    import src.world.car as car_module
    import src.world.race as race

    FakeCarSink.instances = []
    monkeypatch.setattr(car_module, "CarCommandSink", FakeCarSink)

    def cut_race(source, pilot, sinks, recorder, max_frames):
        sinks[0].close()  # raises KeyboardInterrupt: STOP was not sent yet

    monkeypatch.setattr(race, "run_race", cut_race)
    video = tmp_path / "v.mp4"
    write_video(video, 30)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--name", "c2", "--out", str(tmp_path)])
    assert FakeCarSink.instances[0].close_calls == 2  # run.py tried again; close() does nothing when STOP already went out


def test_ctrl_c_does_not_hide_the_error_that_was_already_on_its_way(tmp_path, monkeypatch, capsys):
    import src.world.race as race

    def buggy_race(source, pilot, sinks, recorder, max_frames):
        try:
            raise ValueError("pilot bug")
        finally:
            raise KeyboardInterrupt  # Ctrl+C while the cleanup of the pilot error runs: Python keeps the pilot error as its context

    monkeypatch.setattr(race, "run_race", buggy_race)
    video = tmp_path / "v.mp4"
    write_video(video, 30)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--car-port", "9", "--name", "c3", "--out", str(tmp_path)])
    captured = capsys.readouterr()
    assert "pilot bug" in captured.err and "race stopped by Ctrl+C" in captured.out


# --- choosing the simulator track, car and pilot ---


def test_sim_options_default_to_todays_setup():
    args = run.parse_args(["sim"])
    assert (args.track, args.car, args.pilot) == ("k6", "stock", "trial")
    assert args.out.name == "demo_trial_s15_seed1.mp4"


def test_the_trial_pilot_is_the_default_and_the_car_still_needs_its_settings(capsys):
    car = ["race", "--source", "car"]
    with pytest.raises(SystemExit):  # speed 15 and byte 0x96 by default: refused, the car does not move
        run.parse_args(car)
    assert "--pilot trial needs" in capsys.readouterr().err
    assert run.parse_args([*car, "--speed", "56", "--throttle-max", "0xA0"]).pilot == "trial"


def test_sim_file_names_say_what_was_changed():
    options = ["--track", "track1", "--car", "real", "--pilot", "real"]
    assert run.parse_args(["sim", "--pilot", "default", *options]).out.name == "demo_track1_realcar_realpilot_s15_seed1.mp4"
    assert run.parse_args(["race", "--source", "sim", "--pilot", "default", *options]).name == "sim_track1_realcar_realpilot_s15_seed1"
    options = ["--delay-ms", "400", "--dead-zone", "5", "--turn-loss", "0.5"]
    assert run.parse_args(["sim", "--pilot", "default", *options]).out.name == "demo_d400_dz5_loss0.5_s15_seed1.mp4"


def test_file_names_say_a_changed_throttle_max():
    # Without the tag, two runs with different values write over each other's files.
    real = ["--car", "real", "--throttle-max"]
    assert run.parse_args(["sim", "--pilot", "default", *real, "0xA0"]).out.name == "demo_realcar_tmA0_s15_seed1.mp4"
    assert run.parse_args(["sim", "--pilot", "default", *real, "0x96"]).out.name == "demo_realcar_s15_seed1.mp4"  # 0x96 is the default
    assert run.parse_args(["race", "--source", "sim", "--pilot", "default", *real, "0xA0"]).name == "sim_realcar_tmA0_s15_seed1"
    assert run.parse_args(["race", "--source", "car", "--pilot", "default", "--throttle-max", "0xA0"]).name == "car_s15_tmA0"
    assert run.parse_args(["race", "--source", "car", "--pilot", "default"]).name == "car_s15"


def test_unknown_track_is_rejected_with_the_list_of_tracks(capsys):
    with pytest.raises(SystemExit):
        run.parse_args(["sim", "--track", "nowhere"])
    err = capsys.readouterr().err
    assert "nowhere" in err and "track1" in err


@pytest.mark.parametrize("option", [["--delay-ms", "-1"], ["--dead-zone", "50"], ["--turn-loss", "1.5"]])
def test_impossible_car_values_are_rejected(option, capsys):
    with pytest.raises(SystemExit):
        run.parse_args(["sim", *option])
    assert f"argument {option[0]}" in capsys.readouterr().err  # rejected for its value, not as an unknown option


@pytest.mark.parametrize("option", [["--track", "k6"], ["--car", "real"], ["--delay-ms", "0"], ["--turn-loss", "0"]])
def test_simulator_options_are_an_error_on_the_real_car(option, capsys):
    with pytest.raises(SystemExit):
        run.parse_args(["race", "--source", "car", *option])
    assert f"{option[0]} works only with --source sim" in capsys.readouterr().err


def spy_demo(monkeypatch) -> dict:
    """Keep what `run.py sim` would give to the demo recorder, without driving."""
    import src.world.sim.demo as demo
    from src.world.sim.loop import RunScore

    seen = {}

    def fake_record_demo(pilot, out_path, params=None, max_frames=1200, track=None):
        seen.update(pilot=pilot, params=params, track=track)
        return RunScore()

    monkeypatch.setattr(demo, "record_demo", fake_record_demo)
    return seen


def test_sim_builds_the_chosen_track_car_and_pilot(tmp_path, monkeypatch):
    from src.pilot.lane_pilot import REAL_CAR_CONTROL
    from src.world import car
    from src.world.sim.measured_car import MeasuredParams

    seen = spy_demo(monkeypatch)
    run.main(["sim", "--track", "track1", "--car", "real", "--delay-ms", "300", "--turn-loss", "0.5", "--dead-zone", "5",
              "--throttle-max", "0xA0", "--pilot", "real", "--out", str(tmp_path / "x.mp4")])
    params, config = seen["params"], seen["pilot"].config
    assert seen["track"].name == "track1"
    assert isinstance(params, MeasuredParams)
    assert (params.cmd_delay_ms, params.throttle_max) == (300, 0xA0)  # the command line wins over the measured car
    assert (params.turn_loss_low, params.turn_loss_high) == (0.5, 0.5)
    assert config.controller.min_radius_left_cm == REAL_CAR_CONTROL["min_radius_left_cm"]
    # --dead-zone is the pilot's compensation, as on the car; the simulated car keeps its measured dead band.
    assert (config.controller.dead_zone_left, config.controller.dead_zone_right) == (5, 5)
    assert params.steer_dead_band == MeasuredParams().steer_dead_band
    # The measured car is drawn with the car's camera, so the pilot gets it too.
    assert config.controller.camera.pitch_deg == car.CAR_CAMERA_PITCH_DEG


def test_sim_stock_car_takes_dead_zone_for_the_pilot_and_turn_loss_for_the_car(tmp_path, monkeypatch):
    seen = spy_demo(monkeypatch)
    run.main(["sim", "--pilot", "default", "--dead-zone", "5", "--turn-loss", "0.3", "--out", str(tmp_path / "x.mp4")])
    assert seen["pilot"].config.controller.dead_zone_left == 5
    assert (seen["params"].steer_dead_zone, seen["params"].turn_speed_loss) == (0.0, 0.3)


@pytest.mark.parametrize("command", [["sim"], ["race", "--source", "sim"]])
def test_throttle_max_needs_the_measured_car_in_the_simulator(command, capsys):
    with pytest.raises(SystemExit):
        run.parse_args([*command, "--throttle-max", "0xA0"])
    assert "--throttle-max works only with --car real" in capsys.readouterr().err


def test_off_road_line_says_when():
    assert run.off_road_line([]) == "off road: never"
    assert run.off_road_line([(7.45, 9.5), (16.3, None)]) == "off road: 7.45-9.50 s, 16.30 s- (not back)"


def test_race_sim_prints_when_the_car_was_off_the_road(tmp_path, capsys):
    run.main(["race", "--source", "sim", "--max-frames", "3", "--out", str(tmp_path)])
    assert "off road: never" in capsys.readouterr().out


def test_race_sim_uses_the_chosen_track_and_car(tmp_path, monkeypatch):
    seen = spy_race(monkeypatch)
    run.main(["race", "--source", "sim", "--track", "road1", "--car", "real", "--out", str(tmp_path)])
    sim = seen["source"].sim
    assert sim.track.name == "road1" and sim.p.cmd_delay_ms == 400 and sim.p.throttle_max == 0x96


def test_sim_runs_the_real_car_on_another_track(tmp_path):
    out = tmp_path / "demo.mp4"
    score = run.main(["sim", "--track", "track1", "--car", "real", "--max-frames", "3", "--out", str(out)])
    assert out.exists() and score.frames == 3


class FakeCamera:
    """A car camera with chosen frame times; the last time is repeated forever."""

    def __init__(self, times):
        self.times, self.index, self.stop_reason = list(times), 0, None

    def latest(self):
        t = self.times[min(self.index, len(self.times) - 1)]
        self.index += 1
        return Frame(image=None, index=self.index - 1, timestamp=t)

    def close(self):
        pass


def test_car_race_lasts_a_fixed_time_of_video_however_many_frames_that_is():
    # The first frame comes late (stream start), so the 60 s are counted from it, not from 0.
    camera = FakeCamera([2.0, 30.0, 61.9, 62.0])
    source = run.TimeLimitedSource(camera, seconds=60.0)
    # The frame that reaches 60 s is still given (its CSV rows, D4); the race ends after it.
    assert [source.latest().timestamp for _ in range(4)] == [2.0, 30.0, 61.9, 62.0]
    assert source.latest() is None
    assert camera.index == 4  # and the camera is not waited for again
    assert source.stop_reason == "60 s are over"


def test_car_race_has_no_frame_count_limit_by_default(tmp_path, monkeypatch):
    seen = spy_race(monkeypatch)
    video = tmp_path / "cam.mp4"
    write_video(video, 25)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--out", str(tmp_path)])
    assert seen["max_frames"] is None
    assert isinstance(seen["source"], run.TimeLimitedSource)
    assert seen["source"].seconds == 120.0  # a safety limit; the operator ends the race with Ctrl+C


def test_a_max_frames_on_the_car_keeps_the_time_limit(tmp_path, monkeypatch):
    seen = spy_race(monkeypatch)
    video = tmp_path / "cam.mp4"
    write_video(video, 25)
    run.main(["race", "--source", "car", "--pilot", "default", "--video", str(video), "--max-frames", "5000", "--out", str(tmp_path)])
    assert seen["max_frames"] == 5000  # it can only end the race earlier
    assert isinstance(seen["source"], run.TimeLimitedSource)


@pytest.mark.parametrize("args", [
    ["race", "--source", "car", "--video", ""],
    ["race", "--source", "car", "--speed", "-5"],
    ["race", "--source", "car", "--speed", "101"],
    ["sim", "--speed", "500"],
    ["probe", "--throttle", "0x90", "--seconds", "inf"],
    ["probe", "--throttle", "0x90", "--seconds", "11"],
    ["probe", "--throttle", "0x90", "--seconds", "-1"],
])
def test_empty_video_and_out_of_range_numbers_are_rejected(args):
    with pytest.raises(SystemExit):
        run.parse_args(args)


def test_the_edges_of_speed_and_probe_seconds_are_accepted():
    assert run.parse_args(["race", "--source", "car", "--pilot", "default", "--speed", "100"]).speed == 100
    assert run.parse_args(["sim", "--pilot", "default", "--speed", "0"]).speed == 0
    assert run.parse_args(["probe", "--throttle", "0x90", "--seconds", "10"]).seconds == 10


def test_a_max_frames_given_by_hand_stays_and_sim_keeps_1200(tmp_path):
    assert run.parse_args(["race", "--source", "car", "--pilot", "default", "--max-frames", "50"]).max_frames == 50
    assert run.parse_args(["race", "--source", "car", "--pilot", "default"]).max_frames is None
    assert run.parse_args(["race", "--source", "sim", "--pilot", "default"]).max_frames == 1200


# --pilot real on the car: A's profile was measured with --throttle-max 0xA0 and never goes below its min_speed.
REAL_ON_CAR = ["race", "--source", "car", "--pilot", "real"]


@pytest.mark.parametrize("extra, message", [
    (["--speed", "30"], "--throttle-max 0xA0"),  # default 0x96: the speed table is wrong and the car crawls
    (["--speed", "30", "--throttle-max", "0x96"], "--throttle-max 0xA0"),
    (["--speed", "20", "--throttle-max", "0xA0"], "--speed"),  # under min_speed the car barely moves
    (["--throttle-max", "0xA0"], "--speed"),  # the default speed is 15
    (["--speed", "30", "--throttle-max", "0xA0", "--dead-zone", "5"], "--dead-zone"),  # would overwrite 8.2 / 0
])
def test_real_pilot_on_the_car_refuses_settings_that_break_its_profile(extra, message, capsys):
    with pytest.raises(SystemExit):
        run.parse_args([*REAL_ON_CAR, *extra])
    assert message in capsys.readouterr().err


def test_real_pilot_on_the_car_accepts_the_measured_settings():
    run.parse_args([*REAL_ON_CAR, "--speed", "30", "--throttle-max", "0xA0", "--turn-gas", "65"])
    from src.pilot.lane_pilot import REAL_CAR_CONTROL

    run.parse_args([*REAL_ON_CAR, "--speed", str(int(REAL_CAR_CONTROL["min_speed"])), "--throttle-max", "0xA0"])


def test_the_default_pilot_on_the_car_is_not_checked():
    run.parse_args(["race", "--source", "car", "--pilot", "default", "--speed", "10", "--dead-zone", "5"])


class FakeStream:
    """Stands in for the car camera: reports 30 fps, like the real RTSP stream does, and gives no frames."""

    fps = 30.0
    stop_reason = None
    backend = "FFMPEG"

    def latest(self):
        return None

    def close(self):
        pass


def test_race_on_the_real_stream_records_at_the_measured_camera_rate(tmp_path, monkeypatch, capsys):
    # The stream says 30 but the camera sends about 26 (MEASURED 2026-12-19): the videos must play at the real speed.
    from src.world import car

    monkeypatch.setattr(car, "CarFrameSource", lambda url, timeout_s: FakeStream())
    seen = spy_race(monkeypatch)
    run.main(["race", "--source", "car", "--pilot", "default", "--car-ip", "127.0.0.1", "--car-port", "9", "--out", str(tmp_path)])
    assert seen["recorder"].fps == car.CAR_STREAM_FPS == 25.8
    assert "fps=25.8" in capsys.readouterr().out


def test_race_prints_the_backend_and_the_ffmpeg_options_in_effect(tmp_path, monkeypatch, capsys):
    from src.world import car

    monkeypatch.setattr(car, "CarFrameSource", lambda url, timeout_s: FakeStream())
    spy_race(monkeypatch)
    monkeypatch.setenv(car.OPTIONS_ENV, "rtsp_transport;tcp|fflags;nobuffer")
    run.main(["race", "--source", "car", "--pilot", "default", "--car-ip", "127.0.0.1", "--car-port", "9", "--out", str(tmp_path)])
    assert "stream backend: FFMPEG; ffmpeg options: rtsp_transport;tcp|fflags;nobuffer" in capsys.readouterr().out


@pytest.mark.parametrize("attrs, line", [
    ({"decode_threads": 2}, "decoder threads: 2"),
    ({"decode_threads": 12}, "decoder threads: 12 (expected 2: the stream may be about 0.4 s slower)"),  # OpenCV's default
    ({"decode_threads": None}, "decoder threads: unknown"),  # OpenCV does not report it
    ({}, "decoder threads: unknown"),  # a source without the attribute (like FakeStream) must still work
])
def test_race_prints_the_decoder_threads_in_effect(attrs, line, tmp_path, monkeypatch, capsys):
    # The stream opens with car.DECODE_THREADS FFmpeg threads (less delay): on car day the operator must see they are in effect.
    from src.world import car

    stream = FakeStream()
    for name, value in attrs.items():
        setattr(stream, name, value)
    monkeypatch.setattr(car, "CarFrameSource", lambda url, timeout_s: stream)
    spy_race(monkeypatch)
    run.main(["race", "--source", "car", "--pilot", "default", "--car-ip", "127.0.0.1", "--car-port", "9", "--out", str(tmp_path)])
    assert line in capsys.readouterr().out.splitlines()


# --- --decode-threads (temporary: A/B test of the stream delay on the car) ---

def test_decode_threads_reach_the_camera_the_log_and_the_meta_file(tmp_path, monkeypatch, capsys):
    import json

    from src.world import car

    seen = {}

    def camera(url, timeout_s, decode_threads=car.DECODE_THREADS):
        seen["threads"] = decode_threads
        stream = FakeStream()
        stream.decode_threads = decode_threads
        return stream

    monkeypatch.setattr(car, "CarFrameSource", camera)
    spy_race(monkeypatch)
    command = ["race", "--source", "car", "--pilot", "default", "--car-ip", "127.0.0.1", "--car-port", "9", "--out", str(tmp_path), "--name"]
    for name, extra, threads in (("one", ["--decode-threads", "1"], 1), ("default", [], 2)):
        run.main([*command, name, *extra])
        assert seen["threads"] == threads
        assert f"decoder threads: {threads}" in capsys.readouterr().out.splitlines()  # no "expected 2" warning when asked for
        meta = json.loads(next(tmp_path.glob(f"*_{name}/*_meta.json")).read_text(encoding="utf-8"))
        assert meta["options"]["decode_threads"] == threads  # so the runs can be told apart later


@pytest.mark.parametrize("args", [["--source", "car", "--decode-threads", "0"], ["--source", "car", "--decode-threads", "12"],
                                  ["--source", "sim", "--decode-threads", "1"]])
def test_decode_threads_takes_only_1_or_2_and_only_on_the_car(args):
    with pytest.raises(SystemExit):
        run.parse_args(["race", *args])


# --- trial pilots (experiment, src/pilot/trial/) ---

def trial_args(pilot, speed="56", tmax="0xA0", *extra):
    return ["race", "--source", "car", "--pilot", pilot, "--speed", speed, "--throttle-max", tmax, *extra]


def test_race_car_builds_the_trial_pilot_with_the_car_camera(tmp_path, monkeypatch):
    from src.world import car

    video = tmp_path / "v.mp4"
    write_video(video, 12)
    seen = spy_race(monkeypatch)
    run.main(trial_args("trial", "56", "0xA0", "--video", str(video), "--car-port", "9", "--out", str(tmp_path)))
    assert type(seen["pilot"]).__name__ == "TrialPilot"
    assert seen["pilot"].detector.camera.pitch_deg == car.CAR_CAMERA_PITCH_DEG


@pytest.mark.parametrize("args", [
    trial_args("trial", "56", "0x96"),          # its speeds are bytes of --throttle-max 0xA0
    trial_args("trial", "40"),                  # the cap would cut the speed it needs in turns
    trial_args("trial", "56", "0xA0", "--turn-gas", "60"),
    trial_args("trial", "56", "0xA0", "--dead-zone", "5"),
], ids=["throttle-max", "slow", "turn-gas", "dead-zone"])
def test_race_car_refuses_wrong_trial_settings(args):
    with pytest.raises(SystemExit):
        run.parse_args(args)


def test_race_car_default_name_says_the_trial_pilot():
    assert run.parse_args(trial_args("trial")).name == "car_s56_tmA0_trial"


def test_sim_accepts_the_trial_pilot_with_the_stock_car():
    args = run.parse_args(["sim", "--pilot", "trial"])
    pilot = run.sim_pilot(args)
    assert type(pilot).__name__ == "TrialPilot" and pilot.detector.camera.pitch_deg == -0.7


@pytest.mark.parametrize("args", [
    ["sim", "--pilot", "trial", "--turn-gas", "60"],
    ["sim", "--dead-zone", "5"],  # no --pilot: the trial pilot
], ids=["sim-trial-gas", "sim-default-dz"])
def test_options_a_trial_pilot_would_ignore_are_refused(args):
    with pytest.raises(SystemExit):
        run.parse_args(args)


# ---- run.py dashboard ----
def test_ctrl_c_while_the_browser_opens_ends_every_dashboard_thread(monkeypatch):
    import threading
    import webbrowser

    def interrupted(url):
        raise KeyboardInterrupt

    monkeypatch.setattr(webbrowser, "open", interrupted)
    monkeypatch.setattr(run, "on_end_signals", lambda handler: None)  # do not change pytest's own signals
    try:
        run.main(["dashboard", "--source", "sim", "--no-record", "--port", str(free_tcp_port())])
    except KeyboardInterrupt:
        pass
    assert not [t.name for t in threading.enumerate() if t.name in ("dashboard-loop", "dashboard-guard")]


def free_tcp_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


@pytest.mark.parametrize("name", ["SIGHUP", "SIGTERM"])
def test_a_closed_terminal_stops_the_driving_car(name, tmp_path):
    import json
    import signal
    import subprocess
    import sys
    import time
    import urllib.request

    if sys.platform == "win32":
        pytest.skip("Windows has no such signal")
    video = tmp_path / "camera.mp4"
    writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"mp4v"), 25, (320, 180))
    for _ in range(500):
        writer.write(np.full((180, 320, 3), 90, np.uint8))
    writer.release()
    port = free_tcp_port()

    def api(**message):
        request = urllib.request.Request(f"http://127.0.0.1:{port}/api", json.dumps(message).encode(), {"Content-Type": "application/json"})
        with urllib.request.urlopen(request, timeout=2) as reply:
            return json.loads(reply.read())

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as car_socket:
        car_socket.bind(("127.0.0.1", 0))
        car_socket.settimeout(0.5)
        process = subprocess.Popen([sys.executable, "run.py", "dashboard", "--source", "car", "--video", str(video), "--pilot", "default",
                                    "--car-port", str(car_socket.getsockname()[1]), "--no-browser", "--no-record", "--port", str(port)],
                                   cwd=run.ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            for _ in range(150):
                try:
                    if api(id="p", seq=0)["link"] == "live":
                        break
                except OSError:
                    pass
                time.sleep(0.1)
            api(id="p", seq=1, action="mode", mode="manual")
            api(id="p", seq=2, action="start")
            for seq in range(3, 8):
                api(id="p", seq=seq, keys=["KeyW"])
                time.sleep(0.05)
            process.send_signal(getattr(signal, name))
            process.send_signal(getattr(signal, name))  # a closing terminal may send it twice
            assert process.wait(15) == 0
        finally:
            process.kill()
        throttle = []
        try:
            while True:
                throttle.append(car_socket.recv(99)[10])
        except TimeoutError:
            pass
    assert max(throttle) > 0x80 and throttle[-3:] == [0x80] * 3  # it drove, and the last packets are STOP


def test_the_dashboard_refuses_a_frame_timeout_that_its_guard_would_cut():
    assert run.parse_args(["dashboard", "--source", "sim", "--frame-timeout", "0.5"]).frame_timeout == 0.5
    with pytest.raises(SystemExit):
        run.parse_args(["dashboard", "--source", "sim", "--frame-timeout", "0.6"])
