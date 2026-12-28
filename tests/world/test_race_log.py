"""Tests for race_log: one folder per race, a telemetry row per processed frame, a meta file. Logging never stops a race."""

import csv
import json
import shutil

import numpy as np
import pytest

import run
from src.common import Command, CommandSink, Frame, FrameSource, Pilot, PilotOutput
from src.world import race
from src.world.car import speed_to_byte, wheel_to_byte
from src.world.race import RaceRecorder, run_race
from src.world.race_log import HEADER, RaceMeta, Telemetry, git_state, new_race_dir


def frame(index, t, skipped=()):
    return Frame(np.zeros((36, 64, 3), np.uint8), index, t, skipped)


def output(wheel=60, speed=30, found=True):
    return PilotOutput(Command(wheel, speed), ((1, 2), (3, 4)), found)


def rows(path):
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


class Debug:
    """The fields of ControlDebug that the telemetry reads."""

    state, raw_wheel, offset, heading, bend = "FOLLOW", 71.25, 1.5, 0.02, 0.4
    visible_cm, edge_cm, boost = 33.0, -5.0, 0.0


class ControllerPilot(Pilot):
    def __init__(self):
        self.controller = type("C", (), {"debug": Debug()})()

    def process(self, frame):
        return output()

    def reset(self):
        pass


class StatePilot(ControllerPilot):
    """Like TrialPilot: a state, no controller."""

    def __init__(self):
        self.state = "RECOVER"


class Source(FrameSource):
    """A list of frames; `now` is the clock of the frame timestamps, like the car camera."""

    def __init__(self, frames, now=None):
        self.frames = list(frames)
        if now is not None:
            self.now = now

    def latest(self):
        return self.frames.pop(0) if self.frames else None

    def close(self):
        pass


class Sink(CommandSink):
    def send(self, command, frame):
        pass

    def close(self):
        pass


def test_new_race_dir_never_reuses_a_folder(tmp_path):
    first = new_race_dir(tmp_path / "races", "2026-12-24_trial")
    second = new_race_dir(tmp_path / "races", "2026-12-24_trial")
    third = new_race_dir(tmp_path / "races", "2026-12-24_trial")
    assert [p.name for p in (first, second, third)] == ["2026-12-24_trial", "2026-12-24_trial_2", "2026-12-24_trial_3"]
    assert first.is_dir() and second.is_dir() and third.is_dir()


def test_telemetry_row_with_the_controller_debug_values(tmp_path):
    log = Telemetry(tmp_path / "t.csv", ControllerPilot(), throttle_max=0xA0)
    log.row(frame(7, 1.25, (1.17, 1.21)), output(60, 30), frame_age_ms=12.34, pilot_ms=8.0, overlay_ms=2.0, loop_ms=38.0)
    log.close()
    (row,) = rows(tmp_path / "t.csv")
    assert tuple(row) == HEADER
    assert row["time"] == "1.250" and row["frame"] == "7" and row["skipped"] == "2"
    assert [row[k] for k in ("frame_age_ms", "pilot_ms", "overlay_ms", "loop_ms")] == ["12.3", "8.0", "2.0", "38.0"]
    assert row["state"] == "FOLLOW" and row["line_found"] == "1" and row["wheel"] == "60" and row["speed"] == "30"
    assert int(row["steer_byte"]) == wheel_to_byte(60) and int(row["throttle_byte"]) == speed_to_byte(30, 0xA0)
    assert float(row["raw_wheel"]) == 71.25 and float(row["edge_cm"]) == -5.0 and float(row["visible_cm"]) == 33.0


def test_telemetry_of_a_pilot_without_a_controller_keeps_its_state_and_leaves_the_rest_empty(tmp_path):
    log = Telemetry(tmp_path / "t.csv", StatePilot(), throttle_max=None)  # None: a car without bytes (stock simulator)
    log.row(frame(0, 0.0), output(found=False), frame_age_ms=None, pilot_ms=1.0, overlay_ms=1.0, loop_ms=None)
    log.close()
    (row,) = rows(tmp_path / "t.csv")
    assert row["state"] == "RECOVER" and row["line_found"] == "0"
    for name in ("frame_age_ms", "loop_ms", "steer_byte", "throttle_byte", "raw_wheel", "offset", "boost"):
        assert row[name] == ""


def test_a_telemetry_error_prints_once_and_switches_the_log_off(tmp_path, capsys):
    log = Telemetry(tmp_path / "t.csv", ControllerPilot(), throttle_max=0xA0)
    for _ in range(3):
        log.row(None, output(), frame_age_ms=1, pilot_ms=1, overlay_ms=1, loop_ms=1)  # None: a broken frame
    log.close()
    log.close()
    assert capsys.readouterr().out.count("telemetry stopped") == 1


def test_a_telemetry_file_that_cannot_be_opened_does_not_raise(tmp_path, capsys):
    log = Telemetry(tmp_path / "missing" / "t.csv", ControllerPilot(), throttle_max=None)
    log.row(frame(0, 0.0), output(), frame_age_ms=None, pilot_ms=1, overlay_ms=1, loop_ms=None)
    log.close()
    assert capsys.readouterr().out.count("telemetry stopped") == 1


def test_the_four_times_come_from_the_clocks(tmp_path, monkeypatch):
    # Fake clocks in seconds: the recorder's clock moves 2 ms per reading, the camera clock is fixed per frame.
    ticks = iter(i * 0.002 for i in range(100))
    ages = iter([0.110, 0.160])
    log = Telemetry(tmp_path / "t.csv", ControllerPilot(), throttle_max=None)
    recorder = RaceRecorder(tmp_path, "r", fps=20, clock=lambda: next(ticks), telemetry=log)
    source = Source([frame(0, 0.1), frame(1, 0.15)], now=lambda: next(ages))
    run_race(source, ControllerPilot(), [Sink()], recorder)
    first, second = rows(tmp_path / "t.csv")
    assert first["pilot_ms"] == "2.0" and second["pilot_ms"] == "2.0"
    assert first["overlay_ms"] == "2.0" and second["overlay_ms"] == "2.0"
    assert first["loop_ms"] == "" and second["loop_ms"] == "8.0"  # 4 readings of 2 ms between two frames
    assert first["frame_age_ms"] == "10.0" and second["frame_age_ms"] == "10.0"


def test_a_source_without_a_clock_leaves_the_frame_age_empty(tmp_path):
    log = Telemetry(tmp_path / "t.csv", ControllerPilot(), throttle_max=None)
    recorder = RaceRecorder(tmp_path, "r", fps=20, telemetry=log)
    run_race(Source([frame(0, 0.0)]), ControllerPilot(), [Sink()], recorder)
    assert rows(tmp_path / "t.csv")[0]["frame_age_ms"] == ""


def test_a_failing_telemetry_does_not_stop_the_race(tmp_path, capsys):
    class BrokenPilot(ControllerPilot):
        @property
        def state(self):
            raise RuntimeError("no state")

    broken = BrokenPilot()
    del broken.controller
    log = Telemetry(tmp_path / "t.csv", broken, throttle_max=None)
    recorder = RaceRecorder(tmp_path, "r", fps=20, telemetry=log)
    assert run_race(Source([frame(0, 0.0), frame(1, 0.05)]), broken, [Sink()], recorder) == 2
    assert capsys.readouterr().out.count("telemetry stopped") == 1


def test_meta_is_written_at_the_start_and_completed_at_the_end(tmp_path):
    git = {"branch": "b", "commit": "c", "uncommitted_changes": True}
    meta = RaceMeta(tmp_path / "m.json", "2026-12-24_t", {"speed": 30, "video": run.Path("C:/Users/x/v.mp4")}, git)
    start = json.loads((tmp_path / "m.json").read_text(encoding="utf-8"))
    assert start["name"] == "2026-12-24_t" and start["commit"] == "c" and start["uncommitted_changes"] is True
    assert start["options"] == {"speed": 30, "video": "v.mp4"}  # no full path: it holds the user name
    assert start["started_at"] and "ended_at" not in start and "pilot_ms" in start["telemetry_columns"]
    recorder = RaceRecorder(tmp_path, "r", fps=20)
    recorder.write(frame(0, 0.0), output())
    recorder.close()
    meta.finish("Ctrl+C", recorder)
    end = json.loads((tmp_path / "m.json").read_text(encoding="utf-8"))
    assert end["end_reason"] == "Ctrl+C" and end["stats"]["processed"] == 1
    assert end["first_frame_at"] and end["ended_at"]


def test_a_meta_file_that_cannot_be_written_does_not_raise(tmp_path, capsys):
    meta = RaceMeta(tmp_path / "missing" / "m.json", "n", {}, {})
    meta.finish("end", RaceRecorder(tmp_path, "r", fps=20))
    assert "meta file not written" in capsys.readouterr().out


def test_git_state_of_this_repository_and_of_a_plain_folder(tmp_path):
    if not (run.ROOT / ".git").exists() or shutil.which("git") is None:
        pytest.skip("no git here: the project was downloaded as a ZIP")
    here = git_state(run.ROOT)
    assert here["commit"] and isinstance(here["uncommitted_changes"], bool)
    assert git_state(tmp_path / "nowhere") == {"branch": None, "commit": None, "uncommitted_changes": None}


# --- the whole thing through run.py ---


def race_folder(tmp_path):
    (folder,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    return folder


@pytest.mark.parametrize("extra", [["--car", "real", "--pilot", "real"], ["--car", "real", "--pilot", "trial"]])
def test_run_race_leaves_one_folder_with_five_files(tmp_path, extra):
    frames = run.main(["race", "--source", "sim", "--max-frames", "4", "--name", "t", "--out", str(tmp_path), *extra])
    folder = race_folder(tmp_path)
    name = folder.name
    assert sorted(p.name for p in folder.iterdir()) == [
        f"{name}.csv", f"{name}_meta.json", f"{name}_original.mp4", f"{name}_overlay.mp4", f"{name}_telemetry.csv"]
    log = rows(folder / f"{name}_telemetry.csv")
    assert len(log) == frames == 4 and log[0]["state"] and log[0]["steer_byte"] and log[0]["frame_age_ms"] == ""
    meta = json.loads((folder / f"{name}_meta.json").read_text(encoding="utf-8"))
    assert meta["stats"]["processed"] == 4 and meta["end_reason"] == "max frames"


def test_the_same_race_name_twice_keeps_both(tmp_path):
    for _ in range(2):
        run.main(["race", "--source", "sim", "--max-frames", "2", "--name", "t", "--out", str(tmp_path)])
    first, second = sorted(p.name for p in tmp_path.iterdir())
    assert second == first + "_2" and (tmp_path / second / f"{second}_original.mp4").exists()


@pytest.mark.parametrize("error, reason", [(KeyboardInterrupt, "Ctrl+C"), (ValueError, "error: ValueError")])
def test_the_meta_file_says_why_a_race_stopped(tmp_path, monkeypatch, error, reason):
    def stopped_race(source, pilot, sinks, recorder, max_frames):
        for sink in sinks:
            sink.close()
        recorder.close()
        source.close()
        raise error("boom")

    monkeypatch.setattr(race, "run_race", stopped_race)
    argv = ["race", "--source", "sim", "--max-frames", "2", "--name", "t", "--out", str(tmp_path)]
    if error is ValueError:
        with pytest.raises(ValueError):
            run.main(argv)
    else:
        run.main(argv)
    folder = race_folder(tmp_path)
    meta = json.loads((folder / f"{folder.name}_meta.json").read_text(encoding="utf-8"))
    assert meta["end_reason"] == reason
