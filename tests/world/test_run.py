"""Tests for run.py, the single entry point (D28): the `sim` sub-command records a short demo."""

import socket

import cv2
import numpy as np

import run


def test_sim_subcommand_writes_the_demo_video_and_returns_the_score(tmp_path, capsys):
    out = tmp_path / "demo.mp4"
    score = run.main(["sim", "--speed", "10", "--max-frames", "3", "--out", str(out)])
    assert out.exists() and score.frames == 3
    assert "departures" in capsys.readouterr().out  # the result line is printed


def test_race_subcommand_writes_original_and_overlay_videos(tmp_path, capsys):
    frames = run.main(["race", "--source", "sim", "--max-frames", "3", "--name", "t", "--out", str(tmp_path)])
    assert frames == 3
    assert len(list(tmp_path.glob("*_t_original.mp4"))) == 1 and len(list(tmp_path.glob("*_t_overlay.mp4"))) == 1
    assert "original" in capsys.readouterr().out


def test_race_default_name_has_speed_and_seed():
    args = run.parse_args(["race", "--source", "sim", "--speed", "15", "--seed", "2"])
    assert args.name == "sim_s15_seed2" and args.out.name == "races"


def test_race_on_the_car_path_with_a_video_file_and_a_local_receiver(tmp_path):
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
    frames = run.main(["race", "--source", "car", "--video", str(video), "--car-ip", "127.0.0.1",
                       "--car-port", str(rx.getsockname()[1]), "--name", "t", "--out", str(out)])
    first = rx.recv(64)
    rx.close()
    assert frames >= 1 and len(first) == 16  # at least one drive packet reached the "car"
    assert len(list(out.glob("*_t_original.mp4"))) == 1 and len(list(out.glob("*_t_overlay.mp4"))) == 1


def test_race_car_default_name_has_speed():
    args = run.parse_args(["race", "--source", "car", "--speed", "10"])
    assert args.name == "car_s10"


def test_sim_default_file_name_has_speed_and_seed():
    args = run.parse_args(["sim", "--speed", "15", "--seed", "2"])
    assert args.out.name == "demo_s15_seed2.mp4" and args.out.parent.name == "sim"
