"""Tests for run.py, the single entry point (D28): the `sim` sub-command records a short demo."""

import run


def test_sim_subcommand_writes_the_demo_video_and_returns_the_score(tmp_path, capsys):
    out = tmp_path / "demo.mp4"
    score = run.main(["sim", "--speed", "10", "--max-frames", "3", "--out", str(out)])
    assert out.exists() and score.frames == 3
    assert "departures" in capsys.readouterr().out  # the result line is printed


def test_sim_default_file_name_has_speed_and_seed():
    args = run.parse_args(["sim", "--speed", "15", "--seed", "2"])
    assert args.out.name == "demo_s15_seed2.mp4" and args.out.parent.name == "sim"
