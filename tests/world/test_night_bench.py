# Tests for the night benchmark summaries (src/world/sim/night_bench.py): the numbers it ranks a pilot by.
from src.world.sim import night_bench as nb


def row(clean, lap=None, exit_s=None, cp="15/15"):
    return {"clean": clean, "lap_time_s": lap, "first_exit_s": exit_s, "checkpoints": cp}


def test_sim_summary_counts_clean_laps_and_takes_medians():
    s = nb.sim_summary([row(True, 40.0), row(True, 50.0), row(False, None, 4.0, "3/15")])
    assert (s["clean"], s["runs"]) == (2, 3)
    assert s["median_lap_s"] == 45.0  # only the clean laps count for the lap time
    assert s["median_first_exit_s"] == 4.0


def test_sim_summary_without_any_lap_or_exit():
    s = nb.sim_summary([row(False, None, None, "5/15")])
    assert s["median_lap_s"] is None and s["median_first_exit_s"] is None


def test_video_summary_weights_by_frames():
    rows = [{"video": "a", "frames": 100, "found": 1.0, "jumps": 0, "jump_rate": 0.0},
            {"video": "b", "frames": 300, "found": 0.5, "jumps": 6, "jump_rate": 0.02}]
    s = nb.video_summary(rows)
    assert s["found"] == (100 + 150) / 400
    assert s["jump_rate"] == 6 / 400
    assert s["worst_found"] == (0.5, "b")


def test_suites_are_the_fixed_benchmark():
    # The benchmark must not change between before and after: the suites and the seeds are fixed.
    assert nb.SEEDS == (1, 2, 3, 4, 5)
    assert nb.SUITES["real_track1"] == ("track1", "real", 0.0)
    assert nb.RACE_SPEED == 30 and nb.RACE_THROTTLE_MAX == 0xA0
