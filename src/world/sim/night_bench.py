"""Night benchmark: one fixed, repeatable score for the pilot, used before and after every fix (docs/night_report.md).
Simulator: seeds 1..5 per suite. Videos: the recorded real races replayed through the real-car detector (no driving)."""

from __future__ import annotations

import argparse
import concurrent.futures
import dataclasses
import json
import statistics
import time
from pathlib import Path

SEEDS = (1, 2, 3, 4, 5)  # the same 5 seeds as bench.py (the seed changes only the image noise)
LAP_MAX_S = 60.0  # a clean lap is under 60 s (assignment, NFR-03)
RACE_SPEED = 30  # the speed of the car races (`run.py race --speed 30 --throttle-max 0xA0`, status 2026-12-17/19)
RACE_THROTTLE_MAX = 0xA0  # the byte at 100 % on the car; run.py refuses the real pilot on the car without it
SLOW_PICTURE_S = 0.3  # extra picture age in the "slow" suite: total delay 0.3 + 0.4 = 0.7 s (ESTIMATE, the middle of
#                       random_bench.py's 0.4-1.1 s range; the stream alone measured 0.635 s, an upper limit)
# Suites: name -> (track, car, picture age in s). "real" = `run.py sim --car real --pilot real` as the car races.
SUITES = {
    "real_track1": ("track1", "real", 0.0),
    "real_road1": ("road1", "real", 0.0),
    "slow_track1": ("track1", "real", SLOW_PICTURE_S),
    "stock_k6": ("k6", "stock", 0.0),  # regression guard: default car, default pilot (25/25 clean laps on 2026-12-08)
}
RACES = Path("outputs/races")
# The newest real-car race videos (white lecturer track 2026-12-14, track1 2026-12-19). Fixed list: same set every run.
VIDEO_GLOBS = ("2026-12-14_lect1_*_original.mp4", "2026-12-19_*_original.mp4")
JUMP_FRACTION = 0.05  # a path that moves more than 5 % of the image width in one frame (40 ms) is a jump (ESTIMATE)
NEAR_ROW = 0.8  # the row where the jump is measured: 80 % of the image height, close to the car


def make_pilot(car: str):
    """The pilot as `run.py sim` builds it: the car's real pilot on the measured car, the default pilot otherwise."""
    import run
    from src.pilot.lane_pilot import LanePilot

    if car == "real":
        pilot = run.car_pilot("real")
    else:
        pilot = LanePilot()
    pilot.set_max_speed(RACE_SPEED)
    return pilot


def run_sim(suite: str, seed: int) -> dict:
    """One simulator run; returns the numbers of one row."""
    from src.world.sim.loop import drive, offroad_spans
    from src.world.sim.measured_car import MeasuredParams
    from src.world.sim.params import SimParams
    from src.world.sim.random_bench import OldPicturePilot
    from src.world.sim.simulator import Simulator
    from src.world.sim.track import Track

    track_name, car, age_s = SUITES[suite]
    params = MeasuredParams(seed=seed, throttle_max=RACE_THROTTLE_MAX) if car == "real" else SimParams(seed=seed)
    sim = Simulator(params, Track(params, name=track_name))
    pilot = make_pilot(car)
    if age_s > 0:
        pilot = OldPicturePilot(pilot, age_s, params.control_hz)
    score = drive(sim, pilot, max_frames=int(LAP_MAX_S * params.control_hz))
    spans = offroad_spans(sim.track, sim.path, params.control_hz)
    clean = score.full_lap and score.lap_time_s is not None and score.lap_time_s < LAP_MAX_S and score.departures == 0
    return {"suite": suite, "seed": seed, "clean": clean, "lap_time_s": score.lap_time_s, "departures": score.departures,
            "checkpoints": f"{score.checkpoints_passed}/{score.checkpoints_total}",
            "first_exit_s": spans[0][0] if spans else None, "line_found": score.line_found_frames / max(1, score.frames)}


def replay_video(path: str) -> dict:
    """Detector only, frame by frame at the recorded rate: share of frames with the line, and jumps of the path."""
    import cv2

    import run
    from src.pilot.lane_detector import LaneDetector

    detector = LaneDetector(run.car_pilot("real").config.detector)  # the real-car detector with the car camera
    cap = cv2.VideoCapture(path)
    frames = found = jumps = pairs = 0
    last_x = None
    while True:
        ok, image = cap.read()
        if not ok:
            break
        frames += 1
        est = detector.detect(image)
        h, w = image.shape[:2]
        x = est.x_at_row(NEAR_ROW * h) if est.found else None
        found += est.found
        if x is not None and last_x is not None:
            pairs += 1
            jumps += abs(x - last_x) > JUMP_FRACTION * w
        last_x = x
    cap.release()
    if frames == 0:  # a missing, empty or broken file would add nothing and hide that the video set changed
        raise SystemExit(f"no frames in {path}: the file is missing, empty or not a video")
    return {"video": Path(path).name, "frames": frames, "found": found / max(1, frames), "jumps": jumps,
            "jump_rate": jumps / max(1, pairs)}


def sim_summary(rows: list[dict]) -> dict:
    exits = [r["first_exit_s"] for r in rows if r["first_exit_s"] is not None]
    laps = [r["lap_time_s"] for r in rows if r["clean"]]
    return {"clean": sum(r["clean"] for r in rows), "runs": len(rows),
            "median_lap_s": statistics.median(laps) if laps else None,
            "median_first_exit_s": statistics.median(exits) if exits else None,
            "checkpoints": [r["checkpoints"] for r in rows]}


def video_summary(rows: list[dict]) -> dict:
    frames = sum(r["frames"] for r in rows)
    return {"videos": len(rows), "frames": frames,
            "found": sum(r["found"] * r["frames"] for r in rows) / max(1, frames),
            "jump_rate": sum(r["jumps"] for r in rows) / max(1, sum(r["frames"] for r in rows)),
            "worst_found": min((r["found"], r["video"]) for r in rows) if rows else None}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Night benchmark (simulator suites + real video replay).")
    parser.add_argument("--suites", default=",".join(SUITES), help="comma list of suites, or 'none'")
    parser.add_argument("--videos", choices=["yes", "no"], default="yes")
    parser.add_argument("--label", default="run", help="name of the JSON file in outputs/bench/")
    parser.add_argument("--workers", type=int, default=10)
    args = parser.parse_args(argv)
    suites = [] if args.suites == "none" else args.suites.split(",")
    videos = sorted(str(p) for g in VIDEO_GLOBS for p in RACES.glob(g)) if args.videos == "yes" else []
    if args.videos == "yes" and not videos:  # an empty video result would look like a run with nothing wrong
        raise SystemExit(f"no race videos in {RACES} (looked for {', '.join(VIDEO_GLOBS)}); use --videos no to skip them")
    start = time.time()
    with concurrent.futures.ProcessPoolExecutor(args.workers) as pool:
        sim_jobs = {s: [pool.submit(run_sim, s, seed) for seed in SEEDS] for s in suites}
        video_jobs = [pool.submit(replay_video, v) for v in videos]
        result = {"label": args.label, "sim": {}, "video": {}}
        for s, jobs in sim_jobs.items():
            rows = [j.result() for j in jobs]
            result["sim"][s] = {"summary": sim_summary(rows), "rows": rows}
            print(f"{s}: {result['sim'][s]['summary']}", flush=True)
            for r in rows:
                print(f"   seed {r['seed']}: clean={r['clean']} lap={r['lap_time_s']} dep={r['departures']} "
                      f"cp={r['checkpoints']} first_exit={r['first_exit_s']} found={r['line_found']:.2f}", flush=True)
        if video_jobs:
            rows = [j.result() for j in video_jobs]
            result["video"] = {"summary": video_summary(rows), "rows": rows}
            print(f"videos: {result['video']['summary']}")
            for r in rows:
                print(f"   {r['video']}: frames={r['frames']} found={r['found']:.3f} jumps={r['jumps']}")
    result["seconds"] = round(time.time() - start)
    out = Path("outputs/bench") / f"{args.label}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=1))
    print(f"written {out} ({result['seconds']} s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
