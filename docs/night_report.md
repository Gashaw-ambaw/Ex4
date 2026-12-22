# Night report, 2026-12-22 (branch `fix/autonomy`)

Goal: make the pilot (lane detection, steering, control) better, measured by one fixed benchmark.
Good = a full lap under 60 s with no departure, in 5 of 5 simulator runs, and stable detection on the race videos.

## Assumptions and open decisions (no questions asked tonight)
1. **First commit.** The only uncommitted files were 42 race videos in `outputs/races/` (809 MB, MEASURED, `git status`).
   Not committed: `.git` is already 1.9 GB (open item in the roadmap) and a commit on `main` could be pushed by mistake.
   Nothing else was uncommitted, so `main` at `a6b876e` is the checkpoint. **Open:** commit the videos or not.
2. **Zones.** The request names the pilot (steering, control, image decoding), so PILOT files are edited on this branch
   without asking per edit. `src/common/` (frozen contract) is not touched. **Open:** A should review the pilot changes.
3. **Shared files** (`docs/status.md`, `docs/decisions.md`, `AI_USAGE.md`, `local/roadmap.md`) are not edited tonight;
   the proposed lines are at the end of this report.
4. **Benchmark** (fixed before the baseline, not changed after): `python -m src.world.sim.night_bench`.
   - `real_track1`, `real_road1`: measured car (`--car real`), real pilot, speed 30, `--throttle-max 0xA0`
     (the car race settings), command delay 400 ms, seeds 1..5. These decide "good".
   - `slow_track1`: the same on track1 with a picture 0.3 s old (total delay 0.7 s, ESTIMATE). Reported, not required.
   - `stock_k6`: default car and pilot; regression guard only.
   - Videos: the 22 real race videos of 2026-12-14 (lecturer track) and 2026-12-19 (track1) through the real-car
     detector: share of frames with the line, and jumps (path at 80 % height moves > 5 % of the width in one frame,
     ESTIMATE). The videos include the off-road end of each race, so 100 % is not expected.

## Result in short
- **Not reached:** no clean lap with the measured car in the simulator (real_track1, real_road1, slow_track1: 0/5,
  as at the start). Every pilot change tried was rejected by the keep rule (numbers in Steps).
- **Kept:** the benchmark itself; the car stream decoded with 2 FFmpeg threads (send-to-read 503 -> 110 ms on a local
  live stream), which removes about 0.39 s of the measured 0.64 s real loop; `run.py race` shows the thread count.
- **Why no lap:** the measured car turns too wide for the bends it meets badly placed (road1's left U-turn after a
  right bend, track1's S); its camera sees about 20-25 cm, too little to plan the approach; simple line shifts move
  the failure to another corner. With 0.7 s of delay it leaves at the first corner whatever the pilot does.

## Baseline (MEASURED, `night_bench --label baseline`, commit a6b876e, 2026-12-22 20:47-21:00)
| Suite | Clean laps | First exit (median) | Checkpoints |
|---|---|---|---|
| real_track1 | 0 / 5 | 13.7 s | 6-8 / 12 |
| real_road1 | 0 / 5 | 21.25 s | 9 / 12 |
| slow_track1 | 0 / 5 | 4.5 s | 2 / 12 |
| stock_k6 | 5 / 5 (median lap 39.05 s) | - | 15 / 15 |

Videos (22, 11 476 frames): line found 83.1 %, jumps 0.038 per frame; worst `2026-12-19_b_tg70_r1` 44 %.
The track1 races of 2026-12-19 are the weakest (62-91 % found, 18-75 jumps each); the lecturer track 74-98 %.
Note: `slow_track1` leaves at 4.5 s at the first corner (a left turn, the top-right corner of the track1 picture); the real races of 2026-12-19 left at about 4.6 s at the
same corner (status.md). So a total delay of about 0.7 s reproduces the real failure (MEASURED, simulator, 5 seeds).
Traces (seed 1): at the exit the wheel is at full lock for 1-2.5 s and the path asks 2-4 times the car's tightest
curvature (`tight` 2-3.8): on track1 at full right, on road1 at full left; in `slow_track1` the turn starts when the
car is already in the corner (0.7 s of delay = 11 cm at 16 cm/s).

## Diagnosis (3 agents + own runs; scripts in the session scratch folder, not in the repo)
- **Detection (a).** Not the cause of the 4.6 s exit: on 5 track1 races the line is found in 98-100 % of frames from
  frame 20 until it leaves the image at full lock (4.07-4.20 s). The far leg of a corner is chained in 8 of 21 frames
  (dashes 12-30 cm away rejected as "thin"); `near_dash_range_cm` 30 gives 17 of 21 and turns in up to 4 frames
  earlier in replay. Colour order (BGR), size and smoothing are fine; detector 40 ms per frame (busy laptop).
- **Delay (c).** Real steering loop 0.62-0.66 s (median 0.64, 9 races, yaw in the video vs CSV wheel; the method
  gives 0.40 s on the simulator's 400 ms). Simulator with 0.64 s total: exit at 4.60 s, same corner, 2/12, like the car.
  OpenCV decodes the stream with 12 FFmpeg threads: 495-499 ms send-to-read on a local live H.264 stream, 106-112 ms
  with 2 threads (MEASURED, laptop). `slow_track1` (0.7 s) is therefore close to the real car.
- **Control (b).** MEASURED in the simulator (real profile, 400 ms), scripts `diag_b`: in the 2 s before each exit the
  wheel is at full lock and the line asks 1.5-3.8 times the car's tightest curvature; over whole runs the ask is
  beyond the car in 49-57 % of frames, full lock in 35-46 %. road1 with zero delay still fails (19.9 s, 9/12); with the
  full-left radius 12.9 cm instead of 15.6 it laps (29.65 s). track1: 25 % tighter radii alone 1/3 clean, with zero
  delay too 2/2 clean. Bug: at full lock the pose prediction uses the straight speed (17.7 cm/s for 30 %) where the
  car does 9.0 cm/s, so it predicts 27-33 degrees of turn over 0.42 s for 13-16 real. Dead-zone and trim compensation
  agree with the simulated car within 1 %. Worse: lookahead 10, wide entry on both sides, edge nudge without its check.
- **Geometry (own).** road1's bottom-left corner can be driven by a full-left arc of 15.6 cm (479 arc centres keep
  the car point on the road with 8 cm straight before and after; 18 cm also works), so the corner itself is not too
  tight: the car arrives there still heading south-west from the bend before (trace seed 1).
- **Physics (own, oracle).** Seed 1, 400 ms: a car that turns 20 % tighter laps road1 (25.5 s); track1 fails at 1.2x
  (12.4 s) and laps at 1.5x (21.45 s); 100-250 ms delay with the real radius still fails on both. Existing pilot options
  (racing line 0.5/1.0, corner turn-in 25, lookahead 12, turn gas 50, no wide entry) give no clean lap (seed 1);
  predicting the pose from the commands already sent (instead of the current wheel) changes nothing on track1.
- Tests at the start: 581 passed, 2 timing tests failed under load (known flaky: `test_real_time_budget_on_real_frame`,
  `test_edge_detection_stays_fast_at_1280x720`) (MEASURED, `pytest -q tests`, 21:10).

## Steps
| Time | Change | Before | After | Kept? |
|---|---|---|---|---|
| 21:36 | Fix 1: `car.py` opens the stream with 2 FFmpeg decoder threads (fallback: plain open), 4 tests first | send-to-read 503 ms (median, local live H.264 stream through `CarFrameSource`, 12 threads) | 110 ms (p90 151 ms), 0 frames skipped; `tests/world` 335 passed | Yes. Not visible in the simulator (no decoder there); real loop expected about 0.64 -> 0.25 s (ESTIMATE). Side effect: an unreachable car now gives the error after 154 s instead of 124 s (MEASURED) |
| 21:55 | Fix 3 trial: `near_dash_range_cm` 12 -> 30 (`REAL_CAR_DETECTOR`) | track1 0/5, checkpoints 34, exit 13.7 s; road1 0/5, 45, 21.25 s; slow 0/5, 10, 4.5 s; videos found 83.12 %, jumps 0.0380/frame | track1 0/5, 35, 14.5 s; road1 0/5, 45, 21.3 s; slow 0/5, 10, 4.5 s; videos 83.35 %, 0.0366/frame | No: +1 checkpoint is inside the seed spread (2); reverted |
| 22:05 | Fix 2a: pose prediction at full lock with the turn loss 0.45 (`predict_turn_loss`, 6 tests first) | as above; stock_k6 5/5, 39.05 s | track1 0/5, 34, 14.75 s; road1 0/5, 45, 21.6 s; slow 0/5, 10, 4.5 s; stock_k6 5/5, 39.05 s | No: no suite better beyond the spread |
| 22:09 | Fix 2b: pose prediction from the commands sent in the last 0.42 s (`predict_from_commands`) | as above | track1 0/5, 34, 13.35 s; road1 0/5, 45, **16.8 s**; slow 0/5, 10, 4.65 s | No: road1 leaves 4.45 s earlier. Code of 2a/2b parked on the local branch `trial/pose-prediction` (f487fbd), not on this branch |
| 22:25 | Screen (scratch, seeds 1-2): wide entry held until turn-in + corner turn-in 20/26 cm (also both sides, corner 30 degrees) | track1 14.55 / 13.2 s; road1 21.25 / 21.3 s | track1 13.3-14.6 s, 6-7/12; road1 19.65-21.45 s, 9/12 | No: the top-left corner is passed again, the U-turn still fails |
| 22:25 | Code review (agent) of tonight's code: 0 high, 2 medium (a silent fallback to 12 threads; decoder headroom under race load), 3 low (older OpenCV raises instead of failing the open; `jump_rate` per pair in rows but per frame in the summary; a missing video gives a silent empty result) | - | fixes for the silent fallback, the older OpenCV and the missing videos in progress; headroom and `jump_rate` go to the open items | - |
| 22:20 | `run.py race` prints `decoder threads: N` after the backend line (car day check of fix 1), test first | - | `tests/world` 338 passed | Yes |
| 22:19 | Information only (scratch): stop for 0.8-1.2 s when a turn appears ahead, so the old picture catches up | slow_track1 exits 4.5 s, 2/12; track1 14.55 s, 8/12 | slow_track1 6.6-9.3 s, still 2/12; track1 28-35 s, 6-7/12 | No: later only by the time stopped, no corner more |
| 22:15 | Fix 4 screen (scratch patch, seeds 1-2): wide entry held until the car turns into the left bend | track1 exits 14.55 / 13.2 s; road1 21.25 / 21.3 s | track1 14.2 / 14.55 s; road1 **9.85 / 9.8 s** (top-left corner: held wide, the 15.6 cm arc runs off the outer edge); both sides: track1 15.05 / 15.05, road1 9.85 / 9.9 | No: not implemented. Also screened, no gain (seed 1): lookahead 18/21, S anticipation 0.3/0.6, wide entry 2-6 cm on right bends, wide entry 5-6 cm, tight slow-down from 0.5, latency 0.75/1.0 with and without corner turn-in |

## Still broken
- No clean lap in `real_track1`, `real_road1` or `slow_track1` (0/5 each). The deciding failures are bends where the
  measured car (left 15.6 cm, right 12.9 cm) arrives badly placed after the bend before: road1's left U-turn,
  track1's S (left hairpin, then right lobe). The 0.7 s suite still leaves at the first left corner (4.5 s).
- Fix 1 is not yet measured on the car; the real loop after it is an ESTIMATE (about 0.25 s).
- Video "stable detection" is a guard only (no on-road labels for 17 of the 22 videos).

## Open decisions for B (and A)
1. Commit the 42 race videos or not (809 MB; `.git` is already 1.9 GB).
2. Car day: run `stream_latency` and a race with fix 1, then measure the loop again (yaw lag); set the pilot's
   `latency_s` and the simulator delay from that number.
3. Film full-lock circles per throttle byte (0x93, 0x96, 0x9A) and decide whether the simulator should model a
   turning radius that depends on throttle (today it does not, so `--turn-gas` cannot help in the simulator).
4. The real road width of the lecturer's track (road1 uses 9.7 cm, ESTIMATE from a photo).
5. Decoder headroom: 1 thread could not keep up on this laptop; check 2 threads while a race runs (pilot + 2 video
   writers) before car day.
6. Benchmark detail for later (not changed tonight): the video `jump_rate` is per pair of frames in each row but per
   frame in the summary; a more found line raises the per-frame number.
7. The pose-prediction fix (local branch `trial/pose-prediction`): the bug is real (the prediction drives 2x too far
   at full lock), but it gave no simulator gain; A to decide whether to try it on the car.

## Proposed lines for the shared files (B decides)
- `docs/decisions.md`: "D44: the car stream is opened with 2 FFmpeg decoder threads (`car.py` `DECODE_THREADS`).
  Why: OpenCV's default (12 threads here) added about 0.39 s of delay; 2 threads: send-to-read 110 ms instead of
  503 ms on a local live H.264 stream (MEASURED 2026-12-22); 1 thread could not keep up."
- `docs/status.md` (B row, 2026-12-22): "Night run on `fix/autonomy`: night benchmark (`night_bench`, simulator suites
  + 22 race videos) and baseline; real loop delay 0.64 s measured from 9 races (yaw vs CSV wheel), 0.39 s of it from
  12 FFmpeg decoder threads: now 2 (local stream 503 -> 110 ms, MEASURED); pilot changes tried (pose prediction,
  near dash 30, wide entry held, others), none kept by the benchmark rule; no clean lap with the measured car on
  track1/road1 in the simulator (0/5). Not run on the car."
- `AI_USAGE.md`: "2026-12-22 | B | Claude Code (night run, agents): benchmark, diagnosis (detection, control, delay),
  decoder-thread fix, rejected pilot trials | reviewed by B: pending".
- `local/roadmap.md` Now: "Car day: race with the 2-thread stream (`stream_latency` before/after, yaw lag of a new
  race), then set `latency_s` and the simulator delay; full-lock circles per throttle byte."
