# Night report, 2026-12-22 (branch `fix/autonomy`)

Goal: make the pilot (lane detection, steering, control) better, measured by one fixed benchmark.
Good = a full lap under 60 s with no departure, in 5 of 5 simulator runs, and stable detection on the race videos.

## Result in short
- **Not reached:** no clean lap with the measured car in the simulator (real_track1, real_road1, slow_track1: 0/5,
  as at the start). Every pilot change tried or screened was rejected by the keep rule ([fix plan](fix_plan.md), Steps below).
- **Kept:** the benchmark (`src/world/sim/night_bench.py`); the car stream decoded with 2 FFmpeg threads
  (send-to-read 503 -> 110 ms on a local live stream, MEASURED), which should remove about 0.39 s of the measured
  0.64 s real loop (ESTIMATE: local stream, not the car); `run.py race` prints the thread count and warns if it is
  not 2; the benchmark stops when no race video is found or one has 0 frames; a reachability check of a corner for
  the measured car (`src/world/sim/reach.py`).
- **Why no lap:** the turning radius alone is not the cause. A search on the simulator road (point car, no delay)
  finds a line past both failing corners for the measured car (full left 15.6 cm, full right 12.9 cm, MEASURED by A,
  D37). On the pilot's own line, the margin is below 1 cm about 6 s before the exit, and road1 can no longer be saved
  4.9 s before it (MEASURED, `reach.py`, seed 1). The pilot sees only 20-31 cm ahead (MEASURED, simulator). Simple
  line shifts only moved the failure (Diagnosis, Reachability). With 0.7 s of delay (ESTIMATE, Assumptions) it left
  at the first corner with every change run on slow_track1 tonight.

## Assumptions (no questions asked tonight)
1. **First commit.** The only uncommitted files were 42 race videos in `outputs/races/` (809 MB, MEASURED,
   `git status`). Not committed (`.git` is already 1.9 GB; a commit could be pushed by mistake), so `main` at
   `a6b876e` is the checkpoint.
2. **Zones.** The request named the pilot, so PILOT files were tried on this branch without asking per edit; no
   PILOT change is left on this branch (the tried code is on the local branch `trial/pose-prediction`). `src/common/`
   was not touched.
3. **Shared files** (`docs/status.md`, `docs/decisions.md`, `AI_USAGE.md`, `local/roadmap.md`) were not edited; the
   proposed lines are at the end.
4. **Benchmark** (fixed before the baseline, not changed after): `python -m src.world.sim.night_bench`.
   - `real_track1`, `real_road1` decide "good": measured car (`--car real`), real pilot, speed 30, `--throttle-max
     0xA0` (the car race settings), command delay 400 ms (MEASURED by A, `measured_car.py`), seeds 1..5.
   - `slow_track1`: the same on track1 with a picture 0.3 s old (total 0.7 s, ESTIMATE). Guard: must not get worse.
   - `stock_k6`: default car and pilot. Guard.
   - Videos: the 22 real race videos of 2026-12-14 (lecturer track) and 2026-12-19 (track1) through the real-car
     detector: share of frames with the line, and jumps (path at 80 % height moves > 5 % of the width in one frame,
     ESTIMATE). Guard only: the videos include the off-road end of each race.

## Baseline (MEASURED, `night_bench --label baseline`, commit a6b876e, 20:47-21:00)
| Suite | Clean laps | First exit (median) | Checkpoints per seed |
|---|---|---|---|
| real_track1 | 0 / 5 | 13.7 s | 8, 6, 8, 6, 6 of 12 |
| real_road1 | 0 / 5 | 21.25 s | 9 of 12 (all seeds) |
| slow_track1 | 0 / 5 | 4.5 s | 2 of 12 (all seeds) |
| stock_k6 | 5 / 5, median lap 39.05 s | - | 15 of 15 |

Videos (22, 11 476 frames): line found 83.1 %, jumps 0.038 per frame. The track1 races of 2026-12-19 are the weakest
(44-91 % found, 7-75 jumps each; worst `b_tg70_r1` 44 %), the lecturer track 74-98 %.
`slow_track1` leaves at 4.5 s at the first corner (a left turn, the top-right corner of the track1 picture); the real
races of 2026-12-19 left at about 4.6 s at the same corner (status.md). Tests at the start: 581 passed, 2 known timing
tests failed under load (MEASURED, `pytest -q tests`, 21:10).

## Diagnosis (3 agents + own runs; the scripts stayed in the session scratch folder, so they are not reproducible
from the repo)
- **Detection (a).** Not the cause of the 4.6 s exit: on 5 track1 races the line is found in 98-100 % of frames from
  frame 20 until it leaves the image at full lock (4.07-4.20 s). The far leg of a corner is chained in 8 of 21 frames
  (dashes 12-30 cm away rejected as "thin"); `near_dash_range_cm` 30 gives 17 of 21. Colour order (BGR), size and
  smoothing are fine; detector 40 ms per frame on the busy laptop (all MEASURED, replay of the race videos).
- **Delay (c).** Real steering loop 0.62-0.66 s (median 0.64, 9 races, yaw in the video vs CSV wheel; the method gives
  0.40 s on the simulator's 400 ms). Simulator with 0.64 s total: exit at 4.60 s, same corner, 2/12. OpenCV decoded the
  stream with 12 FFmpeg threads: 495-499 ms send-to-read on a local live H.264 stream, 106-112 ms with 2 (MEASURED).
- **Control (b).** Simulator, real profile, 400 ms (MEASURED): in the 2 s before each exit the wheel is at full lock
  and the line asks 1.5-3.8 times the car's tightest curvature. road1 with zero delay still fails (19.9 s, 9/12); with
  the full-left radius 12.9 cm instead of 15.6 it laps (29.65 s, 400 ms). Bug: at full lock the pose prediction uses
  the pilot's straight speed (17.7 cm/s for 30 %), but the simulated car (16.3 cm/s straight at 0x93,
  `measured_car.py`) does 9.0 cm/s there, so it predicts 27-33 degrees of turn over 0.42 s for 13-16 real.
  Dead-zone and trim compensation agree with the simulated car within 1 %.
- **Physics (own, oracle, seed 1, 400 ms, MEASURED):** with tonight's pilot, a car that turns 20 % tighter laps road1
  (25.5 s); track1 fails at 1.2x (12.4 s) and laps at 1.5x (21.45 s); 100-250 ms delay with the real radius still
  fails on both.
- **Reachability (own, after the plan, MEASURED, `src/world/sim/reach.py`):** a search over full-left, straight and
  full-right steps of 1 cm on the simulator road, for a point car with no delay.
  - From any place across the road and any heading within 30 degrees, about 6 s before the exit (seed 1 poses), the
    measured car gets past track1's S and U-turn with more than 3 cm to the road edge, and past road1's U-turn with
    more than 2 cm.
  - From the car's own pose: track1 at 8.6, 10.0 and 11.4 s only with less than 1 cm (exit 14.55 s); road1 at 15.4 s
    with less than 1 cm, and from 16.4 s not at all (exit 21.25 s).
  - The pilot sees the line up to 20 cm ahead on track1 and 31 cm on road1 (`visible_cm`, simulator, last 6 s before
    the exit). So a rule that reacts only to what it sees is unlikely to set up these corners. A line planned
    further ahead (from a map) might help; that is untested (the search has no pilot and no delay).
  - What the car lacks is mostly heading, not place. At 8.6 s on track1, being 15 degrees further into the left bend
    (heading 87.6 instead of 102.6) would keep more than 3 cm. At 15.4 s on road1, being 15 degrees further into the
    right bend (134.2 instead of 119.2) would keep more than 2 cm. Moving the car up to 3-4 cm across the road changes
    little. (Scan in scratch; the two cases checked with the `reach.py` command line, gate 0.) So the car turns into
    the bend before the U about 15 degrees late (ESTIMATE from these two cases). At full lock that is about 0.45 s
    (ESTIMATE, from 6.6 degrees per 0.2 s in the same trace), close to the 0.4 s command delay. But road1 still fails
    with zero delay (Control above), so the delay alone does not explain it.
  - slow_track1 (0.7 s delay, first corner, seed 1): from the car's own pose it can still pass at 2.8 s (more than
    2 cm) but not at 3.0 s (exit 4.5 s). The pilot sends its first left command at 2.6 s and full lock at 3.2 s, so
    with 0.7 s of delay it acts about 0.4-1 s too late. Telling the pilot the true delay (`latency_s` 0.72) does not
    help: it steers a little earlier but still reaches full lock at 3.2 s (Steps, 23:15). This suggests that the pilot
    asks for a strong turn only once the corner is close, as at the U-turns.
  - To repeat (poses from the seed 1 runs): `python -m src.world.sim.reach track1 9.9 23.4 102.6 30 45 85 99 0
    --clearance 3` (free start: reachable); the same with `--gate 0 --gate-deg 0 --clearance 1` (own pose: not);
    `python -m src.world.sim.reach road1 35.0 68.0 156.1 25 45 88 99 0 --gate 0 --gate-deg 0` (not).
  - Check of the tool (`tests/world/test_reach.py`): a stretch the car really drove is found (38 cm path); a car
    turning twice as wide does not get past the track1 U-turn.
- **Geometry (own, MEASURED on the simulator road mask):** road1's failing corner can be driven by a full-left arc of
  15.6 cm (479 arc centres keep the car point on the road with 8 cm straight before and after). The car fails because
  it enters the U-turn on its inside: before it, the wide entry reaches only 1.4 cm and drops after 0.3 s, since the
  U follows a right bend with no straight between (instrumented, seed 1).

## Steps (MEASURED, `night_bench` or scratch screens as said)
| Time | Change | Before | After | Kept? |
|---|---|---|---|---|
| 21:36 | Fix 1: `car.py` opens the stream with 2 FFmpeg decoder threads (fallback: plain open), 4 tests first | send-to-read 503 ms (median, local live H.264 stream through `CarFrameSource`, 12 threads) | 110 ms (p90 151 ms), 0 frames skipped; `tests/world` 335 passed | Yes. Not visible in the simulator (no decoder there). Side effect: an unreachable car gives the error after 154 s instead of 124 s (MEASURED) |
| 21:55 | Fix 3: `near_dash_range_cm` 12 -> 30 (`REAL_CAR_DETECTOR`) | checkpoints track1 34, road1 45, slow 10; exits 13.7 / 21.25 / 4.5 s; videos 83.12 %, 0.0380 jumps/frame | 35, 45, 10; 14.5 / 21.3 / 4.5 s; videos 83.35 %, 0.0366 | No: +1 checkpoint is inside the seed spread (2); reverted |
| 22:05 | Fix 2a: pose prediction at full lock with the turn loss 0.45, 6 tests first | as above; stock_k6 5/5, 39.05 s | 34, 45, 10; 14.75 / 21.6 / 4.5 s; stock_k6 5/5, 39.05 s | No: no suite better beyond the spread |
| 22:09 | Fix 2b: pose prediction from the commands sent in the last 0.42 s | as above | 34, 45, 10; 13.35 / **16.8** / 4.65 s | No: road1 leaves 4.45 s earlier. Code of 2a/2b on the local branch `trial/pose-prediction` (f487fbd) |
| 22:13 | Fix 4 screen (scratch, seeds 1-2): wide entry held until the car turns into the left bend | road1 exits 21.25 / 21.3 s | road1 **9.85 / 9.8 s** (top-left corner: held wide, the 15.6 cm arc runs off the outer edge); also for right bends: the same | No, not implemented |
| 22:19 | Information only (scratch): stop 0.8-1.2 s when a turn appears ahead, so the old picture catches up | slow_track1 4.5 s, 2/12; track1 14.55 s, 8/12 | slow_track1 6.6-9.3 s, still 2/12; track1 28-35 s, 6-7/12 | No: later only by the time stopped |
| 22:20 | `run.py race` prints `decoder threads: N` (car day check of fix 1), test first | - | `tests/world` 338 passed | Yes (40ef807) |
| 22:25 | Screen (scratch, seeds 1-2): fix 4 + corner turn-in 20/26 cm | road1 21.25 / 21.3 s | road1 19.65-21.45 s, track1 13.3-14.6 s | No: the top-left corner passes again, the U-turn still fails |
| 22:32 | Code review (agent): 0 high, 2 medium, 3 low. Fixed, tests first: an older OpenCV that raises falls back; a warning when the stream does not use 2 threads; the benchmark stops on missing or empty videos | - | `tests/world` 345 passed | Yes (65d6f98). A partly missing video set is still not caught |
| 22:50 | After the plan, worst failure: reachability search (Diagnosis), then `src/world/sim/reach.py`, tests first | oracle: with tonight's pilot, track1 fails at 1.2x and laps at 1.5x tighter turning | free start: track1 > 3 cm, road1 > 2 cm to the edge; own pose: < 1 cm from 6 s before the exit; road1 not possible from 16.4 s | Yes, as a tool: `reach.py` with 5 tests; `tests/world` 350 passed |
| 23:15 | Screen (scratch, seeds 1-5): `latency_s` 0.42 -> 0.72 on slow_track1 (the pilot told the true 0.7 s delay) | 4.5 s, 2/12 (same as the bench) | 4.6 s, 2/12 | No gain: it steers a little from 2.0 s (wheel 36, straight is 50) but reaches full lock at 3.2 s, as with 0.42 (trace, seed 1) |
| 23:24 | Screen (scratch, seeds 1-5): `corner_turn_in_cm` 30 and 36 (turn in as soon as a corner is seen) | slow 4.5 s; track1 34 checkpoints, 13.7 s; road1 45, 21.25 s | the same for 30 and 36: slow 4.7 s; track1 33, 14.1 s; road1 43-44, 19.15 s | No: road1 leaves 2.1 s earlier. 30 = 36 means no corner is found further than about 30 cm |
| 23:28 | Screen (scratch, seeds 1-5): `corner_turn_in_cm` 30 + `near_dash_range_cm` 30 (the far leg of a corner seen more often) | as above | slow 4.7 s, 2/12; track1 37 checkpoints, 14.35 s; road1 45, 19.45 s | No: track1 +3 checkpoints, but road1 leaves 1.8 s earlier (reject rule) |
| 23:35 | Screens (scratch, seeds 1-5): with `near_dash_range_cm` 30, `corner_turn_in_cm` 24; and 30 with `corner_deg` 60 | as above | cti 24: slow 4.7 s; track1 41 checkpoints (seed 4 all 12, not clean), 14.45 s; road1 45, 19.65 s. cti 30 + deg 60: track1 37, 14.45 s; road1 45, 19.6 s | No: road1 leaves 1.6 s earlier in both (reject rule). Best lead for later: track1 34 -> 41 checkpoints |

Also screened without gain (seed 1, scratch): racing line 0.5/1.0, corner turn-in 20-28 cm, lookahead 12/18/21, S
anticipation 0.3/0.6, turn gas 50, no wide entry, wide entry 5-6 cm or on right bends, tight slow-down from 0.5,
`latency_s` 0.75/1.0. Turn gas cannot help in this simulator (its turning radius ignores throttle).

## Final check (MEASURED, agent run, 22:35-22:46, commit 65d6f98)
- `night_bench --label final` (523 s): the same as the baseline, seed by seed, in all 4 suites and on the 22 videos.
  Expected, since no PILOT change is left on this branch. It also shows that the benchmark repeats exactly.
- `pytest -q tests`: 597 passed in 79 s, 0 failed. The 2 timing tests passed this time. With `reach.py` (23:10):
  602 passed, 0 failed.
- Decoder headroom: on a local live 1280x720 H.264 stream through `CarFrameSource` with 2 threads, send-to-read was
  91 ms median (p10 88, p90 127) with a dry race running beside it, and 91 ms (p10 87, p90 126) without it. 0 frames
  were skipped. The dry race used only about 1.7 cores, so a full race on the car day may leave less room (ESTIMATE).

## Open decisions for B (and A)
1. Commit the 42 race videos or not (809 MB). They include 9 of the 22 benchmark videos (the 2026-12-19 races):
   without them `night_bench` now stops. `outputs/bench/` (the JSON results) is git-ignored.
2. Car day: run `stream_latency` and a race with fix 1, then measure the loop again (yaw lag); set the pilot's
   `latency_s` and the simulator delay from that number.
3. Film full-lock circles per throttle byte (0x93, 0x96, 0x9A) and decide whether the simulator should model a
   turning radius that depends on throttle. Today's data are rough: the 0x96 circle about 15 % wider than at 0x9A,
   17-18 cm at 0x93 against about 12 cm at 0x9A (MEASURED by A from overhead videos, controller_notes).
4. The real road width of the lecturer's track (road1 uses 9.7 cm, ESTIMATE from a photo).
5. Decoder headroom: 1 thread could not keep up on this laptop. 2 threads kept up beside a light dry race (91 ms,
   Final check). Check it on the car day under a full race.
6. Benchmark details for later (not changed tonight): the video `jump_rate` is per pair of frames in each row but per
   frame in the summary. The reject rule (first exit 1.4 s or more earlier) also fires when the car only reaches the
   same failing corner sooner: with turn-in 24 and near dashes 30, road1 leaves at the same place (the bottom-left
   U-turn, y about 97 cm) about 1.6 s sooner (trace, seed 1, MEASURED). Refine the rule or not?
7. The pose-prediction fix (`trial/pose-prediction`): the bug is real, but it gave no simulator gain; A to decide
   whether to try it on the car.
8. Next pilot step: plan the line from a map of the track, since on the pilot's line the margin is gone about 6 s
   before the exit, beyond what the pilot sees (Diagnosis, Reachability). Open: where the map comes from (the track picture,
   or a first slow lap). Too big for tonight.

## Proposed lines for the shared files (B decides)
- `docs/decisions.md`: "D44: the car stream is opened with 2 FFmpeg decoder threads (`car.py` `DECODE_THREADS`).
  Why: OpenCV's default (12 threads here) added about 0.39 s; with 2 threads send-to-read was 110 ms instead of 503 ms
  on a local live H.264 stream (MEASURED 2026-12-22); 1 thread could not keep up."
- `docs/status.md` (B, 2026-12-22): "Night run on `fix/autonomy`: `night_bench` (simulator suites + 22 race videos)
  and baseline; real loop 0.64 s measured from 9 races, about 0.39 s of it (ESTIMATE) from 12 FFmpeg decoder threads: now 2
  (local stream 503 -> 110 ms, MEASURED); pilot changes tried, none kept by the benchmark rule; no clean lap with the
  measured car on track1/road1 in the simulator (0/5). The failing corners can be driven by the measured car
  (`reach.py`: point car, no delay), but on the pilot's line the margin is gone about 6 s before the exit; next: a
  line planned from a track map. Not
  run on the car."
- `AI_USAGE.md`: "2026-12-22 | B | Claude Code (night run, agents): benchmark, diagnosis (detection, control, delay),
  decoder-thread fix, rejected pilot trials, reachability check (`reach.py`) | reviewed by B: pending".
- `local/roadmap.md` Now: "Car day: race with the 2-thread stream (`stream_latency` before/after, yaw lag of a new
  race), then set `latency_s` and the simulator delay; full-lock circles per throttle byte."
