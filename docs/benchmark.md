# Benchmark

Purpose: how we tune the car and how we score a run, in the simulator and on real videos (assignment To Do 7, SRS FR-15,
TC-15 and TC-29). The final pilot is `trial` ([D44](decisions.md)); its results come first. Results of the older `LanePilot` are kept
under [History](#history-the-older-pilot-lanepilot).
The metric is agreed by both of us (2026-12-08); the lecturer has not confirmed it.

## Metrics

**Success (the final goal):** one full lap, 0 departures, in under 60 s (assignment, SRS NFR-03).
Called a *clean lap* below. Faster is better, but the only time target for now is 60 s.

**Departure:** half of the car is outside the road (lecturer, [D38](decisions.md)). We check it as: the car
centre crossed the road edge. The simulator uses `Track.on_road(x, y)`: one point against `road_mask.png`.
That point is the rear axle, about 2.25 cm behind the car centre (half the 4.5 cm wheelbase, ESTIMATE). The stock car draws
the camera at the same point; `random_bench` puts it 3.5 cm ahead (MEASURED with a ruler). So a departure is counted a little late, until the centre is measured on the car.

The simulator only measures. Coming back to the road is the controller's job. A run stops when the car
has been off the road for 0.75 s in a row (`stop_off_road_s`, code default, ESTIMATE). A stopped run has no
`lap_time_s`, so it is never a clean lap.

### Simulator, per run (fields of `RunScore`, `src/world/sim/loop.py`)
| Metric | Field | Better | Requirement / test |
|---|---|---|---|
| Clean lap | `full_lap`, `lap_time_s` < 60, `departures` = 0 | higher | NFR-03 / TC-18 |
| Departures | `departures` (in `RunScore`; +1 each time the car goes from road to off-road) | lower | FR-15 / TC-15 |
| Time off the road | `offroad_s` | lower (the car comes back faster) | FR-15 / TC-15 |
| Progress | `checkpoints_passed` of `checkpoints_total`: 15 on K6, 12 on road1 and track1 (MEASURED: `src/world/sim/assets/route_checkpoints.csv`) | higher | FR-15 / TC-15 |

A lap = all checkpoints of the track in order along the dashed line, then back into the start strip. Until 2026-12-08 there
were 16 checkpoints in a wrong order (see Run notes), so the older rows below count "of 16". The direction and this
lap definition are not confirmed by the lecturer.

### Ranking a parameter set (`bench.py`, over the fixed seeds)
1. Number of clean laps. Higher wins. Equal: next rule.
2. Median departures. Lower wins. Equal: next rule.
3. Median `offroad_s`. Lower wins. Equal: next rule.
4. Median `checkpoints_passed`. Higher wins.

Lap time is only checked against 60 s; it is not used to rank.

For the default pilot (`random_bench`, the same random cars before and after): fewer runs that leave the road wins; then more
full laps; then the smaller distance of the car body over the road edge.

### Real videos
No car position is known in a recorded video, so we cannot count departures there. It is a sanity check, not a
driving score.
- Required: share of frames where the line is found (`line_found` of the pilot output, `src/common/contract.py`).
  In the simulator the same share is `line_found_frames / frames`.

Earlier spike: line found in 97-100% of simulator frames and 99-100% of real K6 frames (2026-12-03; the spike is not in the
repo, so it is not reproducible).

## Fixed sets
- **Simulator, default pilot:** `random_bench`, 8 random cars from list 1 (`--n 8 --seed 1`), both directions, on `road1` and `track1`.
- **Simulator, `bench.py`:** seeds 1..5. A seed fixes the image noise only, so one seed proves little.
- **Real videos of the lecturer:** 10 recordings (kept locally, not in git): D-demo2, D4-D8, K-demo1, K1-K3.
- **Our own race videos:** used to replay a failure and for the older pilot's night benchmark.

## Training = tuning (D3)
We do not train a neural network. We tune the parameters of a classic controller by hand, one change at a time:
1. Find the cause: watch the race video, read its telemetry CSV, replay the video through the pilot.
2. Write a test that shows the problem, then change one parameter.
3. Run the same simulator set before and after. Keep the change only if the ranking is better.
4. Check on real videos, then on the car, filmed from above.

How `trial` was tuned:

| Date | Commit | Change | Why, and what it gave |
|---|---|---|---|
| 2026-12-23 | be695e7 | first version: look-ahead 9 / 6.3 cm, line memory 0.6 s | starting values read from a reference recording |
| 2026-12-24 | c521753 | turn penalty of the line search 25 -> 40 deg | far road edges joined the line in the tight U-turn (car runs) |
| 2026-12-25 | 6e2974e | full-left steering byte 0x40 -> 0x30 | the left radius was too big for the U-turn: 16.4-16.5 -> 13.7-13.9 cm (MEASURED from above, 2 circles each) |
| 2026-12-26 | 18a2b99 | a dash-sized piece of a blurred border is rejected | the border was taken for a dash |
| 2026-12-27 | 844cd3a | look-ahead 9 / 6.3 -> 12 / 8.4 cm | the car left the road in reverse at the top-left U. Simulator exits: 5/12 -> 0/12 with a car like ours, 6/32 -> 2/32 with random cars (MEASURED, simulator). On the car: next section |

## Accepting a change
A change of the default pilot is accepted only if all tests pass and `random_bench` is not worse than the table below
([test plan](test_plan.md), TC-29). A change of the older pilot is compared with the last rows of its Results table (`bench.py`).

## Results: the final pilot `trial`
### Real car
Our own hand-drawn copy of road1, sheet 70 x 100 cm, not the lecturer's track. `--speed 56 --throttle-max 0xA0`. Laps, positions
and exits are MEASURED from a phone video taken from above (position about +-0.5 cm).

**2026-12-27, the final driving code** (2d5e0bd; the driving values have not changed since):

| Run | Direction | Laps | Race time | Car centre left the road | Note |
|---|---|---|---|---|---|
| `look12_back2` | reverse | **4.55** | 60 s | no | 12.7-13.2 s per lap; body over a border line 2.8 % of the time |
| `look12_fwd4` | forward | **4.01** | 60 s | no | 14.6-14.9 s per lap; body over a border line 5.2 % of the time |
| `look12_fwd3` | reverse (the name is wrong) | 3.69 | 60 s | no | started to drive after about 8 s |
| `look12_back3` | reverse | 4.02 | 60 s | not seen | **touched by hand** before it started: not a clean run |
| `look12_fwd1` | forward | 3.24 | 60 s | not seen | stopped on the road, **touched by hand**: not a clean run |
| `look12_back1` | reverse | 2.01 | 38 s | yes, 0.5 s | wrong ink colour learned at the start; ended with Ctrl+C |
| `look12_fwd2` | forward | 1.42 | 42 s | yes, 0.6 s | stopped on the road; ended with Ctrl+C |

- So 3 of 7 filmed runs are full 60 s races with no hand and no exit. Five more runs of that day (`fwd8` to `fwd11`) ended with
  Ctrl+C and were not filmed from above, so they are not scored.
- Known cause of the stops and slow starts: hand-drawn dashes of 3.4-3.8 cm are longer than the detector's limit. In a replay a
  dash length of 2.6 cm finds the line in 99.7 % (was 78 %) of `fwd1` and 97 % (was 48 %) of `fwd2` (MEASURED). Not changed in the code.
- Speed of the control loop in the five 60 s races: 25 frames per second; from frame arrival to command 11 ms median, at most
  32 ms in 99 % of the frames, one frame above 100 ms (MEASURED, telemetry CSV). The stream delay before arrival is not in it:
  the whole loop, camera to motion, is 0.21-0.23 s (MEASURED 2026-12-25).

**Earlier runs, look-ahead 9 / 6.3 cm:**
- 2026-12-25, one run each direction: 3.83 and 3.34 laps, 14-16.5 s per lap, the car centre never left the road.
- 2026-12-26: 4.34 laps in 58.5 s, 12.2-13.4 s per lap, the car centre never left the road. The video stream stopped in 2 of 4
  starts that day (cause unknown). In reverse the car left the road at the top-left U-turn; with the new look-ahead it passed that
  place 12 of 12 times, but at 19-22 cm/s, slower than the speeds that failed, so the fix is not fully proven.

### Simulator, random cars
(MEASURED 2026-12-28, code c2f12df): `python -m src.world.sim.random_bench --pilot <p> --track <t>
--n 8`. Each car gets its own delay, camera, steering trim and speed (ranges ESTIMATE); speed cap 56, both directions,
30 s per run. The same 8 cars for every row.

| Pilot, track | Full laps, forward and reverse | Runs that left the road, forward and reverse |
|---|---|---|
| `trial`, `road1` | 8/8, 8/8 | 0 and 1 |
| `trial`, `track1` | 3/8, 8/8 | 5 and 3 |
| `real` (older), `road1` | 3/8, 2/8 | 7 and 6 |

The older `real` pilot still assumes the old full-left steering byte, so its row is not a fair tune-for-tune comparison.

**Simulator, one lap** (MEASURED 2026-12-28, seed 1, 0 departures in all three):

| Command | Lap |
|---|---|
| `python run.py sim --speed 30` (K6 mat, stock car) | 28.9 s |
| `python run.py sim --track road1 --car real --speed 56 --throttle-max 0xA0 --delay-ms 200` | 15.2 s |
| the same with `--track track1` | 13.8 s |

### Real videos of the lecturer
(MEASURED 2026-12-28, code 2eff8ad, detector only, no driving; a temporary script, not in the repo): share of frames with a line.

| Video | Frames | Older pilot | `trial` |
|---|---|---|---|
| D-demo2 | 1212 | 99.9 % | 99.7 % |
| D4 | 818 | 96.8 % | 84.1 % |
| D5 | 1501 | 96.7 % | 90.8 % |
| D6 | 595 | 99.8 % | 91.3 % |
| D7 | 899 | 100 % | 99.1 % |
| D8 | 1455 | 100 % | 98.7 % |
| K-demo1 | 458 | 100 % | 94.3 % |
| K1 | 893 | 89.6 % | 35.9 % |
| K2 | 712 | 93.1 % | 55.3 % |
| K3 | 736 | 90.6 % | 70.7 % |
| **All** | **9279** | **96.9 %** | **84.0 %** |

`trial` is weaker on these recordings, mainly K1-K3. It was tuned on our own sheets; why it loses the line there is not
checked yet. "Line found" does not say the line is the right one.

## History: the older pilot (`LanePilot`)
Everything below was measured with `--pilot default` or `--pilot real`, before `trial` became the default.

### Results in the simulator
| Parameter set | Clean laps / N | Departures (median) | `offroad_s` (median) | Checkpoints (median) | Line found, real (`line_found` frames / all frames) |
|---|---|---|---|---|---|
| LanePilot, max speed 10% | 0 / 5 | 1 | 0.75 | 2 | - |
| LanePilot, max speed 15% | 0 / 5 | 1 | 0.75 | 2 | - |
| LanePilot, max speed 25% | 0 / 5 | 1 | 0.75 | 2 | - |
| LanePilot, max speed 10%, wheelbase 4.5 cm | 0 / 5 | 1 | 0.75 | 2 | - |
| LanePilot, max speed 15%, wheelbase 4.5 cm | 0 / 5 | 1 | 0.75 | 2 | - |
| LanePilot, max speed 25%, wheelbase 4.5 cm | 0 / 5 | 1 | 0.75 | 2 | - |
| A's controller fix (1592c9a), 15%, new checkpoint order | 3 / 5 | 0 | - | 15 | - |
| A's controller fix (1592c9a), 20%, new checkpoint order | 4 / 5 | 0 | - | 15 | - |
| A's controller fix (1592c9a), 25%, new checkpoint order | 1 / 5 | 1 | - | 9 | - |
| A's controller fix (1592c9a), 30%, new checkpoint order | 1 / 5 | 2 | - | 9 | - |
| A's dashes on the floor (e672bc1), 15% | 5 / 5 | 0 | 0.00 | 15 | - |
| A's dashes on the floor (e672bc1), 20% | 5 / 5 | 0 | 0.00 | 15 | - |
| A's dashes on the floor (e672bc1), 25% | 5 / 5 | 0 | 0.00 | 15 | - |
| A's dashes on the floor (e672bc1), 30% | 5 / 5 | 0 | 0.00 | 15 | - |
| A's dashes on the floor (e672bc1), 40% | 5 / 5 | 0 | 0.00 | 15 | - |
| A's real-car fixes (4556f74 + 83445d7), 20% | 5 / 5 | 0 | 0.00 | 15 | - |
| A's real-car fixes (4556f74 + 83445d7), 40% | 5 / 5 | 0 | 0.00 | 15 | - |

#### Run notes (what, how, result)
**2026-12-06, first run (MEASURED, B).** Command: `python -m src.world.sim.bench` (seeds 1..5, `SimParams` defaults,
`LanePilot` default config, only the max speed changed). Code: the commit that adds `bench.py`. One run per seed, stops
after 60 s or when the car is off the road for 0.75 s.
- All 15 runs ended the same way: one departure after 2 of 16 checkpoints (the first right corner), then the stop.
- The seed barely matters here: runs differ by a few frames only (for example 300 to 305 frames at 10%).
- Run time: 171 s (10%), 114 s (15%), 83 s (25%) for 5 seeds each, on B's laptop.
- Meaning: this is the baseline (cause found and fixed 2026-12-08, see the runs below). The cause was not known yet: the controller (PILOT) or the simulator values that are
  still ESTIMATE (max steering angle, camera height). Pure Pursuit in the spike did a lap at 25%.

**2026-12-08, wheelbase 4.5 cm (MEASURED, B).** Same command and seeds; `SimParams.wheelbase_cm` changed from 6 to
4.5 cm (ESTIMATE from the product photo, agreed with A). Same result as the first run: every run leaves the road at the
first right corner (2 of 16 checkpoints). A few runs had 2-4 departures (the car came back to the road for a moment).
Meaning: the wheelbase is not the cause; the controller fix (A) is the next step.

**2026-12-08, checkpoint order + A's controller fix (MEASURED, B).** Code: main at 1592c9a (A's ground-plane Pure
Pursuit and kerb rejection), wheelbase 4.5 cm, seeds 1..5, 60 s per run. The checkpoints were in the order of an old
run that cut the middle S (after checkpoint 6 it jumped to the start, then drove the left side twice), so any line
follower stopped at 6-11 of 16 even on a good lap. A temporary script ran the new order (dashed line: right side,
middle S, left side; 15 points) before the file was changed; `offroad_s` was not printed ("-" in Results).
- Every full lap counted 15/15, so the new order is right. Same clean laps as A's own numbers (3/4/1/1 of 5).
- Lap time (clean laps): about 58 s at 15%, 44 s at 20%, 42 s at 25%, 39 s at 30%. 15% is just under 60 s.
- Failures: bottom of the right U (6/15), middle S (7/15), left U (9-10/15).
- After this run A pushed e672bc1 (dashes chained on the floor plane; A reports 60/60 clean laps, seeds 1..10, 15-40%).
  Measured by B in the next run (below).

**2026-12-08, A's fix e672bc1 (MEASURED, B).** Code: main at ec366b5 (A's e672bc1 + the 15 checkpoints; only the speed
list in `bench.py` changed), wheelbase 4.5 cm, seeds 1..5, 60 s per run, `python -m src.world.sim.bench`.
- 25 of 25 runs: clean lap, 0 departures, 15/15 checkpoints, at every speed from 15% to 40%. This matches A's claim on
  seeds 1..5 (B did not run seeds 6..10 or 35%).
- Lap time (frames / 20 Hz, so about): 57 s at 15%, 43 s at 20%, 41.5 s at 25%, 39 s at 30%, 34 s at 40%.
  15% is close to the 60 s limit.
- Run time: 1223 s (15%), 566 s (20%), 492 s (25%), 460 s (30%), 432 s (40%) for 5 seeds each, on B's laptop.
- Limit: the car values in the simulator are still ESTIMATE; the car day (2026-12-09) may change the picture.

**2026-12-10, real-car control profile (MEASURED in simulator and in open-loop replay, A).** Details and scripts in
[controller notes](pilot/controller_notes.md) ("Faster real car, 2026-12-10").
- **The profile.** `REAL_CAR_CONTROL` in `src/pilot/lane_pilot.py`, off by default; not committed yet.
  - `latency_s` 0.25 with `predict_pose` (aim from where the car will be);
  - `ahead_max_speed` 40 % when a curve is visible (`turn_ahead_full_deg` 45);
  - `accel` 30 %/s, `accel_turning` 20 %/s.
- **Open-loop replay of essai6** (commands reproduce the CSV within ±2 points):
  - max speed 79 % -> 47-51 %;
  - speed <= 40 % reached 0.63 s earlier;
  - wheel turns 2-4 frames earlier.
- **Simulator made like the real car** (A's own script, not `bench.py`: 250 ms delay, inertia 0.3 s up / 0.6 s down,
  servo 300 points/s; ESTIMATE), snake track, seeds 1-5:
  - before the profile: 0/5 at 40, 50, 60 and 80 %;
  - with the profile: 5/5 at 60 % (58.2-59.0 s) and 3/5 at 80 % (56.3-56.5 s).
- **Hand-made peanut track, same realistic car, seeds 1-8:**

  | Speed | Before | With the profile |
  |---|---|---|
  | 25 % | 7/8 | 6/8 |
  | 40 % | 7/8 | 4/8 |
  | 60 % | 4/8 | 5/8 |
  | Total | 18/24 | 15/24 |

  No gain there: the failures follow detector line losses, not speed.
- **Why it is off by default.** In the standard simulator (100 ms delay, instant braking) it costs lap time.
- **Note.** A's script also gave slower standard-simulator laps than `bench.py` (for example 40 %: no lap under 60 s).
  That comes from that script's setup, not from a regression; see the next note. Do not compare its numbers with the
  Results table.

**2026-12-10, regression check after 4556f74 + 83445d7 (MEASURED, A).** Command: the `bench.py` `run_seeds` at 20 % and
40 % only, seeds 1..5. Code: main at fb7b789 plus the uncommitted profile, which is off by default.
- 20 %: 5/5 clean, 0 departures, 15/15 checkpoints, lap 43.1-43.45 s.
- 40 %: 5/5 clean, 0 departures, 15/15 checkpoints, lap 34.0-34.4 s.
- Same as B's 2026-12-08 run (43 s / 34 s): the real-car vision and control fixes did not change the simulator result.

**2026-12-14, A's real-car profile cb3c7a0 against ee6fde5, measured car in the simulator (MEASURED, B).** Settings:
`--car real --pilot real --speed 30 --throttle-max 0xA0` (A's new speed table assumes `0xA0`), seeds 1..5, up to 60 s,
a run ends after 0.75 s off the road. Medians. The old code ran with the same settings (a temporary script).

| Track, setting | Clean laps | First time off road, old -> new | Checkpoints, old -> new |
|---|---|---|---|
| `track1` | 0/5 -> 0/5 | 5.2 -> 13.3 s | 5 -> 6 of 12 |
| `track1`, `--turn-gas 70` | 0/5 -> 0/5 | 4.1 -> 7.0 s | 4 -> 6 of 12 |
| `road1` | 0/5 -> 0/5 | 9.6 -> 21.2 s | 4 -> 9 of 12 |
| `road1`, `--turn-gas 70` | 0/5 -> 0/5 | 4.5 -> 7.0 s | 4 -> 12 of 12 (full lap 5/5, about 17 s, 2 departures) |

- The new profile drives further before it leaves the road, but no clean lap on these two tracks.
- One run, e.g.: `python run.py sim --track road1 --car real --pilot real --speed 30 --throttle-max 0xA0 --turn-gas 70 --seed 1`.
- A reports clean laps on the lecturer's tracks with a road of 14 cm or wider (commit cb3c7a0). B did not reproduce
  that: the settings and track sizes of A's run are not known to B.
- Limit: track sizes are ESTIMATE, and the simulator is not yet shown to match the car.

**2026-12-17, new tracks and a curvature sweep, measured car in the simulator (MEASURED, B).** Pilot code as in d287292 (A's
real-car profile, wide entry before left bends). Settings: `--car real --pilot real --speed 30 --throttle-max 0xA0`, seed 1,
up to 90 s. Track sizes are ESTIMATE.
- `road1`, speeds 20, 23, 26, 28, 30, 35, 40 %: no lap at any speed (9 of 12 checkpoints at best). First time off road: 29.6 s at
  20 %, 21.3 s at 28-30 %, 7.7-16.2 s at 40 %. It leaves at the last bottom-left bend, wheel at full left lock, line detected right.
  With the simulated left radius changed: 14.0 cm still leaves (22.4 s), 12.9 cm gives a clean lap (30.1 s, 0 departures).
- `pinktrack2` (pink mat): 2 of 12 checkpoints, leaves after about 5 s; the pilot does not see the line (0 % in `locate_failure`).
- `pinktrack2_bw` (white mat): 4 of 12, leaves after 10.4 s at the wide top-left corner (`locate_failure`: controller, line seen 100 %).
  Sweep: the curvature of the simulated car (both sides) times k:

| k | Left / right radius, cm | Checkpoints | First time off road, s |
|---|---|---|---|
| 1.0 (measured car) | 15.6 / 12.9 | 4 of 12 | 10.4 |
| 1.2 | 13.0 / 10.8 | 4 of 12 | 12.8 |
| 1.4 | 11.1 / 9.2 | 5 of 12 | 18.6 |
| 1.6 | 9.8 / 8.1 | 4 of 12 | 17.8 |
| 2.0 | 7.8 / 6.5 | 2 of 12 | 5.8 |
| 2.5 | 6.2 / 5.2 | 2 of 12 | 4.8 |

- No lap at any radius on `pinktrack2_bw`: a tighter car is not enough there; the pilot turns late or too little at the wide corner.
- Limit: one seed; the simulator does not model the radius by throttle, the video delay or the processing delay of the real car.

### Night benchmark, 2026-12-22 (old pilot)
`python -m src.world.sim.night_bench` (code a6b876e). It measures the **old** pilot (`real` / `default`), not `trial`.
Settings: seeds 1..5; `real_*` = measured car, real pilot, speed 30, `--throttle-max 0xA0`, delay 400 ms;
`slow_track1` adds a picture 0.3 s old (total 0.7 s, ESTIMATE); `stock_k6` = stock car, `LanePilot`.

| Suite | Clean laps | First exit (median) | Checkpoints per seed |
|---|---|---|---|
| `real_track1` | 0 / 5 | 13.7 s | 8, 6, 8, 6, 6 of 12 |
| `real_road1` | 0 / 5 | 21.25 s | 9 of 12 (all seeds) |
| `slow_track1` | 0 / 5 | 4.5 s | 2 of 12 (all seeds) |
| `stock_k6` | 5 / 5, median lap 39.05 s | - | 15 of 15 |

All four rows are MEASURED; a second full run gave the same result seed by seed.

- **Real videos** (22 races of 2026-12-14 and 2026-12-19, 11 476 frames, real-car detector): line found 83.1 %, path
  jumps 0.038 per frame (MEASURED; a jump = more than 5 % of the image width in one frame, ESTIMATE).
- **Pilot changes tried, none kept:** longer dash range, pose prediction at full lock or from the sent commands, a
  held wide entry, earlier corner turn-in. None gave a clean lap on `track1` or `road1`.
- **Why no lap:** the turning radius alone is not the cause. A search on the simulator road
  (`src/world/sim/reach.py`; point car, no delay, seed 1) finds a line past both failing corners for the measured
  car. On the pilot's own line the margin is below 1 cm about 6 s before the exit, while the pilot sees only
  20-31 cm ahead (MEASURED).
- **Car stream:** OpenCV's default 12 FFmpeg decoder threads gave 495-499 ms send-to-read on a local live stream,
  2 threads gave 106-112 ms (MEASURED). `car.py` now uses 2 (`DECODE_THREADS`). On the car the whole loop was later
  0.21-0.23 s (MEASURED 2026-12-25), against 0.64 s before (MEASURED, 9 races).

### Real-car races
- **Car:** Telecar FPV 6401. RTSP 1280x720 at 26.3 fps (stream alone) and 25.3 fps (race loop), MEASURED. UDP control.
- **Track:** our hand-drawn peanut on a glossy white sheet, 100x70 cm, black solid edges, black centre dashes, road
  about 18-24 cm wide (MEASURED, A). It is ours, not the lecturer's K6.
- **Score:** departures cannot be counted automatically on the real car: the result comes from watching the video.
- **Files** in `outputs/races/`:
  - the videos (`<date>_<run>_original.mp4`, `_overlay.mp4`) are git-ignored (to be shared on Drive);
  - the CSVs are committed: essai5 and essai6 were recorded live;
  - from 2026-12-24 each race has its own folder `<date>_<run>/` (D22), with a telemetry CSV and a meta JSON;
  - the CSVs for essai1-4 are reconstructed from the overlay video (see note below).
- Throttle range = the bytes mapped to 0-100 % (`THROTTLE_MIN_MOVE` / `THROTTLE_MAX` in `src/world/car.py`, see
  [car day](world/car_day.md) step 5). Camera pitch in degrees, used by the car pilot. "-" = not recorded.

| Run | Date | Code | Throttle range | `--speed` | Camera pitch | Frames | Result | Cause / note |
|---|---|---|---|---|---|---|---|---|
| essai1 | 2026-12-09 | 745cfe3 | 0x81-0x8A (lecturer's old values) | 50 (from replay) | -0.7 | 540 | The car did not move | On the floor nothing below 0x8E moves it. CSV: reconstructed (see note) |
| essai2 | 2026-12-09 | 745cfe3 | 0x8E-0x96 | 50 | -0.7 | 520 | Followed the line for the whole short run (about 20 s, `--max-frames 500`); no stop after the start | CSV: reconstructed (see note) |
| essai3 | 2026-12-09 | 745cfe3 | 0x8E-0x96 | 100 (from replay; max speed 86) | -0.7 | 1585 | Long stops; longest 24.9 s, to the end (644 speed-0 frames) | See causes below. CSV: reconstructed (see note) |
| essai4 | 2026-12-09 | 745cfe3 | 0x8E-0x96 | 100 (from replay; max speed 87) | -0.7 | 1586 | Long stops; longest 8.9 s, to the end (349 speed-0 frames) | See causes below. CSV: reconstructed (see note) |
| essai5 | 2026-12-09 | 83445d7 + local launcher | 0x8E-0x96 | 100 | -2.3 | 1581 in 62.4 s | 60 s with no exit, about 2 laps, about 29 s per lap | First full race. See below |
| essai6 | 2026-12-09 | 83445d7 + local launcher | 0x8E-0xA0 | 100 | -2.3 | 421 | Left the road at about 7.5 s | Too fast into the tight right turn. See below |
| essai7 | 2026-12-10 | - | 0x8E-0xA0 | - | -2.3 | - | Stopped after 8.4 s with the car on the road | The WiFi stream jumped and the 0.3 s timeout ended the race; it is 1.0 s since then ([D41](decisions.md)) |

**essai3 and essai4: causes** (details in [vision notes](pilot/vision_notes.md) "The real car" and
[controller notes](pilot/controller_notes.md) "Real car, 2026-12-09"):
- glare from a lamp and a window, a rug and the solid border were read as the line;
- after a line loss the controller latched to a permanent stop after SEARCH.

**Fixes after essai4:**
- vision commit 4556f74: line found on 48 hand-labelled real frames 50 % -> 100 %; all 6 real videos 100 %; lecturer's
  videos 97.1 / 96.7 / 100 / 100 / 100 %; about 4.8 ms per frame;
- control commit 83445d7: no permanent stop; slow search toward the last side, then retry steps.
- Replay of essai3/4 with both fixes and pitch -2.3: 100 % line found, longest stop 0.1 s (was 24.9 s / 8.9 s in the CSVs).
- Camera pitch -2.3 deg is measured from the horizon in the race video (row about 382 of 720), not a physical
  measurement. It was applied to the real car from essai5 on, now via `src/world/car.py` `CAR_CAMERA_PITCH_DEG` (db97173).

**essai5** (`outputs/races/2026-12-09_essai5.csv`): 60 s with no exit, about 2 laps, about 29 s per lap (ESTIMATE,
from the CSV and the video). Average speed 36 % (20-86 % after the 0.3 s start ramp). The longest stop is 0.9 s, at the start. Steering saturates
in the big left turns. It was the first race that met the minimum (1 full lap under 60 s).

**essai6** (`outputs/races/2026-12-09_essai6.csv`):
- It accelerated from 20 to 79 % on the short straight of the S (5.2 -> 6.4 s).
- It entered the tight right turn too fast and steered late (wheel >= 50 at 6.50 s, >= 90 at 7.10 s).
- It left the road at about 7.5 s and the sheet at about 10.5 s; stopped by hand (Ctrl+C) at about 16 s.
- Cause: no brake, the turn is visible only about 25 cm ahead, and the command latency is about 0.25 s (ESTIMATE, from
  the correlation between commanded wheel and camera rotation, peak at 8 frames).

**Note: reconstructed CSVs (essai1-4, MEASURED from the overlay video, A).** The race CSVs of essai1-essai4 were rebuilt after the race, because the CSV sink was not yet wired into `run.py race`. Wheel and speed were read back from every frame of the overlay video: each candidate value 0-100 was redrawn with the exact overlay font and position on the original frame, and the closest match was kept. This worked on 100 % of the frames (12/12 on a visual spot check); no frame was filled from a replay. An open-loop replay of LanePilot (commit 745cfe3, camera pitch -0.7) agrees within ±2 points on 98 % of the processed frames for essai2 and 83 % for essai4; it agrees less on essai1 (the car stood still, so the detector hesitates between paths) and after the line loss in essai3 (the frozen wheel value differs). Time comes from the race timestamp printed on the overlay status line (0.1 s resolution), refined by a linear fit (25.0 fps). Skipped camera frames get the command in force and an interpolated time, as `CsvCommandSink` does. `--speed` was not logged: 50 / 50 / 100 / 100 is the value whose replay matches best.

## Open
- No run yet on the lecturer's track with the final code.
- Why `trial` finds the line less often on K1-K3 is not checked yet.
- Dash length 2.6 cm (stops and slow starts) and a calibration that refuses the sheet edge: tested in a replay only.
- The simulator has no camera shake; the real car shakes on an uneven floor.
- How close the simulator is to the car has no single number (NFR-07, SRS B.3).
