# Benchmark

Purpose: how we score a run, in the simulator and on real videos (assignment To Do 7, SRS FR-15).
It proposes a metric for B.4 (open until the user and the lecturer confirm).
We do not train a neural network. "Training" means tuning the controller's parameters (D3).

## Metrics

**Success (the final goal):** one full lap, 0 departures, in under 60 s (assignment, SRS NFR-03).
Called a *clean lap* below. Faster is better, but the only time target for now is 60 s.

**Departure:** half of the car is outside the road (lecturer, [D38](decisions.md)). We check it as: the car
centre crossed the road edge. The simulator uses `Track.on_road(x, y)`: one point against `road_mask.png`.
That point is the rear axle (the camera is also drawn there), about 2.25 cm behind the car centre (half the 4.5 cm wheelbase,
ESTIMATE). So a departure is counted a little late, until the centre is measured on the car.

The simulator only measures. Coming back to the road is the controller's job. A run stops when the car
has been off the road for 0.75 s in a row (`stop_off_road_s`, code default, ESTIMATE). A stopped run has no
`lap_time_s`, so it is never a clean lap.

### Simulator, per run (fields of `RunScore`, `src/world/sim/loop.py`)
| Metric | Field | Better | Requirement / test |
|---|---|---|---|
| Clean lap | `full_lap`, `lap_time_s` < 60, `departures` = 0 | higher | NFR-03 / TC-18 |
| Departures | `departures` (in `RunScore`; +1 each time the car goes from road to off-road) | lower | FR-15 / TC-15 |
| Time off the road | `offroad_s` | lower (the car comes back faster) | FR-15 / TC-15 |
| Progress | `checkpoints_passed` of `checkpoints_total` = 15 (MEASURED: `src/world/sim/assets/route_checkpoints.csv`) | higher | FR-15 / TC-15 |

A lap = all 15 checkpoints in order along the dashed line, then back into the start strip. Until 2026-12-08 there
were 16 checkpoints in a wrong order (see Run notes), so the older rows below count "of 16". The direction and this
lap definition are not confirmed by the lecturer.

### Ranking a parameter set (over the fixed seeds)
1. Number of clean laps. Higher wins. Equal: next rule.
2. Median departures. Lower wins. Equal: next rule.
3. Median `offroad_s`. Lower wins. Equal: next rule.
4. Median `checkpoints_passed`. Higher wins.

Lap time is only checked against 60 s; it is not used to rank.

### Real videos
No car position is known in a recorded video, so we cannot count departures there. It is a sanity check, not a
driving score.
- Required: share of frames where the line is found (`line_found` of the pilot output, `src/common/contract.py`).
  In the simulator the same share is `line_found_frames / frames`.
- For tracking only: median change of wheel % between frames. There is no "correct" value; we only compare
  parameter sets with each other.

Earlier spike: line found in 97-100% of simulator frames and 99-100% of real K6 frames (reported in
[status](status.md), 2026-12-03; the spike is not in the repo, so it is not reproducible yet).

## Fixed video set
- **Simulator:** seeds 1..5 (N = 5, ESTIMATE; to be measured). A seed fixes the random noise of a run (image noise only;
  the car model has no random part). The same seed gives the same run. One seed proves little: a full lap with Pure Pursuit
  depends on the noise seed (see [status](status.md), 2026-12-05).
- **Real videos:** the K6 recordings in `local/video` (git-ignored). The exact list is agreed with A (open).

## Tuning instead of training (D3)
The script that prints the table rows is `python -m src.world.sim.bench` (`src/world/sim/bench.py`, tests in `tests/world/test_bench.py`).
1. Run the fixed seeds with the current parameters. Record the ranking numbers.
2. Change one parameter.
3. Run the same seeds. Keep the change only if the ranking improves.
4. Run the real videos as a sanity check.

## Accepting a change
A code change is accepted only if its simulator ranking is not worse than the last row in Results
(rule 2 of the test plan, [test plan](test_plan.md)).

## Results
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

### Run notes (what, how, result)
**2026-12-06, first run (MEASURED, B).** Command: `python -m src.world.sim.bench` (seeds 1..5, `SimParams` defaults,
`LanePilot` default config, only the max speed changed). Code: the commit that adds `bench.py`. One run per seed, stops
after 60 s or when the car is off the road for 0.75 s.
- All 15 runs ended the same way: one departure after 2 of 16 checkpoints (the first right corner), then the stop.
- The seed barely matters here: runs differ by a few frames only (for example 300 to 305 frames at 10%).
- Run time: 171 s (10%), 114 s (15%), 83 s (25%) for 5 seeds each, on B's laptop.
- Meaning: this is the baseline (cause found and fixed 2026-12-08, see the runs below). The cause was not known yet: the controller (PILOT) or the simulator values that are
  still ESTIMATE (max steering angle, camera height). Pure Pursuit in the spike did a lap at 25% (see [status](status.md)).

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

## Open
- B.1 is closed ([D38](decisions.md)). Left to do: measure the car centre on the car (P3.3, car day 2026-12-09).
- Random steering jitter and camera shake: the car shakes in the real videos (uneven floor, size, balance), but the
  simulator has none. Measure on the car or in the videos first, then add it as a separate step (ESTIMATE until then).
- The list of real videos. (Race videos: WORLD records them, D22, R33/R34.)
- N seeds: measure how many are needed for a stable result (A used seeds 1..10).
- All runs are now clean (2026-12-08), so the ranking can no longer tell two parameter sets apart. Next: add the
  median lap time as rule 5 (`bench.py` does not print it yet).
- `departures` counts each change from on-road to off-road with `Track.on_road` (rear-axle point, see Metrics).
