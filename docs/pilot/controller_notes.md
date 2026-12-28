# Controller notes (PILOT) — lane estimate → wheel % and speed %

> Work log of the **older pilot** (`LanePilot`, `--pilot default` / `real`): how its controller works and where its numbers come from.
> The default pilot is `trial` since 2026-12-28: see [SDD](../sdd.md) and [benchmark](../benchmark.md).

Scope: the real `Pilot` of the contract (R2, R7, R14, R15): `LanePilot` = `LaneDetector` (see
[vision_notes.md](vision_notes.md)) + `LaneController`. Decisions used: D1 (follow the dashed middle
line), D7/D8 (newest frame, real time), command range 0–100 with 50 = straight
(`src/common/contract.py`), with the choices validated on 2026-12-02: the car drives exactly ON
the dashed line; lost line → SEARCH towards the side where the line went → STOPPED; automatic
restart after a stable line. Status (2026-12-08): steering changed to pure pursuit on the floor after
the simulator showed why the image-space law failed; look-ahead and search values chosen with the
simulator (D3, D37), see "Simulator results" below.

Files: `src/pilot/controller.py` (`ControllerConfig`, `LaneController`), `src/pilot/ground.py`
(`CameraModel`: pixel ↔ floor), `src/pilot/lane_pilot.py`
(`LanePilot`, `LanePilotConfig`), `tests/pilot/test_controller.py`.
WORLD uses: `from src.pilot.lane_pilot import LanePilot` → `reset()`, `process(frame)`,
`set_max_speed(percent)` (web app cap, D5).

## Design (pure pursuit on the floor, 2026-12-08)

1. **Floor coordinates** (`src/pilot/ground.py`, `CameraModel`): every point of the yellow path is
   projected from the image onto the floor with the camera values fitted on the real K6 video (D37:
   height 3.3 cm, pitch −0.7°, field of view 98.2°, lens K1 0.37), in cm ahead of / to the right of
   the car. It only uses fractions of the image size, so it works for 640×360 and 848×478.
   The real car uses pitch −2.3° instead (`CAR_CAMERA_PITCH_DEG`, `src/world/car.py`, D40); −0.7° stays
   for the simulator and the lecturer's videos.
   **Why:** the first version steered in image space (`kp·e + kh·heading`). With the camera 3.3 cm
   above the floor, a line parallel to the car but beside it looks tilted in the image, so the two
   terms cancelled: in the simulator the car drove parallel to the line, about 6 cm beside it, then
   left the road at the first corner (15 %, seed 1: target 0.7 image half-widths to the left,
   heading +0.75, wheel 33 only).
2. **Target point**: the first path point at `lookahead_cm` (12 cm) from the car, plus the distance
   driven during `latency_s` (`top_speed_cm_s · speed% · latency_s`).
3. **Steering = pure pursuit**: the circle through the car and the target, tangent to the car, has
   curvature `k = 2·right / distance²`; a car with wheelbase L drives it with the steering angle
   `atan(L·k)`; `wheel = 50 + 50·angle / max_steer_deg`. L = 6 cm and max steer 30° are the D37
   estimates (to be measured on the car). No other gain.
4. **Jump check**: the line on the floor cannot move sideways quickly. If the target moved more than
   `jump_cm` (8 cm) since the last accepted frame, the frame is ignored (detector switched to a kerb,
   an arrow, a parking line or another piece of road): the wheel is held (`HOLD` in the debug line)
   for at most `jump_hold_s` (0.25 s), then the frame counts as "line lost". A path with no point
   closer than `max_range_cm` (60 cm) is not usable either: it counts as "line lost" (before
   2026-12-09 it was taken as a centred line at offset 0, which kept resetting the jump check and
   the restart timer on the real race videos).
   **Finding the line again** (no accepted line for `jump_hold_s`): a new line must stay at the same
   place (within `jump_cm`) for `reacquire_s` (0.05 s, 2-3 frames); while already searching, a line
   asking to turn *against* the search side (by more than `side_deadband`) must stay
   `reacquire_against_s` (0.4 s). A blob or a kerb seen for a few frames after a loss is not
   followed; a real line that stays is. Two variants were rejected in the simulator: "far from the
   last accepted line = suspicious" (in a hairpin the real line moves > 8 cm sideways: the car drove
   on straight and left the track, hand-drawn peanut seed 3) and the "against" rule applied also when
   the line only jumped (still FOLLOW): one outlier frame had just flipped the side (seeds 6, 38, 39).
5. **Smoothing**: clamp to `wheel_min..wheel_max`, deadband ±1, exponential smoothing
   (τ = 0.06 s), then a maximum change of **250 wheel points per second**, all based on the frame
   timestamps (`dt` clipped to 0.2 s): same behaviour at 10, 20 or 30 fps.
6. **Speed**: `max_speed × (1 − 0.6·|wheel−50|/50 − 0.4·bend)` × confidence factor
   (0.6 … 1.0), clamped to `min_speed..max_speed` (20 %…60 %, never negative, R15).
   `bend` = angle between the start and the end of the path in the image (90° = 1): the car slows
   down *before* the curve. Speeding up is limited to 60 %/s, slowing down to 250 %/s.
7. **Line lost / restart** (state machine `FOLLOW → SEARCH → STOPPED ⇄ RETRY → FOLLOW`, changed
   2026-12-09 after the first real races, see "Real car" below):

   | State | Wheel | Speed | Leaves when |
   |---|---|---|---|
   | `FOLLOW` | steering above | speed above | line lost → `SEARCH` |
   | `SEARCH` | towards the side where the line went: `50 ± max(search_turn, abs(last wheel − 50) + search_push)` (`search_turn` 50 → full lock), clamped, rate-limited; straight on if the line was going straight (wheel within ±10 of 50) | `search_speed` (20 %), never faster than before the loss | line back → `FOLLOW`; still lost after `search_s` (**8 s**) → `STOPPED` |
   | `STOPPED` | aims at the line again if it is seen (car not moving) | 0 (automatic stop, no reverse) | line seen continuously for `resume_s` (0.3 s) → `FOLLOW` from `restart_speed` (15 %), then `accel`; after `retry_pause_s` (2 s) → `RETRY` |
   | `RETRY` | as in `SEARCH` | `search_speed` | line back → `FOLLOW` at once (car already moving); after `retry_step_s` (0.5 s) → `STOPPED` again |

   The side is updated only by a line seen for at least `search_reset_s` (0.2 s), so one false
   detection just before a loss cannot flip it nor restart the search timer. `latch_stop=True`
   (option, off by default) keeps the car stopped, without retry steps, until `reset()`.
   `search_turn` went from 30 to 50 because the hairpins of the K6 mat need about 2 s at full lock
   at 15 %. `search_s` went 1.0 → 2.5 s (2026-12-08, K6 hairpins) → 8 s (2026-12-09, real car).

**Emergency stop = WORLD.** The pilot only makes *automatic* stops (line lost too long). The emergency
stop of the web app (D5) is WORLD's job: when pressed, `run.py` / the car sink must send `STOP`
(speed 0) at once and keep sending it, ignoring the pilot, until the user presses Start; Start calls
`pilot.reset()` (wheel 50, speed ramps up from 0). The car adapter should also send speed 0 if no
command arrived for > 300 ms (watchdog) and on any exit (contract: `close()` sends `STOP`).

## Latency (video lag)

The command acts on an image that is already `latency_s` old (default 0.10 s = the D8 bound; set it to
the measured end-to-end value once WORLD measures it on the car). Two simple compensations:
- **aim further ahead when going fast:** the target distance is `lookahead_cm + top_speed_cm_s ·
  speed% · latency_s`: during the lag the car moves that far, so the target must be that much further
  along the line (+1.8 cm at 30 % with 60 cm/s and 0.1 s);
- **no aggressive gain:** pure pursuit has no gain to tune (only geometry); the wheel is smoothed with
  a short τ (0.06 s) and rate-limited. The simulator applies a 100 ms command delay (D37); results with
  150 ms are in "Robustness" below.

## Simulator results (2026-12-08, `SimParams` defaults, seeds 1-5)

**The official lap cannot be counted for a line follower.** `route_checkpoints.csv` goes from the
bottom of the right U (checkpoint 6) straight to the start strip (checkpoint 7), then up the left
side and back down it (9 and 15 are the same place in both directions): it is the path of an
earlier test run that cut across. A car that follows the dashed line (D1) drives one closed loop
("the snake": bottom straight → right loop → right U → middle S → left U → top-left → left side →
start) and passes the checkpoints in the order 1-6, 11-16, 7. So `python -m src.world.sim.bench`
stops at 6-7/16 for us whatever the controller. The numbers below use the same simulator and lap
rule with the checkpoints in snake order (1-6, two points on the middle S, 11-16, 7), run with a
scratch script; 120 s cap so that slow laps are visible. A clean lap = full lap, 0 departures,
< 60 s. Fixing the route is WORLD's (to propose to the teammate).

| Max speed | Before (image-space law): clean laps / full laps 0 dep | After (pure pursuit): clean laps | After: full laps with 0 departures (any time) | After: lap times of the clean laps |
|---|---|---|---|---|
| 15 % | 0 / 0 (all leave the road at the first bend) | 0 | 3 / 5 | 61.1, 61.2, 61.6 s (over 60 s) |
| 20 % | 0 / 0 | 3 / 5 | 3 / 5 | 46.5-47.0 s |
| 25 % | 0 / 0 | 4 / 5 | 4 / 5 | 44.6-44.9 s |
| 30 % | 0 / 0 | 1 / 5 | 1 / 5 | 42.5 s |
| 35 % | 0 / 0 | 2 / 5 | 2 / 5 | 40.1-40.2 s |

At 15 % a lap cannot be under 60 s: the car never goes faster than 15 % (9 cm/s) and the snake is
about 530 cm; even with perfect line detection the lap takes 59.2 s. Clean laps start at 20 %.

### Robustness: the car values are estimates (D37)

Same controller (still configured for wheelbase 6 cm, 30°, 0.1 s), simulator changed with
`dataclasses.replace(SimParams(), ...)`. Snake order, seeds 1-5, 120 s cap. "Perfect line" = the
true dashes of the mat given to the controller instead of the detector (seed 1, 15/30/45/60 %).

| Simulated car | 15 %: clean / full lap 0 dep | 25 %: clean | 30 %: clean | Perfect line |
|---|---|---|---|---|
| defaults (6 cm, 30°, 100 ms) | 0 / 3 | 4 / 5 | 1 / 5 | 4 clean laps (59.2, 43.5, 39.2, 34.2 s) |
| max steering 25° | 0 / 0 | 0 / 5 | 0 / 5 | **fails** at the right U, every speed |
| max steering 35° | 2 / 2 | 1 / 5 | 0 / 5 | 4 clean laps |
| command delay 150 ms | 0 / 2 | 2 / 5 | 0 / 5 | 4 clean laps |
| wheelbase 4.0 cm | 1 / 1 | 2 / 5 | 2 / 5 | 4 clean laps |
| wheelbase 4.5 cm | 3 / 3 | 1 / 5 | 1 / 5 | 4 clean laps |
| wheelbase 5.0 cm | 5 / 5 | 0 / 5 | 1 / 5 | 4 clean laps |
| wheelbase 4.5 cm, controller set to 4.5 | 0 / 2 | 3 / 5 | 2 / 5 | - |

Reading: with a perfect line the controller does not depend on the exact car values, except a
maximum steering angle of 25°: with a 6 cm wheelbase the tightest circle is then 12.9 cm in radius,
wider than the right U of the mat, so no controller can follow it (the car must cut or swing wide).
With the real detector, the counts move by ±2 laps from one variant to the next without a trend:
they are dominated by where the detector fails (Limits), not by the car values.

## Numbers on the lecturer's videos (MacBook, 2026-12-02)

`python -m src.pilot.overlay_video` (LanePilot, default) vs. `--pilot placeholder` (removed 2026-12-28). "Wheel change"
= |wheel(n) − wheel(n−1)| between consecutive frames. ms = detection + control per 848×478 frame.

| Video | Frames | Placeholder: mean / max change, jumps > 20 | LanePilot: mean / max change, jumps > 20 | Mean speed % | Frames at speed 0 | ms mean / p95 |
|---|---|---|---|---|---|---|
| 4.mp4 | 818 | 3.62 / 92 / 34 | 2.13 / 21 / 1 | 38.7 | 23 (788–810, car held by hand) | 0.59 / 0.72 |
| 5.mp4 | 1501 | 4.04 / 100 / 48 | 2.60 / 22 / 2 | 34.6 | 0 | 0.58 / 0.73 |
| 6.mp4 | 595 | 6.09 / 100 / 39 | 2.84 / 20 / 0 | 35.2 | 0 | 0.58 / 0.67 |
| 7.mp4 | 899 | 2.62 / 89 / 26 | 1.48 / 22 / 2 | 39.8 | 0 | 0.58 / 0.68 |
| 8.mp4 | 1455 | 2.28 / 89 / 33 | 1.53 / 21 / 1 | 35.1 | 0 | 0.58 / 0.67 |

The remaining changes > 20 points all happen across a frame gap of 82–88 ms (variable frame timing,
R44): 250 points/s × 0.085 s ≈ 21, as designed. Video 4: the line is lost at 763 (car picked up), the
search ends 1 s later → STOPPED at 788, the line is stable again from 797 → restart at 811 (speed 15 %
then ramp). Video 5, 1071–1082 (car facing a cabinet after a hard left turn): SEARCH with the wheel
full left at 20 %, the line is found again at 1083 on the left, as expected. Fixtures: straight 7:60 →
wheel 55, speed 55; left curves 8:270 → 32 and 4:204 → 25; right curves 5:1023 → 79 and 6:222 → 66.

**After the pure-pursuit change (2026-12-08, same command, detector of the same day).**

| Video | Wheel change mean / max, jumps > 20 (before → after) | Mean speed % (before → after) | Frames at speed 0 (after) |
|---|---|---|---|
| 4.mp4 | 2.13 / 21 / 1 → 1.97 / 21 / 2 | 38.6 → 36.4 | 1 (first frame; no automatic stop any more, see Limits) |
| 5.mp4 | 2.60 / 22 / 2 → 2.56 / 24 / 4 | 34.6 → 31.3 | 1 |
| 6.mp4 | 2.84 / 20 / 0 → 2.72 / 19 / 0 | 35.2 → 26.9 | 1 |
| 7.mp4 | 1.46 / 22 / 2 → 1.63 / 22 / 1 | 39.8 → 34.1 | 2 (frames 0-1) |
| 8.mp4 | 1.54 / 21 / 1 → 1.73 / 26 / 1 | 35.1 → 30.2 | 1 |

Same smoothness; the jumps > 20 still come from frame gaps (250 points/s × gap). The mean speed is
lower because pure pursuit turns the wheel more to bring the car back onto the line the human driver
did not follow (Limits). The first frame (two in video 7) now has speed 0: a new line is accepted when seen twice in a row.

Sample frames (not committed, `outputs/` is ignored): `outputs/overlay/samples_controller/`
(magenta dot = target point; bottom-left debug line: frame, ms, confidence, state, target offset in cm,
curvature asked in 1/cm, bend).

## Real car, 2026-12-09: lost line -> stopped for good (fixed)

First autonomous runs of the real car on a hand-drawn track (white sheet, 100×70 cm peanut). The
car followed the line for 36 s (run 3) and 40 s (run 4), lost it on lamp/window reflections, searched
2.5 s, set the speed to 0 and **never moved again** until the end of the 60 s, even when the line
was detected again at times. Why (replay of the original videos, frame by frame, through `LanePilot`):

1. **A stopped car sees the same image forever.** In run 3 the reflection stays in front of the
   camera: with the car stopped, the detector never finds the line again, so the restart rule
   ("line seen for `resume_s`") could never be met. Nothing in the controller ever moved the car.
2. **The restart rule needed 0.5 s of *continuous* accepted line.** In run 4 the line was found in
   most frames after the stop, but the target alternated between the real line, a kerb (+26 cm) and
   a "far only" path. Every rejected frame reset the timer.
3. **"Far only" paths were taken as a centred line.** When no point of the path was closer than
   60 cm, `_steering` returned "keep the wheel, offset 0". That fake offset 0 became the reference
   of the jump check, so the next real detection looked like a jump and was rejected.
4. **False lines while stopped/searching:** the wheel was aimed at a blob or the solid border
   (wheel 58-75 while the line had gone left).

Changes: search for up to 8 s (still slow, wheel towards the line's side), then the safety stop
with a short RETRY step (0.5 s at the search speed) every 2 s; a line back during a RETRY step is
followed at once, while stopped after 0.3 s; "far only" = lost; while searching, a line asking to
turn against the search side must stay 0.4 s before it is followed (2-3 frames otherwise).

Open-loop replay of the original race videos (`outputs/races/2026-12-09_essai{3,4}_original.mp4`,
1585 frames at ~26.4 fps, cap 50 %, detector of 2026-12-09 afternoon; the car in the video does not
react to these commands, so this only checks that the commands never stay at 0 for ever):

| Video | Frames at speed 0 (before → after) | Longest run at speed 0 | Last frame with speed > 0 | Wheel > 55 between 34 and 48 s (line had gone left) |
|---|---|---|---|---|
| run 3 | 616 → 382 | 23.3 s (to the end) → 2.0 s (a retry pause) | 36.7 s → 59.7 s | 0 → 0 |
| run 4 | 385 → 76 | 8.4 s (to the end) → 2.0 s | 51.7 s → 59.7 s | 93 → 6 |

After the loss in run 3 the detector finds the line in almost no frame (reflection), so the pilot
searches (8 s at 20 %, wheel full left) then alternates 2 s stopped / 0.5 s at 20 %. In run 4 it
keeps searching left and follows the line again whenever it is stable (47-49 s).

Simulator check (no regression): snake order of the K6 mat, seeds 1-5, 20 % and 30 %: 10/10 clean
laps before and after (43.0-43.5 s and 39.0-39.5 s). Hand-drawn peanut (scratch script, 25 %, 40 s,
seeds 1-8 and 11-40, the same frozen copy of the detector for both): 36/38 runs with 2 laps and no
off-road frame before and after, same lap times; seed 22 fails in both (the detector follows another
piece of road), seed 39 cuts a corner in both (14 off-road frames).

## Faster real car, 2026-12-10: slow down before the curve (real-car profile)

Run 6 (2026-12-09, `--throttle-max 0xA0`, `--speed 100`) left the track at 7-7.5 s; run 5 (`0x96`) was
clean for 60 s. Open-loop replay of run 6 through `LanePilot` (camera pitch −2.3°) reproduces the CSV
commands within ±2 points, so the commands below are what the car really received.

**Cause** (frames 160-200):
1. **Too fast on a short straight.** Speed went 20 → 79 % between 5.2 and 6.4 s (accel 60 %/s) on the
   short straight of the S-bend; at 0xA0, 79 % ≈ 0x9C, far above anything run 5 used in a curve.
2. **The curve is seen late and the car cannot brake.** The detector sees the line only ~25-35 cm
   ahead (`visible_cm`, median 32 cm on run 5). The old speed law used the wheel angle and an image
   "bend", which fell to 0.07-0.17 at 6.7-6.8 s, right before the 12 cm-radius right turn: the speed
   only came down because the wheel turned (60 % at 6.9 s, 20 % at 7.1 s). Speed 0x80 only coasts.
3. **Lag.** Cross-correlating the commanded wheel with the camera yaw rate (phase correlation on the
   top of the image) peaks 8 frames ≈ 0.25 s after the command (run 6; run 5: flat 0.2-0.3 s), more
   than `latency_s` = 0.10. The wheel reached 90 only at 7.10 s, as the car was already crossing the turn.
4. The wheel was not rate-limited (raw wheel changed 1-5 points per frame), so the late steering came
   from the speed and the look-ahead, not from smoothing.

**Changes** (`ControllerConfig`, all off by default so the simulator keeps its numbers):
- `ahead_max_speed`, `turn_ahead_full_deg`: `ahead` = largest angle between a ≥3 cm piece of the
  visible floor path and the car's heading, / `turn_ahead_full_deg` (0..1). The speed cap goes from
  `max_speed` (path straight ahead) down to `ahead_max_speed` (absolute %, so a low cap is unchanged).
- `accel_turning`: speed-up rate while `ahead` > 0.5. Slowing down stays immediate (`decel` 250 %/s).
- `predict_pose`: latency compensation by predicting the pose after `latency_s` (current wheel kept)
  and aiming `lookahead_cm` from there, instead of only adding the lag distance to the look-ahead.
- `ControlDebug.ahead`, `ControlDebug.visible_cm` for the overlay/CSV.

`REAL_CAR_CONTROL` / `real_car_config(camera)` in `lane_pilot.py`: `latency_s` 0.25, `predict_pose`,
`ahead_max_speed` 40, `turn_ahead_full_deg` 45, `accel` 30, `accel_turning` 20.

**Why a profile and not new defaults.** In the stock simulator (no inertia, 100 ms delay) the old
controller is already clean up to 80 % (5/5 laps at 42 s); the early slowdown only costs lap time
there (e.g. `ahead_max_speed` 40 + latency 0.25: 60 % → 58.8 s, 80 % → 1/5 clean). A "real-like"
copy of the simulator (test-only patch in `outputs/control_speed/realcar.py`: 250 ms delay, speed lag
0.3 s up / 0.6 s down = coasting, servo 300 points/s) reproduces run 6: the old controller leaves the
road at 40, 50 and 60 % (0/5 clean). The real car must use the profile (`run.py`/`race.py`).

**Simulator, snake order, seeds 1-5, 60 s** (clean = full lap, 0 departures, < 60 s):

| Car | Controller | 40 % | 50 % | 60 % | 80 % |
|---|---|---|---|---|---|
| stock sim | old (= defaults now) | 0/5 (all laps > 60 s, 0 dep.) | 5/5, 57.5 s | 5/5, 50.1 s | 5/5, 42.0 s |
| real-like | old | 0/5, departures | 0/5, departures | 0/5, departures | 0/5, departures (4.5 s) |
| real-like | `latency_s` 0.25 only | 0/5 (> 60 s, 0 dep.) | 4/5, 57.4 s | 2/5, 51.5 s | - |
| real-like | profile without `accel` 30 (`ahead_max_speed` 40, full 60°) | 0/5 (> 60 s, 0 dep.) | 5/5, 59.5 s | 5/5, 55.1 s | 1/5 |
| real-like | REAL_CAR_CONTROL | 0/5 (> 60 s, 1 departure) | 0/5 (> 60 s, 0 dep.) | 5/5, 58.2-59.0 s | 3/5, 56.3-56.5 s |

Hand-drawn peanut (real-like car, 40 s, seeds 1-8; clean = ≥ 1 lap and no off-road frame):
old 25 % 7/8, 40 % 7/8, 60 % 4/8 → profile 6/8, 4/8, 5/8 (15/24 vs 18/24). **Not better on the
peanut.** The failing seeds change from one variant to the next (seeds 4, 5, 8 at 25/40 %: profile
without `predict_pose` fails seed 8, `latency_s`+`predict_pose` alone fails 4 and 8, the speed part
alone fails 5): the departures there follow where the detector loses the line, not the speed. Seed 6
fails in every variant (detector).

**Open-loop replay of run 6 with the profile** (the filmed car does not react, so this only shows the
commands): max speed 79 % at 6.43 s → 47 % at 6.33 s; speed at 6.43 s 79 → 37 %, at 6.90 s
60 → 31 %; speed ≤ 40 % from 7.00 s → 6.37 s (0.63 s earlier); wheel ≥ 50 (turning right) at
6.50 → 6.37 s, ≥ 70 at 6.77 → 6.70 s, ≥ 90 at 7.10 → 7.03 s. Run 5: mean speed 36 → 22 % (the peanut
always shows a curve, so the car mostly drives at `ahead_max_speed` × wheel factor; with 0xA0 that is
about the throttle run 5 used, 0x91-0x93).

Scripts (not committed, `outputs/` is ignored): `outputs/control_speed/replay.py` (open loop),
`latency.py`, `pb2.py` (snake bench, `REAL=` real-like car, `OLD=1` frozen old controller),
`peanut_bench.py`, `trace.py`.

Limits: the speed in cm/s of the real car per % was not measured (floor odometry on the white sheet
was too noisy); `ahead_max_speed` is a % of the throttle range, so with a higher `--throttle-max`
(0xB0) it should be lowered (~25) to keep the same real speed in curves.

## Real steering, 2026-12-10: radii, dead zone, turn speed floor, racing line (real-car profile)

**Measurements, second series (2026-12-10 evening, CURRENT):** `run.py probe` at throttle 0x96, full lock, about a
quarter circle filmed from above, ±25 %: full right (0xC0) 12-15 cm radius, full left (0x40) 10-13 cm. The profile
uses **12 cm on both sides**. Even at 0x96 the car crawls at full lock (~3 cm/s; much faster straight), so the turn
floor was raised from 26 % to **50 %**.

**Measurements, first series (2026-12-10 afternoon, SUPERSEDED for the radii):** car filmed from above on the
70×100 cm sheet, `run.py probe` at throttle 0x93 for 3 s, about ±30 %: full left (0x40) on a ~20 cm radius (wrong:
see above), full right (0xC0) on ~14 cm; 25 % (0x60)
only on ~55 cm (a large dead zone around the centre, worse to the left). With the wheels turned the car
crawls: ~3 cm/s at 0x93, 2-3 cm/s at 0x90. Races 7 and 9 (tight track: middle-line radii 9-13 cm, road
12.5-16 cm) spent 6-11 s at full lock while drifting out. Before this change the controller turned a
curvature into a wheel % with the bicycle model (wheelbase 6 cm, 30°: full lock = 10.4 cm radius), so it
asked for about half the lock the real car needs (e.g. a 20 cm bend → wheel 78 instead of 0/100).

**Four options in `ControllerConfig`, all off by default** (defaults and the stock simulator unchanged:
same commands, frame for frame, as before on races 5 and 9 with the defaults and with the old profile).
`REAL_CAR_CONTROL` / `real_car_config(camera)` (`lane_pilot.py`) turn them on:

| # | Option | Parameters (profile value) | What it does |
|---|---|---|---|
| 1 | Measured steering limits | `min_radius_left_cm` (12; was 20), `min_radius_right_cm` (12; was 14), `tight_slow_from` (0.7) | The wheel is linear in curvature with full lock = 1/radius on each side (pure pursuit asks for a curvature; it is now turned into the wheel the real car needs, clamped at full lock). `tight` = asked curvature (or the path bend ahead, whichever is larger) / the car's tightest curvature on that side; above 0.7 the speed cap goes down towards the turn floor (at 1.0 it is the floor): the car slows before the wheel saturates. |
| 2 | Dead-zone compensation | `dead_zone_left` (10), `dead_zone_right` (10, not measured: same as left), `dead_zone_ramp` (2) | `compensate_dead_zone(wheel, left, right, ramp)`, a pure function applied only to the Command sent: a request `d = wheel − 50` is sent as `50 ± (dead + (50 − dead)·|d|/50)`. 50 stays exactly 50, 0 and 100 are unchanged; under `ramp` points the output ramps from 50 (no left/right chatter around straight). Smoothing, the rate limit and the pose prediction work on the requested wheel. 10 points from the 25 % measurement: if the curvature is linear past the dead zone, 1/55 cm at 25 % and 1/20 cm at full lock give a dead zone of 0.21 × 50 ≈ 11 points. |
| 3 | Turn speed floor | `turn_min_speed` (50 %; was 26 %) | Speed floor while following = `min_speed + (turn_min_speed − min_speed) × lock` (lock = \|wheel − 50\|/50, requested wheel): 20 % straight, 50 % at full lock. Never above the speed cap (`--speed`, web app): with `--speed 30` the floor is 30. It is also above `ahead_max_speed` (40): at full lock the floor wins, which is the point (the turning car needs throttle, it has no brake problem at 3 cm/s). |
| 4 | Racing line | `racing_shift` (**0 = off** in the profile; 0.5 to try), `road_width_cm` (13), `racing_full_radius_cm` (30), `racing_window_cm` (15) | `path_bend` = mean signed curvature of the floor path over up to 15 cm (heading of the first 3 cm vs the last 3 cm). Two bends: *far* = from the target point on, *near* = between the car and the target. The target moves sideways (normal to the path) by `S(near) − S(far)`, `S(k) = racing_shift × road_width/2 × clip(k × 30 cm, −1, 1)`, clipped to ±`racing_shift × road_width/2` (3.25 cm at 0.5 and 13 cm). Approach (only the far bend): towards the **outside** (wide entry). Apex/exit (only the near bend, the rest straight or out of sight): towards the **inside**. Long bend (both): the middle line. The jump check keeps using the middle line, so the shift never looks like a jump. The detector does not measure the road width: the bound comes from `road_width_cm`, not from the image. |

**Speed % → throttle byte** (`speed_to_byte` in `src/world/car.py`: 0 = 0x80, 1-100 % linear from 0x8E to
`--throttle-max`, rounded):

| `--throttle-max` | 20 % | 26 % | 30 % | 40 % | 45 % | 48 % | 50 % | 53 % | 54 % | 57 % |
|---|---|---|---|---|---|---|---|---|---|---|
| 0x96 (default) | 0x90 | 0x90 | 0x90 | 0x91 | 0x92 | 0x92 | 0x92 | 0x92 | 0x92 | 0x93 |
| 0xA0 (races 6-9) | 0x91 | 0x93 | 0x93 | 0x95 | 0x96 | 0x97 | **0x97** | 0x97 | 0x98 | 0x98 |

`turn_min_speed` 50 % is 0x97 with 0xA0 (48-53 % all send 0x97, 54 % sends 0x98). With `--throttle-max 0x96` 50 % is
only 0x92 and 100 % is 0x96: there the floor cannot reach 0x97 at all, so use 0xA0 with this profile. (The first
value, 26 % = 0x93, is superseded.) Smallest % that sends a given byte:
`ceil(1 + 99 × (byte − 0x8E − 0.5) / (max − 0x8E))` (0x93 with 0xA0: 25.75 → 26; with 0x96: 56.7 → 57).

**Simulator benchmark, second series (2026-12-10 evening, CURRENT profile: radii 12/12 cm, floor 50 %).**
MEASURED in the simulator, scratch `outputs/real_steer/v2.sh`, results in `v2_*.txt`. Setup: seeds 1-5, 60 s, clean
= one lap with 0 departures, the partner's tracks loaded with `Track(params, name=...)`. Two cars:
- **Standard simulator car**: turns on 7.8 cm, no dead zone. The profile does not fit it (more wheel change per
  frame), so its numbers are given as they come.
- **"Measured car" model** (scratch patch of `Vehicle.step`, ESTIMATE): 12/12 cm radii, 22 % dead zone, 250 ms
  delay, speed lag. Speed drops by `0.40 × lock`, so it crawls at 3 cm/s at full lock and 45 % (= 0x96 with 0xA0),
  as measured. Clean laps / 5 (time of the clean laps):

| Car | Track | Default 40 % | Default 60 % | New profile 40 % | New profile 60 % |
|---|---|---|---|---|---|
| standard | road1 (lecturer, road 9.7 cm) | 5/5 (20.4 s) | 5/5 (15.2 s) | 4/5 (15.7 s) | 5/5 (14.8 s) |
| standard | road2 (17 cm) | 5/5 (33.4 s) | 5/5 (23.4 s) | 5/5 (28.6 s) | 5/5 (25.9 s) |
| standard | track1 | 5/5 (17.6 s) | 5/5 (13.5 s) | 5/5 (13.4 s) | 5/5 (12.5 s) |
| standard | k6 | 5/5 (34.0 s) | 5/5 (25.6 s) | 5/5 (28.0 s) | 2/5 (24.7 s; 5 departures) |
| measured model | track1 | 0/5 (stalls at full lock, 2/12 checkpoints) | 0/5 (stalls) | 0/5 (stalls, 2-4/12) | **3/5** (30.4 s; 3 departures) |
| measured model | road1 | 0/5 (stalls) | 0/5 (stalls) | 0/5 (stalls, 6/12) | **5/5** (31.7 s) |

On the standard car, |Δwheel| per frame goes from 0.9-2.2 (default) to 2.7-3.9 (profile).

Reading:
- **Old profile (radii 20/14, floor 26 %) on the measured model:** 0/5 on track1 and road1 at 40, 60 and 100 %.
  The car stalls at full lock.
- **Why `--speed` matters:** the speed cap (`--speed`, web app) also caps the turn floor. With `--speed 40` the
  floor is 40 % and the model car stalls in the first tight bend.
- **New profile at `--speed 100`:** 0/5 on both tracks, about 2 departures per run, too fast into the bends. Lap
  times 60 % → 100 % are not comparable because no lap is clean at 100 %.
- **Advice for the real car with this profile: `--speed 60` and `--throttle-max 0xA0`** (60 % = 0x99). This
  rests on the crawl model, which is an ESTIMATE.

Time (D8, alone on the MacBook):
- real race video essai9 at 1280×720: `LanePilot.process` 3.4 ms mean, 3.8 ms p95, 21.6 ms max (controller part
  0.05 ms);
- simulator road1 at 640×360: 4.0 ms mean, 10.2 ms max.

**Simulator benchmark, first series** (2026-12-10 afternoon, profile with radii 20/14 cm and floor 26 %; SUPERSEDED
by the second series below, kept for the ablation and the racing-line attempts; MEASURED in the simulator; scratch scripts, not committed:
`outputs/real_steer/bench.py`, `final.sh`, results `f*.txt`). The simulator car cannot be given these limits
from outside: `SimParams` has one symmetric `max_steer_deg`, no dead zone and no speed loss in turns. So
`bench.py` replaces `Vehicle.step` **in the scratch process only** (`src/world` is not changed) with a
"measured car": 250 ms delay, speed lag 0.3 s up / 0.6 s down (no brake), servo 300 points/s, dead zone 22 % of
the half range, full lock 1/20 cm left and 1/14 cm right, speed loss `0.12 × lock` (crawling in turns; ESTIMATE).
Tracks: K6 (official 15 checkpoints), "peanut" (our home track: radii 12-14 cm, road 13 cm) and "hand" (wobbly
hand-drawn peanuts, road 10-16 cm, one per seed). 60 s per run; clean = at least one lap and 0 departures
(rear-axle point off the road). "old profile" = `REAL_CAR_CONTROL` before this change, "new profile" = now
(racing line off), "+ racing" = new profile with `racing_shift` 0.5.

| Car | Track, max speed, seeds | Default | Old profile | New profile | New + racing |
|---|---|---|---|---|---|
| measured | peanut, 40 % and 100 %, 1-3 | 0/3, 0/3 (6-7 departures) | 0/3, 0/3 (3 departures) | **3/3, 3/3** (22.5 s laps) | 3/3, 3/3 (22.4 s) |
| measured | hand, 100 %, 1-8 | 0/8 (off road 328 s in total) | 1/8 (107 s) | **5/8** (65 s, laps 21.9 s) | 5/8 (106 s) |
| measured | K6, 40 % / 100 %, 1-5 | 0/5 / 0/5 (off road 174 / 192 s) | 0/5 / 0/5 (176 / 174 s) | 0/5 / 0/5 (84 / 99 s) | 0/5 / 0/5 (94 / 139 s) |
| radii 30 % larger (26/18 cm) | peanut / hand, 100 % | - | 0/3 / 0/8 | 0/3 / 0/8 (off road 27 / 169 s vs 73 / 269 s) | 0/3 / 0/8 |
| radii 30 % smaller (14/10 cm) | peanut / hand, 100 % | - | 3/3 (22.6 s) / 4/8 | 3/3 (19.6 s, 3 laps) / **6/8** | - |
| measured, no dead zone | hand, 100 % | - | 3/8 | **7/8** | - |
| stock simulator | K6, 20 % / 40 %, 1-5 | 5/5 (43.2 s) / 5/5 (34.0 s) | 5/5 / 5/5 | **1/5 / 0/5** | - |
| stock simulator | peanut, 40 % / 100 %, 1-3 | 3/3 / 3/3 | 3/3 / 3/3 | 3/3 / 3/3 | - |

Which option does the work (measured car, peanut, 100 %, seeds 1-3, old profile + one option): radii 3/3
(30.2 s), dead zone 3/3 (28.1 s), radii + dead zone 3/3 (30.6 s), turn floor alone 0/3 (6 departures: faster
but still under-steering), racing line alone 0/3 (1-2 departures). All together: 3/3 in 22.5 s.

Reading:
- On the measured car the new profile is the only one with clean laps on the tight tracks, and it is also
  better when the car turns 30 % better than measured or has no dead zone (so it does not depend on the exact
  numbers in that direction). When the car turns 30 % worse, no profile is clean (the bends are tighter than
  the car), but the new one is off the road for less than half the time.
- **K6 with the measured car is not drivable by any variant**: its first left corner needs less than 20 cm of
  radius and is seen only ~25 cm ahead. If the lecturer's track has bends of 0.75-0.9 × road width (13-15 cm
  for a 17 cm road), left bends are at the limit of this car: measure the left radius again on the car.
- **On the stock simulator the new profile is worse on K6** (over-steering, |Δwheel| per frame 3.7-4.0 vs
  1.25). That car turns on 7.8 cm (4.5 cm / tan 30°), 2.6 times tighter than the radii of the profile. Ablation
  (40 %): radii alone 2/5, radii + dead zone 1/5, dead zone alone 5/5, floor alone 5/5. With the stock car's
  real radius (7.8 cm both sides, no dead zone) the same profile gives 4/5 and 4/5, |Δwheel| ~1. So the radii
  must match the car: the profile is for the real car only (as before), never for the stock simulator.
- **Racing line: no gain in 3 attempts**, kept in the code (opt-in, tested) but off in the profile.
  1. Outside of the bend beyond the target only: peanut 5/5 but 2.4 s per lap slower; nothing on K6.
  2. The same, also measured inside the corner: the car stayed wide in bends it could hardly make (peanut 0/3).
  3. Outside before / inside at the apex (the code now): equal clean laps everywhere, more time off road on the
     hand tracks (106 vs 65 s).
  The bends of our tracks are long (≥ 180°) and seen only ~25 cm ahead, so there is little room to enter wide.
  To try it on the car: `racing_shift=0.5` in `REAL_CAR_CONTROL`.
- `dead_zone_ramp` 5 instead of 2: no change (hand 5/8; stock K6 1/5).

**Open-loop replay** of the real races (camera pitch −2.3°, `--speed 100`; the filmed car does not react):

| Race | Profile | Full-lock frames | Wheel 1-9 points from 50 | Mean speed % at \|wheel − 50\| ≥ 40 |
|---|---|---|---|---|
| essai9 (tight track, 1587 frames) | old | 961 | 181 | 18.8 |
| essai9 | new | 1208 | 15 | 22.4 |
| essai5 (peanut, 1581 frames) | old | 185 | 115 | 20.0 |
| essai5 | new | 973 | 20 | 25.9 |

The new profile turns earlier and harder (the old mapping asked for about half the lock the car needs), almost
never sends a wheel inside the dead zone, and keeps more throttle at full lock.

**Time (D8, < 50 ms):** essai9, 800 frames at 1280×720, MacBook, alone: `LanePilot.process` 2.0 ms mean, 2.2 ms
p95, 3.0 ms max; the controller part 0.03 ms (0.025 ms before).

**Defaults unchanged:** with `ControllerConfig()` and with the old profile values, the commands are the same as
before the change on every frame of essai5 and essai9 (3168 frames, `outputs/real_steer/same_as_head.py`); the
stock K6 bench gives the same numbers as in [benchmark](../benchmark.md) (5/5, 43.2 s at 20 %, 34.0 s at 40 %).
Tests: `tests/pilot/test_real_steering.py`.

## Races 10-11, 2026-12-10: late at the first corner of track1

**What happened.** Both races used the real-car profile (`outputs/car_test/race.py --real-profile --throttle-max
0xA0`):
- essai10, `--speed 60`: ended at 16 s by a WiFi stall;
- essai11, `--speed 50`: 63 s.

Both left the road at the same left 90° corner at the end of the start straight.

**Open-loop replay** (camera pitch −2.3°, CSV timestamps; scratch `outputs/real_steer/corner.py`, `variants.py`).
The commands match the CSV within ±2 points on 88 % of the frames (essai11) and 91 % (essai10).

**essai11, frame by frame:**
- 2.4-2.9 s: wheel 37-57, speed 41-47 %. The car is on the straight; the dashes run straight up to ~24 cm.
- 2.95-3.24 s, the wrong right turn:
  - the dashes are 1-2 cm to the right near the car;
  - they bend left only beyond ~17-20 cm (path points (13,+1) (24,−1) (40,−9) (41,−19) cm);
  - the 12 cm target, taken from the predicted pose, is on the straight part, so pure pursuit asks for a slight
    right turn (raw 52-60);
  - the dead-zone compensation (10 points) turns it into 62-67.
- 3.28-3.45 s: the target reaches the bend, wheel 35 → 24 (the "28 %" seen on the overlay).
- 3.6 s: full lock, with the corner ~10 cm away.
- 3.98 s: the line leaves the image on the left (only 12 cm of it left in view).
- During the corner the speed is 23-38 %: cap `ahead_max_speed` 40, then the turn floor, which climbs only at
  `accel_turning` 20 %/s.
- The detector alternates between short (13-22 cm) and long (≥ 30 cm) paths from one frame to the next.

**essai10, frame by frame:**
- No wrong right turn.
- The corner appears in the detected path only at 3.17 s, ~17-20 cm ahead (at 3.07 s the path is only 13 cm long).
- Wheel 19 at once; full lock (≤ 2) at 3.40 s.

**Root cause.**
- A sharp corner is seen only ~20-25 cm ahead.
- Pure pursuit asks for `2·lateral/distance²`, so it reaches full lock only when the corner is ~10-15 cm away.
- A car with a 12 cm radius plus ~0.25 s of lag needs about 18 cm to start a 90° turn.
- In essai11 a small correction the wrong way, enlarged by the dead-zone compensation, put the car to the
  outside just before the corner.
- The speed was already low (23-31 %). The turn radius (12 cm) is not the limit.

**Tried, 3 attempts, all rejected.** The code is kept, opt-in and tested: `corner_turn_in_cm`, `corner_deg`,
`corner_ramp_cm`, `first_corner()`. Rule: when the first corner of the path (a piece more than 40° from the
heading) is within `corner_turn_in_cm`, ask at least `f × the tightest curvature` towards it, with f going 0 → 1
over 6 cm, and drop any request the other way.
1. **Turn-in 24 cm** (and with `lookahead_cm` 16).
   - Replay: full lock 0.14-0.2 s earlier (essai11 3.58 → 3.38 s, essai10 3.37 → 3.23 s).
   - Simulator, measured-car model at 50 %: track1 4/5 → 0/5, road1 5/5 → 0/5.
   - Simulator, standard car, track1: 5/5 → 0/5.
   - Turn-in 24 or 18 cm alone (without the SEARCH floor): 0/5 on both tracks.
   - It cuts the bends of the narrow simulated roads.
2. **Only "do not steer away from a near corner"** (no forced lock): no effect on the replay. The wrong right turn
   comes before the corner is within 24 cm.
3. **Turn-in only for sharp corners** (`corner_deg` 60): replay gain 0.03 s on essai11.

**Kept in the profile: `search_min_speed` 50 %** (0x97 with 0xA0). SEARCH and RETRY are never slower than this,
still within the speed cap. In the essai11 replay the search speed is 42-50 % instead of 20 %. The simulator
does not change (measured-car model):

| Profile | track1, 50 % | track1, 60 % | road1, 50 % | road1, 60 % |
|---|---|---|---|---|
| v2 | 4/5 (32.0 s) | 3/5 (30.4 s) | 5/5 (33.0 s) | 5/5 (31.7 s) |
| now | 4/5 (31.4 s) | 3/5 (30.1 s) | 5/5 (32.7 s) | 5/5 (31.6 s) |

**Standard car, clean laps / 5** (default / v2 / now). The profile does not fit this car, see above:

| Track | 50 % | 60 % |
|---|---|---|
| track1 | 5 / 5 / 5 | 5 / 5 / 5 |
| road1 | 5 / 5 / 5 | 5 / 5 / 4 |
| k6 | 5 / 4 / 3 | 5 / 2 / 2 |

**Time (D8):** essai11 at 1280×720, alone: 3.4 ms mean, 4.0 ms p95, 18 ms max per frame.

**Open questions** (not decided here):
- slow down earlier before a sharp corner (lower `ahead_max_speed`);
- a smaller dead-zone compensation (the wrong right turn: 62-67 with 10 points, 51-59 with none);
- a camera that sees further: pitch or mounting (WORLD / hardware).

## Road edges, 2026-12-11: gentle nudge and edge follow (real-car profile)

This needs the detector's solid edges (`LaneEstimate.edges_ground`, see [vision_notes.md](vision_notes.md)
"Solid road edges"). Everything is off by default. The values below are in `REAL_CAR_CONTROL` /
`REAL_CAR_DETECTOR`.

Ron's requirement: the dashes stay the main target, and the edge must never make the car over-correct and lose them.

| Option | Profile | What it does |
|---|---|---|
| `edge_margin_cm` | 4 | Edge points at most `edge_near_cm` (15) ahead are used. If the nearest one is closer than 4 cm sideways, the wheel is **nudged** away from it. |
| `edge_push_max` | 12 | The nudge is proportional to how far inside the margin the car is: 0 at the margin, 12 points on the edge, never more. It stops by itself once the car is back inside the margin. |
| `edge_push_rate` | 40 /s | The nudge changes by at most 1.6 points per frame at 25 fps, so it never jumps. It decays at the same rate when the line is lost. |
| (rule) | | The nudge only goes towards the side where the dashes are (the target point). It never steers the car past the dashes, and never when the dashes are on the edge's side (car outside the road). The nudge is added to the requested wheel; smoothing, the rate limit and the dead zone come after it. |
| `edge_follow_offset_cm` | 6.5 | Line lost (SEARCH), and an edge within `edge_follow_range_cm` (30) of the car: instead of the blind full-lock search, pure pursuit on a path 6.5 cm from that edge, **on the car's side of it**. The search timer, the speed and STOPPED/RETRY are unchanged. Assumption: the car is still on the road. If it is already outside, this follows the edge on the outside (essai10 from 7.4 s). |

Debug: `ControlDebug.edge_cm` (signed distance of the nearest edge), `edge_push`, `edge_follow`. The status line of
the replay videos shows them.

**Line losses (count of FOLLOW → SEARCH), with vs without the edge safety** (Ron's check):
- **Open-loop replay.** The images are the recorded ones; dead zone 5, speed cap = the CSV's maximum.

  | Race | before (no edges) | edge detection only | + edge safety |
  |---|---|---|---|
  | essai10 | 3 | 5 | 5 |
  | essai11 | 39 | 26 | 24 |
  | essai15 | 19 | 14 | 14 |
  | essai17 | 4 | 4 | 4 |

  - The nudge was active on 22-373 frames per race: mean 2-6 points, never more than 11.8.
  - Edge follow ran on 79-541 frames, mostly while the real car was lost or stopped.
- **Simulator.** Same settings as Ron's best run: dead zone 5, `racing_shift` 0, `ahead_max_speed` 40. Seeds 1-5,
  60 s. Scratch `outputs/vision_edges/vbench.py` + `run_sim.sh`; the measured-car model is from
  `outputs/real_steer/bench.py`. Cells: clean laps / 5, median lap time, departures, line losses.

  | Car, track, speed | base (profile before) | edge detection only | + edge safety |
  |---|---|---|---|
  | standard, track1, 30 % | 5/5, 15.2 s, 0, 5 | 5/5, 15.1 s, 0, 5 | 5/5, 15.1 s, 0, 5 |
  | standard, track1, 35 % | 5/5, 14.1 s, 0, 5 | 5/5, 13.8 s, 0, 5 | 5/5, 13.8 s, 0, 5 |
  | standard, road1, 30 % | 5/5, 17.6 s, 0, 5 | 5/5, 17.8 s, 0, 5 | 5/5, 17.6 s, 0, 5 |
  | standard, road1, 35 % | 4/5, 16.4 s, 1, 6 | 5/5, 16.4 s, 0, 5 | 5/5, 16.2 s, 0, 5 |
  | standard, k6, 30 % | 5/5, 31.7 s, 0, 9 | 5/5, 31.9 s, 0, 14 | 4/5, 32.0 s, 2, 14 |
  | standard, k6, 35 % | 5/5, 28.9 s, 0, 8 | 4/5, 29.2 s, 2, 15 | 4/5, 29.4 s, 1, 13 |
  | measured, track1, 30 / 35 % | 0/5 (stalls at 2/12) | 0/5 (same) | 0/5 (same) |
  | measured, track1, 50 % | 0/5, 5 departures, 10 | 0/5, 5, 10 | **3/5, 30.0 s, 2, 10** |
  | measured, road1, 30 / 35 % | 0/5 (stalls at 2 or 6/12) | 0/5 | 0/5 |
  | measured, road1, 50 % | 4/5, 31.5 s, 2, 5 | 5/5, 31.6 s, 0, 5 | 5/5, 32.0 s, 0, 5 |

**Reading.**
- The edge safety never adds line losses compared with edge detection alone (replay or simulator), so it stays on.
- On the tracks of the real car it helps or changes nothing:
  - measured car, track1, 50 %: 0/5 → 3/5;
  - road1: 4/5 → 5/5.
- **K6 is worse with the edge DETECTION** (line losses 8-9 → 13-15, one seed with departures). K6 is the lecturer's
  mat with kerbs; the default pilot used there is unchanged. Not investigated further. Before using this profile
  on K6, check it there.
- At 30-35 % the measured-car model stalls whatever the variant: the speed cap also caps the turn floor (see
  "Real steering").

**Time** (alone on the MacBook, `LanePilot.process` at 1280×720, essai11/15/17): profile without edges 1.9-2.1 ms
mean, with edges 2.8-3.4 ms mean, p95 ≤ 4.3 ms, max 26 ms (D8: 50 ms).

Tests: `tests/pilot/test_road_edges.py` (pure helpers `nearest_edge`, `edge_follow_path`; the nudge is
proportional, capped, rate-limited and one-sided; nothing outside the margin; edge follow when lost; overlay in red).

## Turn throttle boost, 2026-12-11: more gas only at full lock (real-car profile, off by default)

**Evidence (Telecar, measured 2026-12-11).** The throttle byte is `speed_to_byte(speed, throttle_max)` (WORLD,
`src/world/car.py`): `0x8E + (throttle_max - 0x8E) * (speed - 1) / 99`. Races use `--throttle-max 0xA0 --speed 30`,
so 0x93 everywhere.
- Full-lock right circles filmed from above:
  - at 0x96: 7.3 s per lap, circle ~15 % larger than with the phone app;
  - at 0x9A: 4.0 s per lap, about the app's circle (app: 3.9 s).

  At low throttle and full lock the front wheels scrub and the car turns **wide**. More throttle at full lock gives a
  **tighter** turn.
- essai19 (0x93 everywhere): the first corner was OK. Then it failed in the tight S valley: full lock (wheel 0 or 100)
  for 8-11 s, still too wide.
- essai20 (`--throttle-max 0xB0`, 0x98 everywhere): it failed the **first** corner, which 0x93 passed in essai15 and
  essai19. It turned full left too late (the camera sees ~20-25 cm ahead, ~0.25 s lag). So more throttle on the
  approach is bad.

**Option** (`ControllerConfig`, all off by default; `turn_boost_speed=None` in `REAL_CAR_CONTROL` too):

| Option | Default | What it does |
|---|---|---|
| `turn_boost_speed` | None (off) | Speed % aimed for at full lock while FOLLOWing a seen line. It is **not capped** by `set_max_speed` / `--speed`; the cap still holds everywhere else (straights, approach, search). It never lowers the speed. |
| `turn_boost_from` / `turn_boost_full` | 35 / 45 | Boost share is linear in `|wheel - 50|`: 0 below 35 points, full from 45 points (wheel 5 / 95). It is the **requested** wheel (smoothed, before the dead-zone compensation), i.e. the car's actual steering command. |
| `turn_boost_accel` | 300 %/s | Acceleration while boosting: 30 → 65 % in ~0.12 s. Leaving the lock uses the normal `decel` (250 %/s). |

Choices:
- **Based on the steering command only, not on what the camera sees** (Ron, 2026-12-11: the car must work on other
  floors, rooms and tracks). The trigger is "the pilot is already asking (nearly) the tightest turn". That depends
  on the car, not on the track or the lighting. The vision only matters through the wheel it produces.
- **Not while the line is lost** (SEARCH / RETRY / STOPPED). The search drives blind at full lock, and more gas
  there drives the car further from where the line was lost. The search keeps `search_min_speed` (capped by
  `--speed`). During a jump HOLD (≤ `jump_hold_s` = 0.25 s) the speed is simply held.
- **Approach unchanged.** `ahead_max_speed`, `tight_slow_from` and the cap still slow the car before the corner.
  The boost starts only once the wheel is past 35 points, i.e. in the corner.

**Bytes** (`--throttle-max 0xA0`, checked with `speed_to_byte`): 30 % → 0x93, 50 % → 0x97, 54 % → 0x98,
60 % → 0x99, 65 % → 0x9A, 70 % → 0x9B. The launcher prints the cap byte and the boost byte in its settings line.

**Commands** (Ron's launcher `outputs/car_test/race.py`, essai19 settings plus `--turn-gas`):
```
.venv/bin/python outputs/car_test/race.py --real-profile --throttle-max 0xA0 --speed 30 --frame-timeout 3 --dead-zone 5 --turn-gas 60 --max-frames 1560 --name essai21
.venv/bin/python outputs/car_test/race.py --real-profile --throttle-max 0xA0 --speed 30 --frame-timeout 3 --dead-zone 5 --turn-gas 65 --max-frames 1560 --name essai22
```
(Windows: `.venv\Scripts\python outputs\car_test\race.py ...`.)

**Simulator check.** Scratch `outputs/real_steer/bench.py`, "measured car" model with
`CAR='{"rl":12,"rr":12,"drag":0.40}'`, profile `after` (= `REAL_CAR_CONTROL`), speed cap 30 %, seeds 1-5, 60 s.

| Track | boost off | `turn_boost_speed` 65 |
|---|---|---|
| track1 | 0/5 clean laps (all stall at checkpoint 2/12, full lock) | 4/5 clean, 1st clean lap 21.5 s, 3 departures (seed 4) |
| road1 | 0/5 (all stall at 2/12) | 5/5 clean, 32.4 s, 0 departures |

Limits of this check:
- In this model the radius does **not** depend on throttle. Only the turning drag that stalls the car at 30 % is
  modelled. So it shows that the boost removes the "crawling / stalled at full lock" failure, and that the extra
  speed in corners costs one departure seed on track1.
- It cannot show the real gain (a tighter circle). That has to be checked on the car: start with 60, then 65.

Dry run without the car (essai19's original video, `--turn-gas 65`, commands sent only to 127.0.0.1): the settings
line shows `speed cap 30 % = 0x93 (throttle max 0xA0), turn gas 65 % = 0x9A ...`. In the CSV:
- frames with `|wheel-50| >= 45`: speed 30-65 (65 once the boost is complete; 30 while searching);
- frames with `|wheel-50| < 35`: never above 30.

Tests: `tests/pilot/test_turn_boost.py`. They cover: off = identical commands; ramp; full lock escapes the cap on both
sides; nothing on a straight or a gentle bend; quick rise and fall; nothing while lost; never lowers the speed;
invalid values rejected.

## S-bend failures, 2026-12-11 (races 15, 17, 19, 21b)

No race has passed the S of track1 yet. Method: open-loop replay of each original video through the real-car pilot
with the race's settings (camera pitch −2.3°, CSV timestamps; scratch `outputs/s_bend/replay.py`, `compare.py`).
The replayed commands match the CSV within ±2 points on 95 % (essai15), 76 % (17), 92 % (19) and 79 % (21b) of the
frames. `tight` = asked curvature / the car's tightest curvature (1/12 cm); > 1 = the car cannot do it.

| Race (settings) | What happened, frame by frame |
|---|---|
| essai15 (`--speed 30 --dead-zone 5`, 0x93 everywhere) | 21.4-22.4 s: S transition left → right; the raw wheel flips between 0 and 60-90 from frame to frame (short and long detected paths alternate), the wheel stays at 20-40. 22.5-24.2 s: full right in the right hairpin, `tight` 1.2-3.7, line lost 24.3 s, found again after a full-right search. 32.5-34.2 s: full left in the tight left U-turn, speed 23-30 % (0x92-0x93), line 3-7 cm to the left (the car is outside), `tight` median 1.36, max 2.49; lost at 34.3 s, off the road. |
| essai17 (`--racing 0.5`) | 6.9-7.5 s: the racing line moves the car to the right (wheel 63-71) before the left bend. 7.97-9.26 s: full left, speed 29-30 %, line 3-10 cm to the left, `tight` median 1.70: too wide. 9.30-9.49 s: jump HOLD (line seen across the image). **9.53 s: one frame accepted after the hold asks full right; it flips the remembered side, and the search (9.56 s on) turns RIGHT, away from the line** (wheel 13 → 96 in 0.35 s). A bug, see the fix below. |
| essai19 (as 15 + edges) | 16.3-17.2 s: full left, line 10 cm to the left (car on the outside). 17.3-17.7 s: the line beyond ~15 cm already curls to the right (right hairpin), but the 12 cm target is still on the near, left part: the wheel goes 10 → 46 only; it reaches full right at 18.0 s (~0.6 s after the right bend became visible). 17.8-19.1 s: full right, speed 23-30 %, `tight` median 1.85; the line ends up across the image 5-6 cm ahead; lost 19.2 s; then 10 s of full right circling (23-34 s). |
| essai21b (`--speed 30 --ahead-speed 18 --turn-gas 60`) | 8.2-8.9 s: right bend, entered from the left edge (edge 1-2 cm to the left); full right with the boost (speed 47-60 %) and the edge nudge +8-10 points to the right, while the line beyond the target already turns left (far bend −0.14 to −0.22 /cm). 8.9-9.2 s: the wheel unwinds 87 → 41. 9.3-10.2 s: the line crosses the image at ~60° (the car points ~60° to the right of the road): full left at 60 % (0x99), line 3-8 cm to the left, `tight` median 1.66, max 3.1; lost 10.23 s, off the sheet. |

**Common cause.** In all four the last decision is right (full lock towards the line) but the car cannot turn tight
enough: the U-turns of the S ask 1.4-1.9 times the car's tightest curvature (median over the failure window), because
(1) at 0x93 the front wheels scrub and the circle is ~15-25 % wider than at 0x9A (measured circles), and (2) the car
enters the second bend of the S late or on the outside: the 12 cm pure-pursuit target stays on the near part of the
line 0.3-0.6 s after the far part has turned the other way (essai19 17.3-17.8 s, essai21b 8.6-9.2 s, essai15
flicker). Not the cause: the wrong line (the replayed paths follow the dashes in all four windows; vision_notes.md checked 15 and 17), latency alone, or the
approach speed (the first corner is passed at 0x93 in 15, 19 and 21b). One real bug: the search side flip (essai17).

**Why `--ahead-speed 18` did not bite (21b).** The speed target is `max(cap × factor, floor)` with `floor = min_speed
(20) + (turn_min_speed − 20) × |wheel − 50| / 50`, capped by `--speed` (30). With the wheel turned the floor is 25-30,
so 18 is never reached (203 frames with a curve ahead and no boost: speed 20-30, median 26). Going lower is useless
anyway: 20 % = 0x91 does not move the car on the floor, 22-25 % = 0x92 barely.

**Tried (opt-in code kept, tested, OFF everywhere).**
- `s_anticipation` (0.5): when the path beyond the target bends the other way than the pure-pursuit request, add
  that share of the far bend to the request. Replay: the wheel crosses 50 ~0.1 s (21b) and ~0.2 s (19) earlier; no
  speed boost in 21b 8.57-8.9 s with `s_no_boost`. But in essai15 it adds flicker (the far bend comes and goes with the
  detected path length).
- `s_no_boost`: no turn boost while the full lock is against the bend ahead.
- Simulator (below): both are neutral to slightly worse, so they stay off.

**Kept in `REAL_CAR_CONTROL`: `side_after_jump=True`.** Frames ignored as a jump end the run of "line seen", so one
frame accepted after a hold cannot change the search side (it needs `search_reset_s` = 0.2 s of line). Replay: only
essai17 changes (195 frames, all from 9.53 s on: the search turns left, towards the line); 15, 19 and 21b: 0 frames
differ. Off in the default pilot (the simulator default is unchanged).

**Simulator check.** Scratch `outputs/s_bend/bench2.py`: track1 and road1, seeds 1-5, 120 s, speed cap 30, dead zone
5, the real camera pitch (−2.3°, the car sees ~20-25 cm, as in the races), and a "scrub" car model built from the
2026-12-11 measurements (ESTIMATES): byte = `speed_to_byte(s, 0xA0)`; 250 ms delay; full-lock radius 12 cm at 0x9A,
+15 % per 4 bytes less (13.8 cm at 0x96, 15.6 cm at 0x93); speed ~0.55× at full lock (0x96 ≈ 12 cm/s, 0x9A ≈
19 cm/s, as the filmed circles); steering dead zone 15 %. With it the profile without boost fails in the S (as the
real races): track1 0/5, stuck at checkpoint 7-8 of 12.

| Variant (profile + ...) | track1: clean laps, lap, departures | road1 |
|---|---|---|
| nothing (= essai15/19) | 0/5, 38 departures (S, checkpoint 7-8) | 0/5, 13 departures |
| `--turn-gas 60` (= essai21b) | 0/5 clean (one departure per seed, lap completed) | 5/5, 34.0 s |
| `--turn-gas 65` (0x9A) | **5/5, 25.2 s, 0** | 5/5, 32.8 s |
| `--turn-gas 65` + `side_after_jump` | **5/5, 25.2 s, 0** | 5/5, 32.8 s |
| `--turn-gas 65` + `s_anticipation` 0.5 + side fix | 4/5, 24.5 s, 1 | — |
| `--turn-gas 65` + `s_anticipation` + `s_no_boost` + side fix | 4/5, 24.5 s, 1 | — |
| `--turn-gas 60` + `s_anticipation` + `s_no_boost` + side fix | 0/5 clean, 7 departures | — |
| `--turn-gas 70` (0x9B) + side fix | **5/5, 23.9 s, 0** | 5/5, 31.2 s |

**How sure is this? The margin is thin.** Same bench, track1, two other car models:

| Car model | no boost | `--turn-gas 60` | `--turn-gas 65` | `--turn-gas 70` | 75 |
|---|---|---|---|---|---|
| better: 12 cm at 0x96 (the 2026-12-10 quarter circles), 10.5 cm at 0x9A, dead zone 20 % | 0/5 (1 departure/seed) | 5/5, 25.8 s | 5/5, 24.8 s | 5/5, 23.9 s | — |
| above: 12 cm at 0x9A, dead zone 15 % | 0/5 | 0/5 (1/seed) | 5/5, 25.2 s | 5/5, 23.9 s | — |
| worse: 13 cm at 0x9A, dead zone 22 % | — | — | 0/5 (47 departures) | 0/5, 4/5 laps (22 departures) | 0/5 (42) |

On the worse car no steering change tried saves the S (`--turn-gas 70` + side fix + ...): `s_anticipation` 0.5:
0/5, 33 departures; + `s_no_boost`: 0/5, 33; `lookahead_cm` 9: 0/5 (5/5 laps, 31 departures); `lookahead_cm` 15: 0/5, 45.
The real essai21b (0x99) failed, so the real car is at best like the middle model. `--turn-gas 70` (0x9B) is the best
value in all three models.

**Conclusion.** A complete slow lap needs no new steering logic: it needs the throttle at full lock that turns the
car at least as tight as the phone app (0x9A-0x9B; Ron drives the lap by hand at about 0x9A), with the slow cap (0x93) kept on
the straights and the approach. That is config only (`--turn-gas 70`, i.e. 0x9B; 65 = 0x9A as a fallback; already in the launcher). The only code change
kept is the search-side fix. If the car still fails the S at 0x9B, the next lever is the car (tighter steering,
e.g. a trim of the servo end points: WORLD / hardware) or the line (a wider S), not the pilot: in the worse model no
tried pilot change helps.

Commands (Windows: `.venv\Scripts\python ...`):
```
.venv/bin/python outputs/car_test/race.py --real-profile --throttle-max 0xA0 --speed 30 --turn-gas 70 --frame-timeout 3 --dead-zone 5 --max-frames 1560 --name essai23
.venv/bin/python outputs/car_test/race.py --real-profile --throttle-max 0xA0 --speed 30 --turn-gas 65 --frame-timeout 3 --dead-zone 5 --max-frames 1560 --name essai24
``` Not track-specific: the boost depends only on the wheel command, the fix only on the
line-seen timing.

## essai23 analysis, 2026-12-12

Race: `--real-profile --throttle-max 0xA0 --speed 30 --turn-gas 70 --frame-timeout 3 --dead-zone 5` (0x93 on
straights, 0x9B near full lock), track1. Sources: the CSV, the FPV video replayed through the pilot (scratch
`outputs/s_bend/replay.py`; the replay matches the CSV within ±2 points on 89 % of the frames), and an overhead
phone video of the same run (car tracked by its blue LEDs, scratch `outputs/essai23/`). **Clock:** phone time ≈
race time + 3.45 s (±0.2 s; the car LEDs light up at phone 3.7 s). The phone started *before* the race clock.

**Timeline** (race time = CSV time; positions from the overhead video):

| Race time | Where (overhead) | Pilot (replay) |
|---|---|---|
| 0.1-3.2 | right side, going up, between the dashes and the outer line | FOLLOW, wheel 40-53, speed 21-29 |
| 3.2-4.3 | corner 1 (top right) | corner seen at 22-33 cm; full left from 3.76 with the boost (70); the path asks 1.1-3.9 × the car's tightest curvature (`tight`): the corner is sharper than the car |
| 4.36-4.59 | corner 1 exit, the car reaches the **outer** line of the top straight | line lost (dashes out of view on the left); search full left, 54 → 30 % |
| 4.62-5.4 | crosses the top straight towards the **inner** line, pointing down-left | FOLLOW: line 10 cm to the left → full left + boost to 4.85, still left (4-18) until 5.3: overshoot |
| 5.4-6.2 | inner half of the top straight, straightens to heading west | FOLLOW, right 55-91 (boost 0.3-0.5, speed 40-48 at 5.69-5.88). The yellow line "bends right" in the image only because the car points ~25° left of the road; the dashes are the right ones (top straight) |
| 6.05-6.82 | corner 2 (top left) | corner seen at 15-19 cm; wheel 49 → 23 by 6.42, full left + boost 6.48-6.82: late, the car was pointing outwards after the right correction |
| 6.85-7.96 | out of corner 2 on the **outer (faint grey) line** of the left side, heading south | line lost (dashes out of view on the left). SEARCH full left at **30 % = 0x93 (no boost while searching)**: the overhead video gives a ~17-18 cm circle (filmed at 0x9A: ~12 cm). 6.85-7.42 edge follow along the faint outer line (also full left) |
| **7.98-8.9** | the faint outer line turns east (first, left bend of the S) right in front of the car; the car **crosses it into the off-road pocket** inside the S (≈ 8.3-8.5) | **edge follow on a far edge**: the only edge seen is 20-30 cm ahead, across the pocket (the edge of the S's return leg). Following it 6.5 cm "on the car's side" **unwinds the full-left search** to wheel 12-41 for 0.9 s |
| 8.9-9.2 | in the pocket | edge follow full right (75-98) |
| 9.21-9.7 | rejoins the road on the S's return leg (≈ 9.7): **the right U-turn of the S is skipped** | FOLLOW the dashes of the return leg, seen across the pocket |
| 9.7-12.4 | down the left side, bottom-left corner | FOLLOW; 11.46-12.38 full left + boost (line 5-7 cm left: the car outside) |
| 12.45-12.78 | bottom straight; the car over-rotates and heads north-east across the dashes | wheel still 10-36 (left) for 0.35 s after the corner |
| 12.81-12.96 | towards the inner line | **line lost although the dashes are in plain view**: motion-blurred while turning, they are too faint for the strict line mask (`min_contrast` / `min_dark_ratio`): 0-1 blob per frame, a chain needs 2. The solid edges are found correctly. Vision, see below |
| 13.0-14.3 | crosses the inner line (≈ 13.2), the infield and the right road heading east; reaches the sheet's right edge ≈ 14.5 | short FOLLOW / SEARCH runs: full right + boost 13.0-13.35 (line 10 cm right), full left + boost 13.78-14.3 (too late) |
| 14.35-20.8 | off the sheet | SEARCH; it turns **right** from 14.46 although the last lines were on the left (below); safety stop at 20.8 (8 s of search since 12.8), FOLLOW again at 21.4 (probably put back by hand), Ctrl+C 22.2 |

**Why the car left the road at the S (race report: "at the second corner").** A chain, all **control**, no wrong line:
1. Corner 1 is sharper than the car (`tight` up to 3.9): the car leaves it on the outer line, the line is lost, and
   pure pursuit (12 cm target, line 10 cm to the side, 0.25 s lag) brings it back with an overshoot to the inner line.
2. The right correction that follows points the car outwards just before corner 2: full left only at 6.48, late, so
   the car comes out of corner 2 on the outer edge of the left side, with the dashes out of view.
3. The search turns full left at the search throttle, 0x93. At full lock the car scrubs: ~17-18 cm circle instead of
   ~12 cm at 0x9B. From the outer edge it cannot make the first (left) bend of the S, whose outer edge is tighter.
4. Decisive frames 7.98-8.9 s: the edge follow takes the only edge in view, 20-30 cm away across the off-road pocket,
   and unwinds the full-left search (wheel 0 → 12-41). The car drives straight over the faint outer line into the
   pocket. The edge follow assumes that the edge belongs to the car's road. That is false for an edge further away
   than one road width.

Not the cause: the detector. The dashes followed before corner 2 are the top straight's (overlay and floor path).
At 6.85 the dashes left the field of view, they were not rejected. The dashes found at 9.21 belong to another part
of the track, but by then the car was already off the road.

**The last corner (14.6 s, search to the right).** It was already too late: the car had left the road at 13.2 s and
reached the sheet edge at about 14.5 s.
- The search side was right because of **one** frame at 13.00 (FOLLOW, raw 100, a 2-dash line 4-6 cm to the right).
- It set the side because the side was 0 just then: the last raw before the loss at 12.81 was 46, i.e. "straight".
- The later left runs could not change it: 13.78-13.98 lasted 0.196 s, just under `search_reset_s` = 0.2 s, and the
  others lasted 1-3 frames.

Two other weak points at the end:
- **Vision:** the motion-blurred dashes were too faint for the line mask (12.81-12.96).
- **Control:** the full lock was held 0.35 s into the bottom straight, so the car over-rotated (12.45-12.78).

These are left for later (see ISSUES of the 2026-12-12 report).

**Earlier failures (15, 17, 19, 21b).**
- Step 3 (search at the slow throttle) is the same physics as their "too wide in the S" cause. That analysis was about
  FOLLOW at 0x93. Here the boost covers FOLLOW, but not the search.
- Step 4 (edge follow on a far edge) does not appear before their departures:
  - 15 and 17 ran without edges;
  - in 19 the edge follow agreed with the search (full left);
  - in 21b it only ran after the car had left the sheet (10.33 s on).
- Replays of 19, 21b and 22 with the fix: the commands change only after their departures (19: from 20.97 s; 21b:
  from 10.23 s; 22: no frame changes).

**Fix (opt-in, real-car profile only; the controller defaults are unchanged).**

| Option | Default | `REAL_CAR_CONTROL` | What it does |
|---|---|---|---|
| `search_boost` | False | True | While SEARCHING at (near) full lock, the turn throttle boost applies as when following (same ramp, `turn_boost_speed`). Without `--turn-gas` it does nothing. |
| `edge_follow_range_cm` | 30 | 13 (= `road_width_cm`) | Edge follow only along an edge with a point within one road width of the car. |

This changes the team's 2026-12-11 choice "no boost while the line is lost" (see "Turn throttle boost"):
- Why it was there: more gas drives the car further from where the line was lost.
- Race 23 shows the other side: at 0x93 the blind full-lock circle is so wide that the car cannot turn back.
- The search still times out after `search_s` (8 s) and stops; RETRY steps stay slow.

The trigger depends only on the wheel command and the edge distance (no track, room or lighting value).

**Replay of essai23** with both options: the commands differ only while SEARCHING:
- 4.36-4.69: speed 70 instead of 30-58;
- 6.85-9.69: full left at 70 %, no unwinding at 7.98-8.9;
- after 13.0 s (car already off the road).

Every FOLLOW frame is unchanged. Open loop: the video does not react, so this shows *where* the decision changes,
not the outcome.

**Simulator** (scratch `outputs/s_bend/bench2.py`, "scrub" car model, track1, cap 30 %, `--turn-gas 70`, dead zone 5,
seeds 1-5, 120 s; cells: clean laps / 5, laps / run, departures (sum), off-road time):

| Car model | before (`--turn-gas 70`) | + `search_boost` | + range 13 | + both (new profile) |
|---|---|---|---|---|
| better (10.5 cm at 0x9A, dead zone 20 %) | 5/5, 1.0, 0, 0 s | 5/5, 0 | — | 5/5, 1.0, 0, 0 s |
| middle (12 cm, dead zone 15 %) | 5/5, 1.0, 0, 0 s | 5/5, 0 | 5/5, 0 | 5/5, 1.0, 0, 0 s |
| worse (13 cm, dead zone 22 %) | 0/5, 0.8, **22**, 104 s | 0/5, 1.0, **5**, 3 s | 0/5, 0.8, 19, 85 s | 0/5, 1.0, **5**, 3 s |
| worse, `--turn-gas 65` | 0/5, 1.0, 12, 21 s | — | — | 0/5, 1.0, 12, 21 s |
| road1, middle | 5/5, 31.2 s, 0 | 5/5, 0 | 5/5, 0 | 5/5, 31.2 s, 0 |
| road1, worse | 1/5, 4 | — | — | 1/5, 4 (identical) |

- In the middle model the line is never lost, so the search is never used and nothing changes (by construction).
- In the worse model, which fails like the real car, `search_boost` turns 22 departures into 5. The range alone helps
  a little (22 → 19). Where the one departure per seed that is left happens was not investigated. At `--turn-gas 65`
  the fix changes nothing in this model (no search at full lock there); 70 with the fix (5) beats 65 (12).
- `python run.py sim --track track1 --car real --pilot real --speed 30`: lap 18.4 s, 0 departures. That pilot has no
  turn boost and no edges, so it is unchanged by construction.

Tests: `tests/pilot/test_essai23.py`. They cover:
- the search boost: off by default, needs the turn boost, full lock only, not when searching straight on, the 8 s
  stop unchanged;
- a far edge is ignored and no longer unwinds the search; a near edge is still followed;
- the profile values.

`test_turn_boost.py::test_no_boost_while_the_line_is_lost` now sets `search_boost=False` explicitly.

**Next race** (same settings as essai23, the fix is in the profile):
```
.venv/bin/python outputs/car_test/race.py --real-profile --throttle-max 0xA0 --speed 30 --turn-gas 70 --frame-timeout 3 --dead-zone 5 --max-frames 1560 --name essai24
```
(Windows: `.venv\Scripts\python outputs\car_test\race.py ...`.) What to watch:
- after corner 2, if the line is lost, the search should keep full left at 0x9B, with no unwinding;
- film it from above again, starting the phone before the race.

## Wide entry on both sides, 2026-12-17: tried, NOT adopted (pink track)

No driving code changed. Trials are local (`outputs/rose_track/`, see its `notes.md`).

- **Simulator.** Provisional pink track, both directions. Local car model fitted on the two overhead videos: full right
  13.5 cm, full left 15.6 cm, 13 cm/s straight, 4 cm/s at full lock, camera 2.5 cm ahead of the rear axle (ASSUMED:
  0, 2, 3 and 4 were compared with the videos, 2 and 3 were closest). The current pilot leaves at the first hairpin both ways, as the real car did.
- **Why `left_wide_cm` hardly acts.** "First 10 cm straight" is counted from the first SEEN dash, so it is often already
  false when the bend comes into view. The dashes show the bend too late for a 4 cm shift.
- **Tried.** (1) Shift on both sides held until a turn-in distance; (2) bend seen earlier on the outer road edge; (3) smoother
  shift and turn-in. Clockwise the car leaves 3-5 cm further round the hairpin in 4 of 8 runs, but still leaves.
- **Result (SIMULATED, near-dash detector, seeds 1-2 and start +-1.5 cm).** Current pilot 0/8 past the first hairpin,
  prototype 0/16, and 4 of those 16 leave at the first bend, which the current pilot passes 8/8.
- **Geometry (CALCULATED, perfect driver, wheels +-1.7 cm ASSUMED).** Best wheel clearance to the line: right hairpins
  +0.1 to +0.3 cm at 12.9 cm, -0.4 to -0.6 at 13.5; left hairpins about -1 at 14 and about -3 at 15.6 (the car's body centre is
  then also outside, by 0.5-0.8 cm). So with the radii measured today the left hairpins cannot be driven on the road.
- **Worth keeping.** On recorded real videos the outer-edge signal gave the right side at the bends checked (open loop).

## Limits

- **The detector decides most failures now.** With the true dashes of the mat given to the same
  controller ("oracle" test, scratch script, not in the repo) the simulated car does a clean lap at
  15, 30, 45 and 60 % (seed 1). With the real detector, the remaining departures are almost all at
  three sharp corners where the detector loses the line or jumps to another one: the top of the
  middle S (x≈50, y≈27 cm on the mat), the top-left corner (x≈38, y≈6) and the bottom of the right
  U (x≈90, y≈77); and after the first left bend, where the parking stripes can win (x≈121, y≈50).
  Next step on the vision side: chain the dashes through 90° corners and reject the parking stripes.
- **Recorded videos are open loop:** the car in the video does not react to our commands, so the
  video numbers only show that the commands are coherent and smooth.
- **D1 on the lecturer's videos:** the human driver stayed left of the dashed line, so pure pursuit
  wants to steer right to bring the car onto it (straight 7:0 → wheel 75, right curves → 94–100);
  the speed is lower because of that (speed falls with the wheel angle).
- **Car values are estimates** (D37): wheelbase, maximum steering angle and top speed are used to turn
  a curvature into a wheel %. Measure them on the car and put them in `ControllerConfig`.
- **Long search:** 8 s at up to 20 % is up to ~1 m driven without seeing the line (in a circle at
  full lock when the line went to one side), and the retry steps never end. That is the price of
  "never stuck" on a small paper track; the web app emergency stop (WORLD) stays the real safety.
- **Search speed on the real car:** `search_speed` is a % of the speed range of the car adapter.
  With `outputs/car_test/race.py` (1 % = 0x8E, 100 % = 0x96) 1-7 % send 0x8E (barely moves) and
  20 % sends 0x8F. The simulator has no dead zone (20 % = 12 cm/s, 1 % ≈ 0.6 cm/s), so a 1 %
  default would make the simulated search useless; 20 % is kept as the default and is already
  one step above the slowest moving value on the car.

## PILOT design choices (zone owner, validated 2026-12-02)

- Line lost: SEARCH towards the line's side instead of "hold the last wheel", automatic restart
  after 0.5 s of stable line instead of "Start again" (`latch_stop=True` remains available). The
  latched emergency stop is WORLD's (see above).
- Wheel rate limit: per second (250 points/s ≈ 10 per frame at 25 fps), not per frame, so that it
  does not depend on the frame rate. The E-stop latch and the 300 ms watchdog belong to WORLD.
- Target point: on the floor, at a distance from the car (pure pursuit, 2026-12-08) instead of in
  image space; the speed formula also uses the path bend and the detection confidence.
- Parameters are a Python dataclass for now; moving them to the parameter file (SRS NFR-05) waits
  for the config format decision.
