# Controller notes (PILOT) — lane estimate → wheel % and speed %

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

`python -m src.pilot.overlay_video` (LanePilot, default) vs. `--pilot placeholder`. "Wheel change"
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

**Measurements** (2026-12-10, car filmed from above on the 70×100 cm sheet, `run.py probe` at throttle 0x93
for 3 s, about ±30 %): full left (0x40) turns on a ~20 cm radius, full right (0xC0) on ~14 cm; 25 % (0x60)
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
| 1 | Measured steering limits | `min_radius_left_cm` (20), `min_radius_right_cm` (14), `tight_slow_from` (0.7) | The wheel is linear in curvature with full lock = 1/radius on each side (pure pursuit asks for a curvature; it is now turned into the wheel the real car needs, clamped at full lock). `tight` = asked curvature (or the path bend ahead, whichever is larger) / the car's tightest curvature on that side; above 0.7 the speed cap goes down towards the turn floor (at 1.0 it is the floor): the car slows before the wheel saturates. |
| 2 | Dead-zone compensation | `dead_zone_left` (10), `dead_zone_right` (10, not measured: same as left), `dead_zone_ramp` (2) | `compensate_dead_zone(wheel, left, right, ramp)`, a pure function applied only to the Command sent: a request `d = wheel − 50` is sent as `50 ± (dead + (50 − dead)·|d|/50)`. 50 stays exactly 50, 0 and 100 are unchanged; under `ramp` points the output ramps from 50 (no left/right chatter around straight). Smoothing, the rate limit and the pose prediction work on the requested wheel. 10 points from the 25 % measurement: if the curvature is linear past the dead zone, 1/55 cm at 25 % and 1/20 cm at full lock give a dead zone of 0.21 × 50 ≈ 11 points. |
| 3 | Turn speed floor | `turn_min_speed` (26 %) | Speed floor while following = `min_speed + (turn_min_speed − min_speed) × lock` (lock = \|wheel − 50\|/50, requested wheel): 20 % straight, 26 % at full lock. Still never above the speed cap (web app). |
| 4 | Racing line | `racing_shift` (**0 = off** in the profile; 0.5 to try), `road_width_cm` (13), `racing_full_radius_cm` (30), `racing_window_cm` (15) | `path_bend` = mean signed curvature of the floor path over up to 15 cm (heading of the first 3 cm vs the last 3 cm). Two bends: *far* = from the target point on, *near* = between the car and the target. The target moves sideways (normal to the path) by `S(near) − S(far)`, `S(k) = racing_shift × road_width/2 × clip(k × 30 cm, −1, 1)`, clipped to ±`racing_shift × road_width/2` (3.25 cm at 0.5 and 13 cm). Approach (only the far bend): towards the **outside** (wide entry). Apex/exit (only the near bend, the rest straight or out of sight): towards the **inside**. Long bend (both): the middle line. The jump check keeps using the middle line, so the shift never looks like a jump. The detector does not measure the road width: the bound comes from `road_width_cm`, not from the image. |

**Speed % → throttle byte** (`speed_to_byte` in `src/world/car.py`: 0 = 0x80, 1-100 % linear from 0x8E to
`--throttle-max`, rounded):

| `--throttle-max` | 20 % | 26 % | 30 % | 40 % | 45 % | 57 % |
|---|---|---|---|---|---|---|
| 0x96 (default) | 0x90 | 0x90 | 0x90 | 0x91 | 0x92 | 0x93 |
| 0xA0 (races 6-9) | 0x91 | **0x93** | 0x93 | 0x95 | 0x96 | 0x98 |

`turn_min_speed` 26 % is 0x93 with 0xA0 (the races of 2026-12-10). With `--throttle-max 0x96` the same byte
needs 57 %: set `turn_min_speed` to 57 then. Smallest % that sends a given byte:
`ceil(1 + 99 × (byte − 0x8E − 0.5) / (max − 0x8E))` (0x93 with 0xA0: 25.75 → 26; with 0x96: 56.7 → 57).

**Simulator benchmark** (2026-12-10, MEASURED in the simulator; scratch scripts, not committed:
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
