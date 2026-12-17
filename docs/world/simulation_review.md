# Simulation review (WORLD)

## Choice
Our own small OpenCV simulator, in `src/world/sim/`. It plugs into the frozen contract
(`FrameSource` / `CommandSink`), so the same pilot code runs on the real car and in the simulator (FR-10).

Rejected: Donkey Car and tinycarlo. Both were tried on Windows. Neither can load our K6 mat or the second track,
and both would need a larger adapter than writing the renderer ourselves.

## How it works
- Camera: flat floor, pinhole plus barrel distortion, from the parameters (height, pitch, field of view, K1).
- Car: kinematic bicycle model plus a command delay queue.
- Track: mat image (10 px/cm), road mask, checkpoints along the dashed line, start strip.
- Lap: all checkpoints in order, then back into the start strip. A short loop does not count.
- `drive(sim, pilot)` runs the loop and returns a score (distance, off-road time, departures, checkpoints, full lap).

## Tracks and cars
| `--track` | What it is | Size |
|---|---|---|
| `k6` (default) | the lecturer's K6 mat, 15 checkpoints | 152 x 101 cm (ESTIMATE: product size, not measured by us) |
| `road1`, `road2` | built from photos of the lecturer's sheets | ESTIMATE |
| `track1` | our hand-drawn copy of road1 | ESTIMATE |

A new track is built from a photo with `python -m src.world.sim.tools.build_track` (D42).

| `--car` | What it is |
|---|---|
| `stock` (default) | the first model, mostly guessed values: turns on a 7.8 cm radius (ESTIMATE) |
| `real` | our car as measured (`measured_car.py`, D37) |

## The measured car (`--car real`)
MEASURED from overhead and car videos (teammate A, 2026-12-13) unless marked.

| Value | Number |
|---|---|
| Turn radius at full lock, rear axle | right 12.9 cm, left 15.6 cm |
| Straight speed by throttle byte | 16.3 cm/s (0x93) to 32.8 cm/s (0x9B) |
| Command to first motion | 400 ms |
| Speed lost at full lock | 45 % at low throttle, 20 % at high |
| Camera height, wheelbase | 3.4 cm, 4.0 cm (photo with a bank card, +-10 %) |
| Camera pitch | -2.3 deg (from the horizon in the race video, indirect) |
| Field of view and lens | taken from the K6 camera, not fitted to our car (ESTIMATE) |

## How close to reality
**Image** (K6 video; MEASURED in an early spike, before later detector changes; its scripts are not in git):
- `LaneDetector` finds the line in 97-100 % of simulator frames and 99-100 % of real K6 frames.
- Detected path vs the real dashes: median 0.56 cm (the 90th percentile, 5.4 cm, is an upper bound).
- Sharpness: real median 424 (39 real frames), simulator 314 (inside the real 10th-90th percentile range 133-697).

**Motion** (closed-loop runs on `track1` with `--car real` and the settings of three real races; MEASURED in the
simulator, 2026-12-13, seed 1. Real car: MEASURED by A from the race videos and CSVs):

| Race | Simulator leaves the line | Real car (watched by A) |
|---|---|---|
| essai19 | first touch 5.05 s, in the S bend 15.90 s | leaves in the S bend; line lost at 19.2 s |
| essai21b | first touch 4.10 s, S bend entry 7.00 s | leaves at the S bend entry; line lost at 10.23 s |
| essai23 | first touch 4.00 s, again 6.75-9.20 s | leaves at about 7.5-9.5 s |

Differences: in all three the simulator also touches the line in the first corner, by about 1 cm (MEASURED in the
simulator). The simulator always starts from the same point, but the real car reached its first big turn at different
times (wheel 30 points or more from straight: essai19 at 5.0 s, essai21b at 6.3 s, essai23 at 3.6 s; MEASURED, race
CSVs). Compare the failures from that turn, not from the start. Simulator and car differ by 3.3 s in essai19 (S bend 15.9 s
against 19.2 s, the same bend) and by about 1 s in essai21b once its 2.2 s later first turn is taken out (ESTIMATE).
essai23 is within 1 s (ESTIMATE). So the place is similar and the timing is close, except in essai19 (not exactly the
same event). The first touch of 4-5 s in the simulator is the 1 cm touch in the first corner, not the failure.

## Lap results
MEASURED in the simulator, K6, stock car, default pilot:
- 2026-12-13, seed 1: 57.25 s at 15 % and 39.45 s at 30 %, 0 departures, 15/15 checkpoints.
- 2026-12-08, seeds 1..5: 25/25 clean laps at 15-40 % ([benchmark](../benchmark.md)).

## Known gaps
- No clean lap on `track1` has been verified with the current measured-car model.
- With the wheel at 50 the simulated car drifts on a curvature of 0.12 1/m; the car was MEASURED (by A) at 0.13 to
  0.36 1/m.
- Off-road is checked at one point, the rear axle, not at "half of the car" (D38).
- Carpet texture, lighting changes, glare and camera shake are not simulated.
- One seed proves little; compare several.
- No side-by-side picture of simulator and real video yet (D6), and no number for closeness.
- The lap route and direction on K6 are not confirmed by the lecturer.

## Still open
- The size and colours of the lecturer's track.
- The field of view and lens of our camera.
