# Simulation review (WORLD)

## Choice
Our own small OpenCV simulator of the K6 mat, in `src/world/sim/`. It plugs into the frozen contract
(`FrameSource` / `CommandSink`), so the same pilot code runs on the real car and in the simulator (FR-10).

Rejected: Donkey Car and tinycarlo. Both were tried on Windows. Neither can load our K6 mat or the second track,
and both would need a larger adapter than writing the renderer ourselves.

## How it works
- Camera: flat floor, pinhole plus barrel distortion, from `SimParams` (height, pitch, field of view, K1).
- Car: kinematic bicycle model plus a command delay queue.
- Track: mat image (`assets/mat.jpg`, 10 px/cm), road mask, 15 route checkpoints along the dashed line (16 in a wrong order until 2026-12-08), start strip.
- Lap: all checkpoints in order, then back into the start strip. The short loop does not count.
- `drive(sim, pilot)` runs the loop and returns a score (distance, off-road time, checkpoints, full lap).

## What is measured and what is guessed
| Value | Status |
|---|---|
| Camera height 3.3 cm, pitch -0.7 deg, field of view 98.2 deg, K1 0.37 | Fitted on the real K6 video. The real car measured pitch -2.3 deg (A, 2026-12-09); the car pilot uses it, the simulator keeps -0.7 |
| Max steering 30 deg, top speed 60 cm/s, delay 100 ms | ESTIMATE, not measured on the car |
| Wheelbase 4.5 cm (was 6 cm until 2026-12-08) | ESTIMATE from a product photo of another model (Wltoys 6405, 3.8-5.0 cm), agreed with A. The car is a Telecar FPV 6401 (B, 2026-12-10): check on the car |
| Max steering 45 deg | ESTIMATE, temporary. Used in the lap runs under "Known gaps", not the `SimParams` default (30 deg) |
| Blur, exposure, gamma, noise | Tuned by eye to the real frames |
| Carpet texture, lighting changes | Not simulated |

## How close to reality
All numbers here are MEASURED in the spike runs (private notes, not in git).
- `LaneDetector` finds the line in 97-100% of simulator frames and 99-100% of real K6 frames.
- Detected path vs the real dashes: median 0.56 cm (the 90th percentile, 5.4 cm, is an upper bound).
- Sharpness: real median 424 (39 real frames), simulator 314 (inside the real 10th-90th percentile range 133-697).

## Known gaps
- The lap results below were measured with max steering 45 deg (temporary). With the current `SimParams`
  (30 deg) both controllers (`LanePilot` and Pure Pursuit) leave the road after about 94 cm, so no lap is completed.
  All results are single runs, not averages.
- The closed loop is brittle. A temporary Pure Pursuit controller completed one lap only at 25% speed, and
  only for some noise seeds (a six-run check with seeds 2-4 gave no full lap, with the lossless or the JPEG mat).
  So a single successful run proves little; compare several seeds.
- At 30% speed and above, the first corner fails: one frame reads the red-white curb as the line, then the
  100 ms delay does not leave time to recover.
- Wheelbase is not the cause (MEASURED 2026-12-07, bench seeds 1..5 at 10/15/25%, 30 deg): with 6, 5, 4.5 and 4 cm
  LanePilot passes 2 of 16 checkpoints (median), except 4 cm at 25% (6 of 16). The car spec gives 7.35 cm length, so a
  6 cm wheelbase is likely too long (about 4.5 cm from the product photo, ESTIMATE). Changed to 4.5 cm on 2026-12-08,
  agreed with A, so A tunes the controller on the same simulator.
- The lap route and direction are not confirmed by the lecturer.
- No true centerline ground truth, so detector accuracy is an upper bound.

## What to measure on the car (most important first)
1. Maximum steering angle (largest effect in the sensitivity sweep).
2. Camera height.
3. Wheelbase.
4. Delay from camera to motor.

Then put the values in `SimParams` and re-run the lap check.
