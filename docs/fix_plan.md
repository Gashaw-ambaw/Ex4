# Fix plan, night of 2026-12-22 (branch `fix/autonomy`), revision 3

Benchmark: `python -m src.world.sim.night_bench` (suites and baseline in [night_report](night_report.md)); it is not
changed tonight. One fix at a time: test first (pytest), then the benchmark, commit if it is better, revert if not.

## Keep rule
- **Deciding suites:** `real_track1`, `real_road1`. **Guard suites:** `slow_track1`, `stock_k6`.
- Compare **seed by seed** (same seeds 1..5; the simulator and pilot use frame time, no wall clock). Per suite, in
  this order: clean laps; then checkpoints passed, summed over the 5 seeds, counted only if it moves beyond the
  baseline spread between seeds (real_track1: more than 2; real_road1 and slow_track1: 1 or more); then the median
  first exit, only if it moves by 1.4 s or more (the spread measured between seeds at baseline).
- **Keep** only if at least one deciding suite is better and no suite (deciding or guard) is worse by that order.
  **Reject** also if any suite's median first exit comes 1.4 s or more earlier while its clean laps do not go up,
  even with more checkpoints (the run goes on after a short departure). `stock_k6` must also keep its median lap time within +2 s (ESTIMATE).
- **Detector changes** also need the video guard: line found not lower by more than 1 point overall, no video lower
  by more than 5 points, jumps at most +10 % (baseline 0.038 per frame). This is a guard, not a measure of "good":
  it covers the off-road ends of the races too; the on-road check (line found in 98-100 % of frames before the
  departure) exists only for 5 of the 22 videos (diagnosis (a)).
- A fix that cannot show in the simulator (fix 1) is kept on its own test and a measurement, said so in the report.

## What the diagnosis found (evidence in the night report)
- **Delay.** Real loop 0.64 s (9 races). In the simulator 0.64 s gives the real failure: the first LEFT corner at
  4.60 s. About 0.39 s of it came from 12 FFmpeg decoder threads (fixed, fix 1).
- **Turning radius and the approach (deciding suites).** With the measured radii (left 15.6, right 12.9 cm) no
  controller setting tried passed road1, also with zero delay; with the full-left radius at 12.9 cm road1 laps
  (29.65 s); track1 needs a tighter radius and less delay together (diagnosis (b), own oracle runs). But road1's
  failing corner can be driven with a 15.6 cm full-left arc (geometry check): the car arrives there still heading
  south-west from the bend before. The approach from that earlier bend is the next diagnosis target after fix 2.
- **Latency prediction bug.** At full lock the pilot predicts the pose with the straight speed (17.7 cm/s for 30 %),
  but the car does 9.0 cm/s there (45 % turn loss): it predicts 27-33 degrees of turn over 0.42 s where the car turns
  13-16 degrees (diagnosis (b)).
- **Perception** is not the cause of the departures; the far leg of a corner is chained late (diagnosis (a)).

## Fixes, in order
1. **Done:** decoder threads in `src/world/car.py` (send-to-read 503 -> 110 ms, local live stream).
2. **Latency prediction (PILOT, `controller.py` `_from_predicted_pose`).** Predict from the commands sent in the last
   `latency_s` (oldest first), each at `speed_cm_s(speed) x (1 - turn_loss x f^2)` with f = |wheel - 50| / 50 and the
   measured turn loss 0.45 at 0x93 (a new `ControllerConfig` value, 0 = off = today's behaviour; on in
   `REAL_CAR_CONTROL`). Unit test first: steady full right at 30 % over 0.42 s predicts about 18 degrees, not 33
   (30 % = 17.7 cm/s, 9.7 cm/s at full lock). Two switches, benchmarked one at a time: the turn loss first, then the
   command history (alone it changed nothing in a first trial); all four suites, `stock_k6` included.
   Note: the turn loss is 0.20 from 0x96 up (with `--turn-gas`), so one value 0.45 is right only at 0x93.
3. **Tried, not kept (21:50-22:00):** `near_dash_range_cm` 12 -> 30. real_track1 checkpoints 34 -> 35 (within the
   spread of 2), road1 and slow_track1 the same: no deciding suite better. Reverted.

Dropped (tested tonight, no gain, see the report): `latency_s` change alone (to set from a car measurement after
fix 1), corner turn-in, wide entry on both sides, bigger wide entry, racing line, lookahead 10/12. Turn gas 50 gave
no gain too, but it cannot in this simulator (its turning radius ignores throttle): this says nothing about the car.
Steering bytes beyond 0x40 / 0xC0 do not turn tighter on the car (MEASURED by A, status 2026-12-14).
Not tonight: a throttle-dependent turning radius in the simulator. The only data are rough (0x96 circle about 15 %
wider than 0x9A; 17-18 cm at 0x93 against about 12 cm at 0x9A in one overhead video); it would change the benchmark.
It is the main open decision: A's full-lock circles per throttle byte decide it.
After fix 3: diagnose the worst remaining failure again and add to this plan.

## Added after fix 2 (22:05)
Fix 2 (both switches) was not kept (see the report). Worst remaining failure, road1 seed 1, instrumented: before the
left U-turn the wide entry reaches only 1.4 cm and drops to 0 after 0.3 s, because the first 10 cm of the path already
bend (the U follows a right bend with no straight between). The car enters the U on its inside (about 5 cm from the
outer edge it needs) and cannot finish the U at 15.6 cm.
4. **Wide entry held until the car turns in (PILOT, `controller.py` `_cut_corner`).** Keep the left-bend shift while
   the requested wheel does not yet turn left (wheel >= 50), not only while the first 10 cm are straight; once the car
   turns into the bend it follows the line (essai7 lesson kept). Screened first on seeds 1-2; then test first.
   **Screen result (22:13): not kept.** road1 now leaves at 9.8-10.0 s (was 21.2 s) at the top-left corner: held wide
   there, the car's 15.6 cm arc runs off the outer edge. Holding it also for right bends: the same on road1. A wide
   entry only helps together with an earlier turn-in that fits each corner, i.e. a real path planner over the
   visible road; that is too big for tonight and goes to the open decisions.
5. **Not code:** `run.py race` prints the decoder threads in use (car day check of fix 1).
