# Fix plan, night of 2026-12-22 (branch `fix/autonomy`), revision 4

Benchmark: `python -m src.world.sim.night_bench` (suites, baseline, evidence and results in
[night_report](night_report.md)); it is not changed tonight. One fix at a time: test first (pytest), then the
benchmark, commit if it is better, revert if not. Reviewed in 3 rounds by an agent; no blocking issue left.

## Keep rule
- **Deciding suites:** `real_track1`, `real_road1`. **Guard suites:** `slow_track1`, `stock_k6`.
- Compare **seed by seed** (same seeds 1..5; the simulator and pilot use frame time, no wall clock). Per suite, in
  this order: clean laps; then checkpoints passed, summed over the 5 seeds, counted only if it moves beyond the
  baseline spread between seeds (real_track1: more than 2; real_road1 and slow_track1: 1 or more; MEASURED,
  baseline.json); then the median first exit, only if it moves by 1.4 s or more (the spread between seeds at
  baseline, MEASURED).
- **Keep** only if at least one deciding suite is better and no suite is worse by that order. **Reject** also if any
  suite's median first exit comes 1.4 s or more earlier while its clean laps do not go up (the run goes on after a
  short departure). `stock_k6` must keep its median lap time within +2 s (ESTIMATE).
- **Detector changes** also need the video guard: line found not lower by more than 1 point overall, no video lower
  by more than 5 points, jumps at most +10 % (baseline 0.038 per frame, MEASURED; the margins are ESTIMATE). A guard,
  not a measure of "good": the videos include the off-road ends of the races.
- A fix that cannot show in the simulator (fix 1) is kept on its own test and a measurement.

## Fixes, in order (evidence: night report, Diagnosis)
1. **Done (126c734):** decoder threads in `src/world/car.py`: send-to-read 503 -> 110 ms on a local live stream
   (MEASURED); on the car it should remove about 0.39 s of the 0.64 s loop (ESTIMATE).
2. **Tried, not kept:** pose prediction at full lock with the turn loss 0.45 (2a), and from the commands sent in the
   last `latency_s` (2b), tests first. The unit test expects about 18 degrees for steady full right at 30 % over
   0.42 s, not 33: the pilot's 17.7 cm/s x (1 - 0.45) = 9.7 cm/s. 2a: no suite better; 2b: road1 leaves 4.45 s
   earlier. Code on the local branch `trial/pose-prediction`. The turn loss is 0.20 from 0x96 up (MEASURED, `measured_car.py`), so 0.45 is right
   only at 0x93.
3. **Tried, not kept:** `near_dash_range_cm` 12 -> 30: real_track1 checkpoints 34 -> 35, inside the spread of 2.
4. **Tried, not kept (screen):** the left-bend wide entry held until the car turns in (the worst failure, road1's
   U-turn, is entered on its inside because the wide entry drops after 0.3 s): road1 then leaves at the top-left
   corner at 9.8-10.0 s; with corner turn-in 20/26 cm it is back at 19.7-21.5 s, no lap.
5. **Done (40ef807, 65d6f98):** `run.py race` prints the decoder threads and warns if not 2; review fixes.

Dropped without a fix (screens, no gain): `latency_s` alone (to set from a car measurement after fix 1), corner
turn-in, racing line, lookahead 10-21, S anticipation, bigger or two-sided wide entry, turn gas 50 (cannot help: the
simulator's radius ignores throttle), steering bytes beyond 0x40 / 0xC0 (no tighter turn on the car, MEASURED by A,
2026-12-14). Not tonight: a throttle-dependent turning radius in the simulator (rough data only, and it would change
the benchmark) and a path planner over the visible road (too big): both are open decisions in the report.

## After the plan (22:50): the worst failure
All numbers here are MEASURED (night report, Diagnosis, Reachability; seed 1; point car, no delay). The radius is not
the hard limit: a search on the simulator road (`src/world/sim/reach.py`) finds a line for the measured car past
track1's S and U-turn (more than 3 cm to the edge) and past road1's U-turn (more than 2 cm). On the pilot's own line
the margin is below 1 cm about 6 s before the exit, and road1 can no longer be saved 4.9 s before it. The pilot sees
20-31 cm ahead. So more tuning of the reacting rules is unlikely to help (none of tonight's screens was kept).
6. **Next, not tonight:** plan the line from a map of the track. `reach.py` tells from which pose a corner can still
   be passed. The source of the map is an open decision in the report. Hint: in both cases the car enters the bend
   before the U about 15 degrees late (about 0.45 s at full lock; ESTIMATE from two cases).
7. **Lead from the last screens (23:35, scratch, MEASURED):** `corner_turn_in_cm` 24 with `near_dash_range_cm` 30
   takes real_track1 from 34 to 41 checkpoints (seed 4 all 12, not clean). It is rejected because road1 leaves 1.6 s
   earlier at the same checkpoint. A trace (seed 1) shows the same place as before, the bottom-left U-turn, only
   reached sooner. Whether the reject rule should count that is open decision 6 in the report.
