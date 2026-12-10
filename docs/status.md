# Status

## What this file is
A short "where are we" page for both of us and for our AI assistants. `git log` already shows what changed;
this file adds what git cannot: where we stand, who is on what, and what comes next.
Read it first when you start a session. A = PILOT, B = WORLD (see [CONTRIBUTING](../CONTRIBUTING.md)).

## How to update
- Update it when you finish a task, or after a few pushes. Not only at the end of the day.
- Edit only your own rows (A = PILOT, B = WORLD). To change a shared row, tell the other one first.
- One line per item: date, who, what. Keep the file short (about 40 lines): when Done grows, delete the oldest
  lines (git history keeps them).
- Not here: agreed decisions go to [decisions](decisions.md); questions for the lecturer go to
  [SRS](srs.md) Appendix B.

## Done
| Date | Who | What |
|---|---|---|
| 2026-12-02 | A | Lane detection and overlay prototype (prerequisite a); lane-following controller and `LanePilot` in `src/pilot/` |
| 2026-12-02 | B | SRS written and pushed (`docs/srs.md`: 16 FR, 8 NFR, open items in Appendix B) |
| 2026-12-02 | B | Simulator review started (To-Do 3): tried Donkey and tinycarlo on Windows. Neither matches our two tracks; not written up yet |
| 2026-12-03 | B | Chose our own OpenCV simulator (K6 mat only). Throwaway spike: camera calibrated on the K6 video; `LaneDetector` finds the line in 97-100% of simulator frames (99-100% on real K6). Not in the repo yet |
| 2026-12-03 | B | Closed loop: `LanePilot` leaves the road at the first right corner at every speed (2-40%); wheel saturates, simulated steering limit unknown. A Pure Pursuit test (temporary, `LaneDetector` unchanged) drove the whole track in the simulator |
| 2026-12-04 | B | Spike: Pure Pursuit laps the track at 25% speed (57 s) but fails at 30% and above; detector path is a median 0.56 cm from the real dashes. Sweep: the maximum steering angle and the camera height decide success most (30-35 degrees or 2.3 cm height fail both controllers); one frame that sees the red-white curb as a line is what breaks 30%+ |
| 2026-12-05 | B | Simulator moved to `src/world/sim/` (params, vehicle, renderer, track, lap, loop, `FrameSource`/`CommandSink` through the contract) with 39 new tests; `docs/world/simulation_review.md` written. Lap = whole snake, then the start strip. Pure Pursuit full lap depends on the noise seed (not on the mat format), so one run proves little. `numpy` and `opencv-python` are in requirements.txt |
| 2026-12-05 | B | Fixed D1/NFR-06 wording (no line colour); CONTRIBUTING writer table. Added `contract.md` and `AI_USAGE.md` at the repo root. Wrote `sow.md`, `use_cases.md`, `sdd.md` (reviewed by doc-reviewer); `benchmark.md` is a skeleton |
| 2026-12-06 | B | Wrote `docs/test_plan.md` (strategy + TC-01..TC-24, reviewed by doc-reviewer) in place of the empty `testing.md`; links updated in README, CONTRIBUTING, sow, srs. pytest first ran later the same day (see the next rows) |
| 2026-12-06 | B | Wrote `docs/benchmark.md` (reviewed by doc-reviewer). Proposed metric: clean lap (full lap, 0 departures, under 60 s), departures, time off the road, progress; fixed seeds 1..5 (ESTIMATE). B.4 stays open until confirmed. TC-15 is now Planned |
| 2026-12-06 | B | First real pytest run after `pip install -r requirements.txt`: 94 passed. Added `departures` to `RunScore` (test first; +1 on each road to off-road change via `Track.on_road`; B.1 still open): 95 passed |
| 2026-12-06 | B | Fixed the STOP-order bug in `simulator.py` (test first): the sink now sends STOP once, even if the source was closed first. 97 passed. The matching line in `contract.md` (sinks close before the source) still needs A |
| 2026-12-06 | B | Wrote `src/world/sim/bench.py` (+7 tests, 104 passed): runs seeds 1..5 and prints the Results rows. First run (MEASURED): LanePilot at 10, 15 and 25% leaves the road at the first right corner in all 15 runs (0 clean laps, 2 of 16 checkpoints). Departure defined by the lecturer (half of the car outside the road, D38); the simulator checks the rear axle, about 3 cm behind the centre (ESTIMATE) |
| 2026-12-07 | B | `run.py sim` + `src/world/sim/demo.py` (test first, +6 tests, 110 passed): records a demo video (camera with A's overlay + map from above). First run (MEASURED): LanePilot 15% leaves the road at the first right corner (209 frames, 2 of 16 checkpoints). Final demo waits for a controller fix |
| 2026-12-08 | Both | Agreed: WORLD records the original video, `run.py` writes the overlay video (`draw_overlay`), PILOT writes the CSV through a CommandSink in `src/pilot/` (D22). R33/R34 changed to WORLD |
| 2026-12-08 | B | First corner analysed (temporary scripts, A's code unchanged): wheelbase alone does not fix it; in LanePilot the heading term cancels the offset term on the straight, the turn starts late so the line leaves the image, and the detector then takes the red-white curb as the line. Message with two fix options sent to A |
| 2026-12-08 | B | Simulator wheelbase 6 -> 4.5 cm (agreed with A; bench unchanged: 0/5, 2 of 16 checkpoints). Contract: sinks close before the source. `run.py race --source sim/car` records the original and the overlay video (R33/R34); `src/world/car.py` = lecturer's packet, RTSP and UDP, tested without the car. B.4: A agreed, lecturer still open. 135 tests pass |
| 2026-12-08 | B | Checked A's fix (1592c9a): same clean laps as A (15/20/25/30 %: 3/4/1/1 of 5). Checkpoints fixed: 15 points along the dashed line (the old order cut the middle S, so no lap could count). A's CSV sink is in `run.py race` (after the car sink, so STOP comes first). 178 tests pass. White-track simulator waits for a picture + sizes of the board |
| 2026-12-08 | B | Car day ready: `run.py probe` (raw bytes for N s, then always STOP; the 10 STOPs survive a failed send, also in `CarCommandSink.close`) and `docs/world/car_day.md` (11 measurements, doc-reviewer). Code review by a fresh reviewer: 1 important finding fixed. D39: stop by hand with Ctrl+C, once. (b) demo at 30 %, seed 1: full lap 39.15 s, 0 departures, 15/15 (MEASURED, simulator). Bench on A's e672bc1: 25/25 clean laps at 15-40 % (MEASURED, simulator, seeds 1..5) |
| 2026-12-08 | B | Three reviews (code, traceability, doc-reviewer). Code fixed test first: a `--video` dry run never sends to the car IP; `probe` takes hex bytes in a safe range only (throttle 0x80..0xA6, steering 0x40..0xC0); "STOP NOT SENT" warning. Stale docs fixed (test_plan, sdd, D39, srs B.7, benchmark, car_day); Q16 white track; AI_USAGE row. 194 tests pass |
| 2026-12-10 | B | P3.3: the car-day numbers (throttle 0x8E..0x96, `probe` up to 0xC0, camera pitch -2.3; MEASURED by A on 2026-12-09, the pitch indirectly from the horizon in the video) are in the code. `run.py race`: `--throttle-max`, FPS from the stream, one shared camera for detector and controller. Safety: `--video` refuses the car IP, the STOP burst survives errors and a second Ctrl+C, port checked. Two code reviews, 255 tests pass (MEASURED, `pytest -q`, 2026-12-10) |
| 2026-12-10 | B | Docs from A's answers: D40 (car pilot -2.3, simulator -0.7), Q12 (throttle MEASURED), Q16 (our own track, the lecturer's may differ in size), SRS B.6/B.7, SDD, car day, AI_USAGE row. `decisions.md` had one old-encoding byte, so GitHub showed broken dashes: fixed. Traceability check: 4 doc fixes. A random test failure traced to `test_a_frame_renders_fast_enough_for_the_control_loop` (limit 0.3 s, normal 0.18-0.25 s, MEASURED): limit now 1.0 s (ESTIMATE). Another timing test, `test_lane_pilot_budget` (A, 25 ms), failed once under load: reported to A |
| 2026-12-10 | B | Safety on the car (D41): the race ends with STOP when no new frame arrives for 1.0 s (first frame: 5 s; both ESTIMATE). It was 0.3 s first (largest gap 81 ms in essai5/6, MEASURED), but essai7 stopped after 8.4 s on a WiFi jump (MEASURED by A), so 1.0 s. The reason is printed. 7 new tests, 262 pass (MEASURED, `pytest -q`, 2026-12-10) |
| 2026-12-10 | B | Simulator with more than one track (D42): `Track(params, name)`, and `build_track` makes road, checkpoints and start from a photo. road1 and road2 (the lecturer's) and track1 (A's copy of road1) built; all sizes ESTIMATE (sheet 70 cm from A's measurement; road2 has the K6 road width). A's pilot (unchanged, seed 1, 15 % and 20 %): clean laps on road1, road2 and track1 (road1 32.4 s / 24.5 s; track1 27.8 s / 21.1 s; road2 59.7 s / 44.9 s). Not a prediction for the car: the simulator turns at 7.8 cm radius, A measured 14-20 cm. Frame timeout is now 1.0 s (D41). 287 tests pass (MEASURED, `pytest -q`, 2026-12-10) |

## Next
| Who | What |
|---|---|
| Both | Rest of [car_day](world/car_day.md): cm/s per byte, steering radius and dead zone, wheelbase, camera height, delay (then refit the whole camera, end of D40). The real size of the lecturer's track (road width, sheet size): one ruler measurement or a question to the lecturer, then rebuild road1 with `build_track ... SHEET_WIDTH_CM` |
| B | Simulator, next: (1) set the steering limit so the minimum turn radius is 14 cm right and 20 cm left (A), then run again; (2) 5 seeds on road1, road2, track1, then a results section in `benchmark.md`; (3) rewrite Q16 (lecturer's tracks, sizes ESTIMATE); (4) FPS from the real frame times in `run.py` (the stream says 30, the real rate is about 25). |
| B | From the code review, not urgent: car-only options with `--source sim` are ignored silently. Benchmark: median lap time as ranking rule 5 |
| B | Later, from the doc-reviewer: owner column and the staff check of (a)+(b) in `sow.md`; `sdd.md` (video recorder row, overlay as a `run.py` step, "parameter file", note on `loop.py`); UC-2 precondition and a requirement trace table in `use_cases.md`; one home for open questions; contract "VALIDATED" vs "review and freeze" |
| A | (A fills in) |
