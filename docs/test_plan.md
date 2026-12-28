# Test plan (STP + STD)

Purpose: how we know that each requirement in the [SRS](srs.md) works (assignment To Do 8). Part 1 is the strategy (STP), part 2 lists the test cases (STD). Use cases are in [use cases](use_cases.md), the score of a run is in [benchmark](benchmark.md).

## 1 Strategy (STP)

**Scope.** Every FR and NFR in the SRS. Out of scope: the car's own hardware and firmware.

| Level | What | How |
|---|---|---|
| Unit | detector, controller, overlay, simulator parts | pytest, in `tests/pilot/` and `tests/world/` |
| Integration | pilot + simulator through the [contract](../contract.md) | pytest with `drive()` (`src/world/sim/loop.py`) |
| System | a full lap in the simulator; the provided FPV videos | `run.py`, scored as in [benchmark](benchmark.md) |
| Acceptance | the real car: one loop, a race, the class demo; a non-programmer installs from the README | manual, recorded |

- **Environment:** macOS and Windows laptops. Tests need `numpy` and `opencv-python`. The car comes only after prerequisites (a) and (b).
- **Test data:** synthetic frames, a few real frames saved with the tests, the simulator, and the fixed video set (named in [benchmark](benchmark.md), not yet chosen).
- **Entry:** the requirement exists in the SRS. **Exit:** every Must requirement is Passed, or is a Gap with a reason.
- **Accepting a code change** (assignment To Do 8): (1) all pytest tests pass; (2) the simulator benchmark score is not worse than the last recorded score (for the default pilot: `random_bench`; the rule is in [benchmark](benchmark.md); the metric is proposed, B.4 is open until confirmed, and the real video list is TBD); (3) someone else, a teammate or another AI model, reads the diff.
- **Roles and schedule:** A writes and runs the tests in `tests/pilot/`, B in `tests/world/`; the two of us run the acceptance tests together. Dates are in [SoW](sow.md) section 4 (ESTIMATE).
- **Tunable values:** thresholds are named values in the config classes. One parameter file (NFR-05) does not exist yet (Gap).
- **Risks:** the simulator is not identical to the car ([simulation review](world/simulation_review.md)) and has no closeness number (B.3). Last full run: 716 passed (MEASURED, 2026-12-28, Windows, `pytest` in four parts). Two speed tests and two dashboard tests can fail when the laptop is busy; they pass when run again. macOS not tried.

## 2 Test cases (STD)

Columns: **Verifies** = SRS id; **Status** = *Written* (a pytest test exists; last full run 2026-12-28: all passed), *Passed* (an acceptance or benchmark run met the Expected column), *Partly* (a test covers a part), *Planned*, *Blocked by B.n* (an open item in SRS Appendix B), *Gap* (no test can be defined yet). Test names are in `tests/pilot/` (A) and `tests/world/` (B).

| ID | Verifies | Level | Steps (short) | Expected | Status and where |
|---|---|---|---|---|---|
| TC-01 | FR-01 | Unit | read the first frame from a video file, from the simulator | a frame with image, index and time | Partly: simulator `test_first_frame_is_the_view_from_the_start_pose`; video file not tested |
| TC-02 | FR-02 | Integration | feed frames faster than the pilot works | only the newest frame is processed | Written (car source): `test_car.py` (`test_source_drops_old_frames_and_counts_them_as_skipped`) (D7) |
| TC-03 | FR-03 | Unit | detect the line on synthetic and real frames | line at the right place; lost line reported | Written: `test_lane_detector.py` (`test_synthetic_straight_line_found_at_right_place`, `test_real_frames_line_position`, `test_real_frame_without_dashes_is_lost`) |
| TC-04 | FR-04 | Unit | give the controller lines left, right, straight, sharp curve | wheel 0 to 100, straight = 50, above = right | Written: `test_controller.py` (`test_straight_centred_line_goes_straight`, `test_line_offset_steers_towards_it`, `test_sharp_curve_saturates_but_stays_in_range`, `test_commands_always_in_range_on_random_inputs`) |
| TC-05 | FR-05 | Unit | same inputs, including a lost line and max speed 0 | speed 0 to 100, never negative | Written: `test_controller.py` (`test_commands_always_in_range_on_random_inputs`, `test_lost_line_searches_towards_its_side_slowly`, `test_max_speed_can_change_at_runtime_and_is_clamped`) |
| TC-06 | FR-06 | Integration | run the loop in the simulator without input; close the sink | one command per frame; STOP when the run ends | Written: `test_simulator.py` (`test_each_command_advances_the_frame_index_and_the_clock`, `test_closing_the_sink_sends_stop_and_ends_the_stream`, `test_closing_the_source_first_still_sends_stop`, `test_closing_the_sink_twice_sends_stop_only_once`) |
| TC-07 | FR-07 | Unit | draw the overlay with a path, and with a lost line | yellow line only when found; input image unchanged | Written: `test_overlay_and_pilot.py` (`test_overlay_draws_yellow_path_and_keeps_input`, `test_overlay_lost_line_draws_no_path`) |
| TC-08 | FR-08 | Unit | draw the overlay with wheel 55, speed 60 | text "Wheel: 55%" and "Speed: 60%" on the frame | Partly: only a pixel check that something is drawn top-right (in the TC-07 test); the words are not checked |
| TC-09 | FR-09 | System | run the overlay over each provided FPV video | overlay video, at least `MIN_FPS` | Partly: `test_real_time_budget_on_real_frame` (one real frame); whole videos planned |
| TC-10 | FR-10 | Integration | drive the simulator with `LanePilot` | the car follows the first straight | Default pilot: Passed (MEASURED, simulator, 2026-12-28, seed 1): `python run.py sim --speed 30` drives a full lap, 28.9 s, 0 departures, 15/15. Older pilot, written: `test_loop.py` (`test_smoke_the_real_lane_pilot_follows_the_first_straight`); demo video: `test_demo.py`, `test_run.py`. Passed (MEASURED, simulator, 2026-12-13, seed 1): `python run.py sim --speed 30` drives a full lap, 39.45 s, 0 departures, 15/15; bench 25/25 clean laps at 15-40 % on 2026-12-08 ([benchmark](benchmark.md)) |
| TC-11 | FR-11 | Acceptance | do a race | original video file saved | Passed (real car, 2026-12-09, essai5: original video saved, [benchmark](benchmark.md)); re-check after D43 (background writing, 2026-12-19: only a dry run and 4 races read the new `recorder:` line, none ran to the 60 s end). Written: `test_race.py` (`test_race_writes_original_and_overlay_with_one_frame_per_step`, `test_original_is_the_camera_image_and_overlay_has_the_drawing`), `test_run.py` (`race --source sim`; car path with a video file and a local UDP receiver). Car safety: `test_run.py` (`test_video_dry_run_refuses_the_real_car_ip`), `test_car.py` (`test_sink_rejects_a_throttle_max_outside_the_safe_range`). WORLD records it (D22, R33) |
| TC-12 | FR-12 | Acceptance | do a race | overlay video file saved | Passed (real car, 2026-12-09, essai5: overlay video saved); re-check after D43 (see TC-11). Written: same tests as TC-11 (`src/world/race.py`, `draw_overlay`); background writing: `test_race.py` (`test_a_failing_writer_does_not_block_the_loop_and_close_raises_after_both_files_are_closed`, `test_a_video_file_that_cannot_be_opened_is_an_error_with_its_path_not_a_silent_success`, `test_a_full_queue_makes_the_loop_wait_and_no_frame_is_lost`, stats and summary tests, `test_close_twice_and_write_after_close_are_safe_and_the_threads_end`); Ctrl+C: `test_run.py` (`test_ctrl_c_in_a_car_race_still_prints_the_summary_without_a_stack_trace`, `test_ctrl_c_in_a_car_race_closes_the_car_sink_again_so_the_car_gets_stop`, `test_ctrl_c_does_not_hide_the_error_that_was_already_on_its_way`). WORLD writes it in `run.py race` (D22, R34) |
| TC-13 | FR-13 | System | run on a video, read the CSV | `time, frame, wheel, speed`, one row per original frame | Passed (real car, 2026-12-09, essai5: CSV recorded live; race `b_tg50_r2` of 2026-12-19: 696 CSV rows and 696 frames in both videos, MEASURED). Written: A's `CsvCommandSink` (`src/pilot/race_csv.py`, `tests/pilot/test_race_csv.py`); in `run.py race` after the car/sim sink (`test_run.py`: CSV written, rows = frames, sink order) |
| TC-14 | FR-14 | Unit | add a debug column | the four required columns stay first | Planned |
| TC-15 | FR-15 | System | change a parameter, rerun the simulator and the real videos | a benchmark score for each run | Partly: simulator part runs (`bench.py`, `test_bench.py`; Results 2026-12-08 in [benchmark](benchmark.md)); real videos not yet. Metric proposed in [benchmark](benchmark.md) (B.4 open until confirmed); `departures` is in `RunScore` (counting tested in `test_loop.py`); first run: see Results in [benchmark](benchmark.md). Checkpoints fixed 2026-12-08 (15, dashed-line order; `test_track.py`) |
| TC-16 | NFR-01 | Unit | time detection + control + overlay per frame | at least `MIN_FPS` (20 fps, D8) | Written: `test_real_time_budget_on_real_frame` (mean limit 25 ms), `test_lane_pilot_budget` (median limit 50 ms); to repeat on the race laptop. Evidence from the car: 25.6 CSV rows per second over 27.1 s in race `b_tg50_r2` (MEASURED, 2026-12-19, CSV; the camera sends about 25.8 fps, so the loop keeps up), and the `recorder:` line (loop rate, waiting) |
| TC-17 | NFR-02 | Integration | time from frame arrival to command sent | below `MAX_LATENCY_MS` (100 ms, D8) | Planned: the full path (camera to motor); the per-frame tests of TC-16 cover processing only |
| TC-18 | NFR-03 | System, Acceptance | one loop first in the simulator, then on the car (two runs, one result each) | under `LOOP_MAX_SEC` (60 s, assignment), no lane departure | Default pilot on the car: several laps of 12.2-16.5 s without the car centre leaving the road, on our own hand-drawn track (MEASURED from phone video, 2026-12-25/26, [benchmark](benchmark.md)); not tried on the lecturer's track. Older pilot, simulator, stock car: Passed (MEASURED, 25/25 clean laps at 15-40 % on 2026-12-08). Older pilot, car: essai5 (2026-12-09), about 29 s per lap with no exit (ESTIMATE), on our own track and earlier code; not tried on the lecturer's track. The measured-car model has no verified clean lap ([simulation review](world/simulation_review.md)). Departure: [D38](decisions.md) |
| TC-19 | NFR-04 | Acceptance | a race of `RACE_SEC` (60 s, assignment) | number of loops counted; no pass limit because NFR-04 is a Should (a target of N loops, ESTIMATE, is set after the first race) | Partly: essai5, 60 s, about 2 laps (ESTIMATE, from CSV and video), our own track. The 60 s stop on the car: `test_run.py` (`test_car_race_lasts_60_seconds_of_video_however_many_frames_that_is`), not yet run on the car. Loop counting is open (B.5) |
| TC-20 | NFR-05 | Unit | read the parameter file; look for unnamed numbers | every tunable number has a name | Gap: there is no parameter file; `test_params.py` covers only the simulator defaults |
| TC-21 | NFR-06 | Unit | detect on a dark road and on a light road | works with parameters only, no code change | Partly: `test_lane_detector.py` (`test_forced_polarity_and_bad_config`, `test_inverted_real_frame_light_line_on_dark_track`) |
| TC-22 | NFR-07 | System | compare simulator and real video | reserved | Gap: no measure yet (B.3) |
| TC-23 | NFR-08 | Acceptance | a non-programmer installs and runs from the README, on macOS and Windows | it runs without help | Planned: README Setup and Usage are written; not yet tried by a non-programmer or on macOS |
| TC-24 | FR-16 | Acceptance | open the phone page; press Start, Stop, emergency stop; set maximum speed | live overlay with wheel and speed; the app never steers | Planned. A dashboard for the laptop exists and is tested (`test_dashboard_drive.py`, `test_dashboard_server.py`), but it listens on 127.0.0.1 only and can steer by hand; the phone version is in work |
| TC-25 | D22 | System | do a race, then the same name again | a new folder each time (`_2`), with the two videos, the race CSV, a telemetry CSV (one row per processed frame) and a meta JSON with the end reason | Passed in the simulator and a video dry run (2026-12-24), not yet on the car. Written: `test_race_log.py` |
| TC-26 | D22 | Unit | make the telemetry or meta writing fail | one message; the race goes on | Passed (2026-12-24). Written: `test_race_log.py` |
| TC-27 | FR-03 | Unit | the default detector: bends, a missing dash, borders, spots, other sheet colours | the dashed line is chained; borders and spots are not; calibration after 10 good frames | Written: `test_trial_detector.py` (`test_chain_follows_a_90_degree_bend`, `test_chain_bridges_one_missing_dash`, `test_tight_u_turn_is_not_left_for_the_road_border`, `test_solid_border_is_not_a_dash`) |
| TC-28 | FR-04, FR-05 | Unit | the default pilot: bends, lost line, restart, speed cap | steers to the side of the bend; MEMORY, RECOVER, STOPPED in that order; speed never above the cap | Written: `test_trial_pilot.py` (`test_left_and_right_bends_steer_to_their_side`, `test_state_order_track_memory_recover_stopped`, `test_speed_never_exceeds_the_cap`), `test_trial_memory.py` |
| TC-29 | FR-15, NFR-03 | System | `python -m src.world.sim.random_bench`: random cars (delay, camera, trim, speed), both directions | laps and runs that leave the road, not worse than the last row in [benchmark](benchmark.md) | Run 2026-12-28 (results in [benchmark](benchmark.md)); the runner is tested in `test_random_bench.py` |

## 3 Traceability

The SRS columns Source and Test are the traceability matrix ([SRS](srs.md) section 3). This table adds the use case.

| Use case | Test cases |
|---|---|
| UC-1 Run a race | TC-01 to TC-08, TC-11 to TC-13, TC-16 to TC-19, TC-25 to TC-28 |
| UC-2 Watch and stop from the phone | TC-24 |
| UC-3 Run in the simulator | TC-10, TC-15, TC-22, TC-29 |
| UC-4 Overlay on a recorded video | TC-01, TC-03 to TC-05, TC-07 to TC-09 |
| No use case (quality of the system) | TC-14, TC-20, TC-21, TC-23 |

Gaps today: TC-20 (no parameter file), TC-22 (no measure), and every test marked Blocked or Planned. This list grows or shrinks as tests are written; update the Status column when a test is added or run.
