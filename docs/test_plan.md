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
- **Test data:** synthetic frames, a few real frames saved with the tests, the simulator, and the fixed sets named in [benchmark](benchmark.md).
- **Entry:** the requirement exists in the SRS. **Exit:** every Must requirement is Passed, or its reason is in "Open Must requirements" (section 3).
- **Accepting a code change** (assignment To Do 8): (1) all pytest tests pass; (2) the simulator benchmark score is not worse than the last recorded score (default pilot: `random_bench`; the rule is in [benchmark](benchmark.md), "Accepting a change"); (3) someone else, a teammate or another AI model, reads the diff.
- **Roles and schedule:** A writes and runs the tests in `tests/pilot/`, B in `tests/world/`; the two of us run the acceptance tests together, before the submission (2026-12-29, 00:00).
- **Tunable values:** thresholds are named values in the config classes. One parameter file (NFR-05) does not exist yet (Gap).
- **Risks:** the simulator is not identical to the car ([simulation review](world/simulation_review.md)) and has no closeness number (B.3). Last full run: 764 passed, 2 skipped (MEASURED, 2026-12-28, Windows, `pytest` in four parts). Two speed tests and two dashboard tests can fail when the laptop is busy; they pass when run again. On macOS only the simulator was tried (A, 2026-12-28), not the car.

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
| TC-09 | FR-09 | System | `python -m src.pilot.overlay_video` over each provided FPV video (it runs the older `LanePilot`) | overlay video, at least `MIN_FPS` | Partly: speed tested on one real frame (`test_real_time_budget_on_real_frame`). Line found on 10 lecturer videos, 9279 frames: 96.9 % with `LanePilot`, 84.0 % with `trial` (MEASURED 2026-12-28, [benchmark](benchmark.md)). In a race the overlay is drawn live with the default pilot (TC-12) |
| TC-10 | FR-10 | Integration | `python run.py sim --speed 30` (default pilot, K6 mat, seed 1) | a full lap, 0 departures | Passed (MEASURED, simulator, 2026-12-28): 28.9 s, 0 departures, 15/15 checkpoints. Older pilot: `--pilot default` 39.45 s, 0 departures (MEASURED 2026-12-13). Written: `test_loop.py` (`test_smoke_the_real_lane_pilot_follows_the_first_straight`), `test_demo.py`, `test_run.py` (also `run.py race --source sim`, the race loop) |
| TC-11 | FR-11 | Acceptance | do a race | original video file saved | Passed (real car, 2026-12-09, essai5: original video saved, [benchmark](benchmark.md)); again on 2026-12-27 after D43: the 12 races of TC-30 have both videos. Written: `test_race.py` (`test_race_writes_original_and_overlay_with_one_frame_per_step`, `test_original_is_the_camera_image_and_overlay_has_the_drawing`), `test_run.py` (`race --source sim`; car path with a video file and a local UDP receiver). Car safety: `test_run.py` (`test_video_dry_run_refuses_the_real_car_ip`), `test_car.py` (`test_sink_rejects_a_throttle_max_outside_the_safe_range`). WORLD records it (D22, R33) |
| TC-12 | FR-12 | Acceptance | do a race | overlay video file saved | Passed (real car, 2026-12-09, essai5: overlay video saved); again on 2026-12-27 after D43: the 12 races of TC-30 have both videos. Written: same tests as TC-11 (`src/world/race.py`, `draw_overlay`); background writing: `test_race.py` (`test_a_failing_writer_does_not_block_the_loop_and_close_raises_after_both_files_are_closed`, `test_a_video_file_that_cannot_be_opened_is_an_error_with_its_path_not_a_silent_success`, `test_a_full_queue_makes_the_loop_wait_and_no_frame_is_lost`, stats and summary tests, `test_close_twice_and_write_after_close_are_safe_and_the_threads_end`); Ctrl+C: `test_run.py` (`test_ctrl_c_in_a_car_race_still_prints_the_summary_without_a_stack_trace`, `test_ctrl_c_in_a_car_race_closes_the_car_sink_again_so_the_car_gets_stop`, `test_ctrl_c_does_not_hide_the_error_that_was_already_on_its_way`). WORLD writes it in `run.py race` (D22, R34) |
| TC-13 | FR-13 | System | run on a video, read the CSV | `time, frame, wheel, speed`, one row per original frame | Passed (real car, 2026-12-09, essai5: CSV recorded live; race `b_tg50_r2` of 2026-12-19: 696 CSV rows and 696 frames in both videos, MEASURED). Written: A's `CsvCommandSink` (`src/pilot/race_csv.py`, `tests/pilot/test_race_csv.py`); in `run.py race` after the car/sim sink (`test_run.py`: CSV written, rows = frames, sink order) |
| TC-14 | FR-14 | Unit | add a debug column | the four required columns stay first | Planned |
| TC-15 | FR-15 | System | change a parameter, rerun the simulator and the real videos | a benchmark score for each run | Passed: the look-ahead change of 2026-12-27 was scored in the simulator, then on the car; the lecturer's videos were scored on 2026-12-28 ([benchmark](benchmark.md)). Written: `test_bench.py`, `test_random_bench.py`; `departures` is tested in `test_loop.py` |
| TC-16 | NFR-01 | Unit, Acceptance | time detection + control + overlay per frame; read the telemetry of a race | at least `MIN_FPS` (20 fps, D8) | Passed on the car with the default pilot: 25 frames per second in five 60 s races (MEASURED 2026-12-27, telemetry CSV; the camera sends about 25.8). Written, older pilot only: `test_real_time_budget_on_real_frame`, `test_lane_pilot_budget` |
| TC-17 | NFR-02 | Acceptance | time from frame arrival in the laptop to command sent, from the telemetry of a race | below `MAX_LATENCY_MS` (100 ms, D8) | Passed with the default pilot: median 11 ms, at most 32 ms in 99 % of the frames, 1 of 7499 frames above 100 ms (107 ms) (MEASURED 2026-12-27, five 60 s races). The whole loop, camera to motion, is longer: 0.21-0.23 s (MEASURED 2026-12-25); it is not part of NFR-02 |
| TC-18 | NFR-03 | System, Acceptance | one loop first in the simulator, then on the car | under `LOOP_MAX_SEC` (60 s, assignment), no lane departure | Passed on our own track: 12.7-14.9 s per lap, the car centre never left the road, no hand on the car (MEASURED from above, 2026-12-27, `look12_back2`, `look12_fwd4`). **Not tried on the lecturer's track with the final code.** Known failures: exits in 2 of the 7 filmed runs, stops on the road, the video stream stopped in 2 of 4 starts on 2026-12-26. Simulator: see TC-10 and TC-29. Departure: [D38](decisions.md) |
| TC-19 | NFR-04 | Acceptance | a race of `RACE_SEC` (60 s, assignment) | number of loops counted; no pass limit, because NFR-04 is a Should | Done: best 4.55 loops in reverse and 4.01 forward in 60 s, on our own track (MEASURED from above, 2026-12-27, [benchmark](benchmark.md)) |
| TC-20 | NFR-05 | Unit | read the parameter file; look for unnamed numbers | every tunable number has a name | Gap: there is no parameter file; `test_params.py` covers only the simulator defaults |
| TC-21 | NFR-06 | Unit | detect on a dark road and on a light road | works with parameters only, no code change | Partly: `test_lane_detector.py` (`test_forced_polarity_and_bad_config`, `test_inverted_real_frame_light_line_on_dark_track`; older pilot), `test_trial_detector.py` (`test_same_dashes_on_other_sheets`; default pilot) |
| TC-22 | NFR-07 | System | compare simulator and real video | reserved | Gap: no measure yet (B.3) |
| TC-23 | NFR-08 | Acceptance | a non-programmer installs and runs from the README, on macOS and Windows | it runs without help | Planned: README Setup and Usage are written; not yet tried by a non-programmer. On macOS A ran the simulator (2026-12-28), not the car |
| TC-24 | FR-16 | Acceptance | open the phone page; press Start, Stop, emergency stop; set maximum speed | live overlay with wheel and speed; the app never steers | Passed in the simulator, in a browser at phone size (2026-12-28; `test_dashboard_phone.py`, `test_dashboard_safety.py`): the page needs a code and the server refuses steering from a phone. Stop is also the emergency stop. On a real iPhone through its hotspot (2026-12-28, macOS, simulator, `--speed 56`): Start works, and locking the phone stops the car. Not tried with the car |
| TC-25 | FR-18 | System | do a race, then the same name again | a new folder each time (`_2`), with the two videos, the race CSV, a telemetry CSV (one row per processed frame) and a meta JSON with the end reason | Passed (2026-12-27, real car: all 12 races of the day have the files, and a repeated name got `_2`). Written: `test_race_log.py` |
| TC-26 | FR-18 | Unit | make the telemetry or meta writing fail | one message; the race goes on | Passed (2026-12-24). Written: `test_race_log.py` |
| TC-27 | FR-03 | Unit | the default detector: bends, a missing dash, borders, spots, other sheet colours | the dashed line is chained; borders and spots are not; calibration after 10 good frames | Written: `test_trial_detector.py` (`test_calibrates_after_10_good_frames`, `test_dark_spots_on_a_blurred_border_are_not_dashes`, `test_same_dashes_on_other_sheets`, `test_chain_follows_a_90_degree_bend`, `test_chain_bridges_one_missing_dash`, `test_tight_u_turn_is_not_left_for_the_road_border`, `test_solid_border_is_not_a_dash`) |
| TC-28 | FR-04, FR-05 | Unit | the default pilot: bends, lost line, restart, speed cap | steers to the side of the bend; MEMORY, RECOVER, STOPPED in that order; speed never above the cap | Written: `test_trial_pilot.py` (`test_left_and_right_bends_steer_to_their_side`, `test_state_order_track_memory_recover_stopped`, `test_speed_never_exceeds_the_cap`), `test_trial_memory.py` |
| TC-29 | FR-15, NFR-03 | System | `python -m src.world.sim.random_bench`, then again with `--track track1`: random cars (delay, camera, trim, speed), both directions | laps and runs that leave the road, not worse than the last row in [benchmark](benchmark.md) | Passed as the first baseline (2026-12-28, results in [benchmark](benchmark.md)). Known weakness: forward on `track1` 5 of 8 cars leave the road. The runner is tested in `test_random_bench.py` |
| TC-30 | FR-11 to FR-13 | Acceptance | do a set of races on the car, filmed from above (assignment To Do 9) | each race folder has the original video, the overlay video and the CSV; laps and exits are counted | Passed on our own track (2026-12-27: 12 races, 7 filmed from above, table in [benchmark](benchmark.md)); not on the lecturer's track |
| TC-31 | NFR-03 | Acceptance | the class demo, recorded (assignment To Do 10) | at least one full loop in under 60 s, no exit, no hand on the car | Partly: a demo race was recorded at home on our own track (2026-12-28, `videos/`): 4 loops in 50.7 s (MEASURED from the video from above). Not done in class |
| TC-32 | FR-17 | Unit, Acceptance | end a race: 60 s, Ctrl+C, an error, no new frame | the car gets STOP 10 times; the end reason is saved | Written: `test_car.py` (`test_sink_close_sends_stop_several_times_then_nothing`, `test_race_sends_stop_when_the_stream_hangs`), `test_race.py` (`test_pilot_error_still_closes_everything_and_keeps_the_video`), `test_race_log.py` (`test_the_meta_file_says_why_a_race_stopped`), `test_run.py` (`test_car_race_lasts_a_fixed_time_of_video_however_many_frames_that_is`, `test_ctrl_c_in_a_car_race_closes_the_car_sink_again_so_the_car_gets_stop`). On the car (2026-12-27): 5 races ended with "60 s are over", 7 with Ctrl+C |
| TC-33 | FR-19 | Unit | dashboard: automatic, manual, silent page, no frames | the car stops when the page or the frames are gone; keys do nothing in automatic mode | Written: `test_dashboard_drive.py`, `test_dashboard_server.py`; not yet tried on the car |

## 3 Traceability

The SRS columns Source and Test are the traceability matrix ([SRS](srs.md) section 3). This table adds the use case.

| Use case | Test cases |
|---|---|
| UC-1 Run a race | TC-01 to TC-08, TC-11 to TC-13, TC-16 to TC-19, TC-25 to TC-28, TC-30 to TC-32 |
| UC-2 Watch and stop from the phone | TC-24 |
| UC-3 Run in the simulator | TC-10, TC-15, TC-22, TC-29 |
| UC-4 Overlay on a recorded video | TC-01, TC-03 to TC-05, TC-07 to TC-09 |
| UC-5 Test with the laptop dashboard | TC-33 |
| No use case (quality of the system) | TC-14, TC-20, TC-21, TC-23 |

**Open Must requirements** (2026-12-28):

| Requirement | Why it is not Passed |
|---|---|
| FR-09, overlay on the FPV videos | works, but the frame rate is tested on single frames, not on whole videos |
| FR-16, phone app | works in the simulator, also from a real iPhone; not tried with the car |
| NFR-03, one loop in under 60 s | Passed on our own track; no run yet on the lecturer's track with the final code |
| NFR-05, parameter file | the values have names in the code; there is no external file |
| NFR-06, changed track look | sheets of other colours are tested on synthetic frames; the line is found less often on the lecturer's K1-K3 videos |
| NFR-07, simulator close to the car | no measure defined (B.3) |
| NFR-08, README for a non-programmer | not tried by a non-programmer; on macOS only the simulator was tried |

Other gaps: TC-14 (a Could requirement) is only planned.
