# Decisions

Only what both of us agreed on. Short on purpose: it starts small and grows.

- New decision: add it at the end (next free number, one line for the decision, one for why).
- Change or remove a decision only when both of us agree.
- Technical choices inside a zone (PILOT or WORLD) are made by the zone owner, when they get to them, and added here
  only if the other one is affected.

## D1 — The car follows the dashed middle line
The car drives centered on the dashed line in the middle of the road.
Why: one clear feature for both the overlay and the control; the assignment asks for "the middle line".

## D2 — The yellow line
The yellow line on the overlay is the path that follows the detected dashed line.
Why: consistent with D1.

## D3 — "Training" means tuning
Training = tuning a classic controller by hand, one change at a time, scored in the simulator, then checked on real videos and
on the car. No neural network. (Changed 2026-12-28: it said "automatic tuning", which we did not build.)
Why: feasible in two weeks, easy to explain, needs no GPU or dataset.

## D4 — CSV content
One row per original video frame: `time, frame, wheel, speed`. `time` is the real timestamp of the frame.
When a frame was skipped, the command in force is repeated.
Why: the assignment asks for a CSV "at the original video frame rate", and the videos have variable timing.

## D5 — Smartphone web app
Shows the live view with wheel and speed. Has Start, Stop, emergency stop and a max-speed setting. It never steers.
Why: the assignment asks for a simple web app, and also for no human in the loop.

## D6 — "As close as possible" for the simulation
Close in the image (camera, track look) and in the motion (steering and speed response).
Why: that is what the assignment asks for. The side-by-side comparison goes in `docs/world/simulation_review.md`.

## D7 — Newest frame only
The live loop always processes the newest frame and drops older ones.
Why: the lecturer said that what matters is to capture the latest image and decide from it.

## D8 — Real-time target
At least 20 processed frames per second and less than 100 ms from frame to command, on a normal laptop.
Why: gives "real time" a number we can test.

## D22 — Race outputs
Per race: a CSV in `outputs/races/<date>_<name>.csv` (committed to git) and the original and overlay videos
(shared by Drive link, not in git; the only exception is the two small demo videos in `videos/`, asked for by the lecturer, 2026-12-28). PILOT writes the CSV, WORLD records the videos.
Why: the assignment asks for all three; videos are too large for git.
Update 2026-12-24: each race has its own folder `outputs/races/<date>_<name>/` (a repeated name gets `_2`), with
two more files: `_telemetry.csv` (one row per processed frame: pilot state, commands, loop times) and `_meta.json`
(options, git commit, times, end reason). The CSV and JSON files are committed. Earlier races stay where they are.
Why: to see afterwards what the pilot decided and with which settings, and no race overwrites another.

## D27 — Folder layout by zone
`src/common/` (the contract), `src/pilot/`, `src/world/` (the simulator inside `src/world/sim/`). `tests/` and `docs/`
follow the same zones. Each zone owner arranges the inside of their own folders.
Why: so that each of us works in our own zone without conflicts.

## D28 — One entry point
`run.py` starts `sim`, `race`, `dashboard` and `probe`. The overlay on videos and the benchmark tools run with `python -m`.
(Changed 2026-12-28 to match the code.)
Main writer: WORLD.
Why: a simple, same command on macOS and Windows.

## D36 — The assignment statement stays local
It is not committed to the public repository. The shared reference is `docs/requirements.md`.
Why: the statement belongs to the lecturer.

## D37 — Our own OpenCV simulator
The K6 mat is simulated by our own small OpenCV simulator in `src/world/sim/` (Donkey Car and tinycarlo were tried and rejected).
Car values used so far are temporary estimates until measured on the real car: max steering 30 deg, wheelbase 4.5 cm (product photo),
top speed 60 cm/s, camera-to-motor delay 100 ms. Camera values (height 3.3 cm, pitch -0.7 deg, field of view 98.2 deg,
lens K1 0.37) were fitted on the real K6 video.
Why: neither ready-made simulator loads our mat; the car values change as soon as we measure them.
Update 2026-12-10: measured car values now live in `src/world/car.py` and D40 (throttle range 0x8E to 0x96, camera pitch
-2.3 deg for the car pilot). The wheelbase above is still an estimate.
Update 2026-12-12: a second, optional car, `--car real`: turn radius 12 cm, delay 250 ms, steering dead zone 10 points, 12 % speed loss at full lock, slow speed up (0.3 s) and down (0.6 s). Radius and delay are MEASURED by A (2026-12-09/10); the dead zone on the right, the speed loss and the speed lag are ESTIMATE (A's scratch benchmark). The normal car above stays the default.
Update 2026-12-13: `--car real` is now its own model (`measured_car.py`) with A's measurements on A's white sheet (MEASURED, overhead video): full-lock radius 12.9 cm right and 15.6 cm left, a speed table per throttle byte (16.3 to 32.8 cm/s), 20 % speed loss at full lock (45 % at 0x93), 400 ms delay, STOP brakes. Between 0x93 and 0x96, above 0x9B, at 0x8E and on lift-off the values are ESTIMATE. It replaces the 2026-12-12 numbers. `--radius` is gone; `--dead-zone` is the pilot's compensation in the simulator too.
Why: the normal car turns tighter and reacts faster than the real one, so a clean lap with it says little about the real car (D6).

## D38 — What counts as leaving the road (lane departure)
A departure is when half of the car is outside the road. Source: the lecturer (told by B; not in the assignment text).
We check it as: the centre of the car crossed the road edge line. This check is our own choice.
The simulator checks one point, the rear axle (the camera is also drawn there), about half a wheelbase (2.25 cm, ESTIMATE)
behind the car centre. It is exact only after we measure the centre on the real car.
Why: the lecturer gave the definition; the assignment only says "without getting out of the lane".

## D39 — Stop the car with Ctrl+C, pressed once
To stop a probe or a race by hand, press Ctrl+C once; the code then sends STOP 10 times (`send_stop_burst`; Ctrl+C tested
for `probe`, the race uses the same burst in `CarCommandSink.close`). A second Ctrl+C cuts the burst short.
Why: Ctrl+C is built into the system and needs no extra code; Ctrl+S only freezes the terminal while the car keeps driving.

## D40 — The car pilot and the simulator use different camera pitches (for now)
On the real car the pilot uses camera pitch -2.3 deg (`CAR_CAMERA_PITCH_DEG` in `src/world/car.py`). The simulator keeps -0.7 deg.
Why: -2.3 comes from our own car (read from the horizon in the race video, row 382 of 720: indirect, by A), and with it the
car drove 60 s with no exit. -0.7, height 3.3 cm, field of view 98.2 deg and lens K1 0.37 were fitted together on the K6 video,
and every benchmark result uses them. Changing only the pitch would mix two sets, and the car's height and field of view are
not measured yet. After the next car day we refit the whole camera and use one set everywhere (this decision then ends).
Update 2026-12-13: only `--car real` draws and reads the car camera (pitch -2.3 deg, height 3.4 cm, MEASURED by A; the pilot keeps its own 3.3 cm, as on the car). The normal car is unchanged.

## D41 — The car race ends with STOP when the video stops
No new camera frame for 1.0 s (ESTIMATE) in a race = STOP burst, race ends, reason printed. The first frame gets 5 s (ESTIMATE).
Why: without video the car drives blind on its last command. We first chose 0.3 s (largest gap 81 ms in essai5/6), but essai7
stopped after 8.4 s with the car on the road, because the WiFi stream jumped for a moment (MEASURED by A, one run). So 1.0 s
(A's suggestion); the price is up to 1 s of blind driving. The first frame is slower because the RTSP stream is still starting.

## D42 — The simulator loads more than one track, built from a photo
`Track(params, name)` loads `assets/<name>/`; K6 stays the default. `run.py sim` and `race --source sim` choose it with `--track NAME` (any built track is found). `python -m src.world.sim.tools.build_track PHOTO NAME [SHEET_WIDTH_CM]` builds road, checkpoints and start from a photo. Tracks: road1 (lecturer's sheet, road 9.7 cm), road2 (lecturer's, road 17 cm), track1 (A's hand-drawn copy of road1, road 13.8 cm). All sizes are ESTIMATE.
Why: no ruler measurement of the lecturer's tracks exists yet. road1 and track1 use a sheet width of 70 cm (A, from a photo); road2 uses the K6 road width (17 cm). The normal simulator car turns at 7.8 cm radius (30 deg, wheelbase 4.5 cm, ESTIMATE), A measured about 12 cm on the real car (2026-12-10), so a clean lap on a tight track with the normal car is optimistic (see `--car real` in D37).

---
The earlier, longer version (with the proposals that were not agreed) is in git history: commit `30ee9a6`.

## D43 — The race videos are written in the background, at the measured camera rate
`RaceRecorder` writes each video in its own thread, with a queue of 16 frames, and never drops a frame (D4). The car videos use `CAR_STREAM_FPS` = 25.8 (MEASURED: 3 race CSVs of 2026-12-19, 25.7 to 26.2 rows per second); a `--video` file keeps its own rate. At the end of a race `run.py` prints one line: frames processed, skipped and written, loop rate, camera rate, queue peaks, time the loop waited for a full queue.
Why: writing both files took about as long as one camera frame (MEASURED by B on the laptop: about 19 ms each, 38.5 ms between frames), so the loop fell behind and then wrote more repeated frames. The stream reports 30 but the camera sends about 26, so the videos played about 15 % too fast. Two threads need 14-16 ms per frame against 21 ms one after the other (MEASURED by B, noisy 1280x720 frames), so the gain is about 30 %, not half; the summary line shows on car day whether it is enough.

## D44 — `trial` is the default pilot
`run.py` uses the pilot of `src/pilot/trial/` when `--pilot` is not given. The older `LanePilot` stays (`--pilot default` or `real`).
Why: on our own track `trial` drove several laps without the car centre leaving the road, while the older pilot left the road on the current sheet (car, 2026-12-23) and finished no lap on road1 and track1 in the simulator (MEASURED, [benchmark](benchmark.md)). Known risk: on the lecturer's videos it finds the line less often (84.0 % against 96.9 % of frames, MEASURED 2026-12-28).
