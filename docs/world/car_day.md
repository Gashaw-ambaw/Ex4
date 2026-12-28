# Car day: what to measure on the real car

Mostly history: the first day with the car was 2026-12-09, and most rows are measured. To drive today use the race command in "Next car day", Races.

Goal of the first day: replace the ESTIMATE numbers in the simulator and the controller with
MEASURED ones, and try one autonomous run. Do the steps in this order. Every value we write down gets "MEASURED (car day, date)".

Tools: `python run.py probe` (raw bytes in hex, e.g. 0x90, then always STOP), the lecturer's my-car-control, a ruler or the K6 mat, a phone camera.
Removed on 2026-12-28, their measurements are done: `stream_latency`, `replay_latency`, `loop_lag`. The commands below that use them run only from the tag `backup-experiment-2026-12-28`.
Safety: start every probe with the car lifted (wheels in the air) or on the mat with a hand ready. Ctrl+C also sends STOP: press it once and wait half a second (the STOP burst is 10 × 0.05 s, from the lecturer's code; a second Ctrl+C cuts it short, D39).
The car may have no reliable failsafe: if the link drops it may keep driving (ESTIMATE, web research 2026-12-08). One person always stands ready to catch the car.
"A:" = a field of A's `ControllerConfig` (`src/pilot/controller.py`).

| # | What | How | The number goes to |
|---|---|---|---|
| 1 | Setup | Remote off, car on, the maker's app closed, laptop on the car WiFi | - |
| 2 | Video stream | Does `RTSP_URL` (`src/world/car.py`) open in the lecturer's tool? Note resolution and FPS (`run.py race` records the car videos at `CAR_STREAM_FPS` = 25.8, MEASURED by B from 3 race CSVs of 2026-12-19, because the stream reports 30; the last line of a race prints the camera rate it saw. A `--video` file keeps its own rate, fallback 25 = ESTIMATE. MEASURED by A, 2026-12-09: 26.3 fps with the stream alone, 25.3 in the race loop). If RTSP does not open: try UDP video on port 1234, with the start messages sent to port 23459 (ESTIMATE, web research 2026-12-08), and tell B. Stream delay with the FFmpeg options `rtsp_transport;tcp|fflags;nobuffer|flags;low_delay` set in the shell: no gain (MEASURED by B, 2026-12-19, row 9: median 644 ms with the options against 635 ms without, 11 shots each), so keep the OpenCV default and do not set them. If you still try them: set the variable in the shell before `python run.py`, e.g. PowerShell `$env:OPENCV_FFMPEG_CAPTURE_OPTIONS="..."`, and keep `rtsp_transport;tcp` in it. Setting it from Python is ignored by this OpenCV build (MEASURED by B, 2026-12-19: 5 ways tried, on a local file); a variable set in the shell is read. `run.py race` prints the backend and the options in effect. UDP is not recommended: lost packets smear the picture and the camera may not offer it (ESTIMATE). If the stream does not open, remove the variable and run again | `car.py` `RTSP_URL`, `stream_fps`; `params.py` `img_w/img_h`, `control_hz`; A: `nominal_dt` |
| 3 | STOP works | `python run.py probe --throttle 0x80`: the car must not move | - |
| 4 | Lost link | Lifted car: `probe --throttle 0x90 --seconds 10`, switch off the laptop WiFi after 2 s. Do the wheels stop, and after how long? (Today unknown) | safety note for B and A |
| 5 | Throttle | DONE by A on car day 2026-12-09 (MEASURED): smallest byte that moves the car 0x8E, our 100 % = 0x96, `probe` limit 0xC0 (in `car.py`). Still open: cm/s per byte. Method (for the cm/s part): on the mat, each byte from 0x8E up, 2 s: distance with the ruler -> cm/s. History: the old plan (ESTIMATE, web research 2026-12-08) guessed the car starts moving near 0x8B and capped `probe` at 0xA6; the measurement replaced both | `car.py` `THROTTLE_MIN_MOVE/MAX` (the cm/s list = the calibration table `speed_to_byte` names); `params.py` `speed_max_cm_s`; A: `top_speed_cm_s` |
| 6 | Steering | DONE. Full left is now byte 0x30, no longer 0x40: radius 13.7-13.9 cm against 16.4-16.5 cm (MEASURED from above, 2026-12-24, 2 circles each, throttle 0x98). Full right 0xC0: 12.9 cm (MEASURED by A, 2026-12-13). The old plan: lifted: `--steer` 0x40, 0x60, 0x80, 0xA0, 0xC0 with `--throttle 0x80`: is 0x40 full left, 0x80 straight, and the steps even? Then on the mat at full left and full right with the slowest throttle: measure the circle radius R; angle = atan(wheelbase / R). If left and right differ, use the smaller one | `car.py` `STEER_LEFT/RIGHT`; `params.py` `max_steer_deg`; A: `max_steer_deg` |
| 7 | Car size | DONE by B with a ruler, 2026-12-19 (MEASURED): wheelbase 4.0 cm, width 3.0 cm, camera 3.5 cm ahead of the rear axle. Still open: where the car centre is, compared with the rear axle (D38) | `params.py` `wheelbase_cm`; A: `wheelbase_cm` (now 6.0 vs 4.5 in params); D38 |
| 8 | Camera | Pitch -2.3 deg is DONE (MEASURED by A, 2026-12-09, from the horizon in the race video, row 382 of 720: indirect, depends on the field of view; `CAR_CAMERA_PITCH_DEG`, used by the car pilot; the simulator keeps -0.7 = K6 fit). Height DONE by B with a ruler, 2026-12-19 (MEASURED): the camera is 1 cm tall, bottom 2.8 cm and top 3.8 cm above the floor, so the middle is 3.3 cm (simulator 3.3 / `--car real` 3.4: agree). Still open: field of view. Photo from the side for the pitch; save one frame with the car on the start strip of the K6 mat, so B can refit the camera (now: FOV 98.2 deg and k1 0.37, MEASURED by fitting on the K6 video, D37) | `params.py` `cam_height_cm`, `cam_pitch_deg`, `cam_fov_deg`, `lens_k1`; A: `camera_center` |
| 9 | Delay | (a) Command: phone video of the screen and the car while `probe --throttle 0x90` starts: ms from the printed start line to the first wheel motion. (b) Camera: `python -m src.world.stream_latency --name default` (the car camera films the laptop screen, which shows a live counter next to the newest camera frame; 10 pictures are saved; read the counter inside the camera picture of each shot into the `seen_ms` column of `shots.csv`, then `--report shots.csv` gives the median). Do it once with no FFmpeg options and once with the options of row 2: the difference = what the options save. The result is an upper limit (the screen delay is inside); the rest of A's 400 ms is not the motor alone: it also holds the pilot's processing, the UDP command, the firmware, the servo and the inertia. **Result (MEASURED by B, 2026-12-19, car on the table filming the laptop screen, 11 readable shots of 12, counter read by eye to about 10 ms; source: `outputs/latency/default/shots.csv` and `outputs/latency/lowdelay/shots.csv`, not in git because `outputs/*` is ignored, `python -m src.world.stream_latency --report <file>` gives the medians): median 635 ms (min 617, max 675) with no FFmpeg options; median 644 ms (min 596, max 660) with the row 2 options. The options save nothing (9 ms, inside the 60 ms spread of one run).** The stream delay is about 0.6 s, an upper limit (laptop screen delay, ESTIMATE 16-48 ms, is inside). Open: whether A's 400 ms includes the stream delay or only command to first motion (ask A); if it is only the command, the car sees the road about 1 s late in total (ESTIMATE, 635 + 400 ms, before the pilot's processing). **Simulator, track1, `--car real --pilot real --speed 26` (MEASURED by B, 2026-12-19, one run each, the simulator is deterministic but does not match the car yet): with the pilot's `latency_s` 0.42 the car passes the top-right corner of the picture (the corner where all real runs left) when `--delay-ms` is 420, and leaves it at 4.2-4.65 s when it is 500 to 1000; so the threshold is between 420 and 500 ms. `--delay-ms` is the command delay only (`cmd_delay_ms`, `vehicle.py`; `--car real` default 400 ms) and the simulated camera has no delay, so the real car's total of about 1000 ms (stream 635 MEASURED + command 400, ESTIMATE) matches `--delay-ms` 1000, about twice the threshold (ESTIMATE). With delay 1000, `latency_s` 0.7, 1.0 or 1.2 in the pilot does not help (first exit 4.65-4.70 s). On the real videos (replay, open loop: the car is where the live run put it) a larger `latency_s` moves the first frame with the wheel at 30 or less earlier by 0-4 frames (0-0.16 s at 25.8 fps) at 1.0 and by 4-7 frames (0.16-0.27 s) at 1.1, and sends the pilot to SEARCH in 11-13 of 58 frames at 1.0 and 11-21 at 1.1 (frames 60-117, line seen in 97-100 %). MEASURED by B, 2026-12-19, one run each, on the 3 originals `2026-12-19_b_tg50_s26_r1`, `b_tg50_s26_r2`, `b_tg30_s26_r3` (turn-gas 50, 50, 30): `python -m src.world.replay_latency outputs/races/2026-12-19_<name>_original.mp4 --csv outputs/races/2026-12-19_<name>.csv --turn-gas N` (checked again on `b_tg50_s26_r1`: same numbers; the first run used a temporary script of the same logic). At `latency_s` 0.42 the wheel is at 30 or less at frames 101, 95, 93; the live runs at 100, 94, 99. So the delay cannot be fixed by one number in the pilot; the levers left are in A's files (how far the pilot sees, turning in earlier, `max_wheel_rate`) or a lower delay in the camera itself** | `params.py` `cmd_delay_ms`; A: `latency_s` = (a) + (b) + processing |
| 10 | First autonomous try | First put the step 5 numbers in `car.py`. Then a race on a track; DONE 2026-12-09 with the older pilot. The command of that day (`--speed 20`) is refused today, see "Next car day", Races. Track: the K6 mat or our own 100x70 cm one. Keep the two videos and the CSV (`outputs/races/`) | `docs/benchmark.md` (real run) |
| 11 | Send the numbers to A | All numbers from 2-9 in one message | A's `ControllerConfig` |

After the day: put the numbers in `params.py`, run `python -m src.world.sim.bench` again, and compare with the
results of 2026-12-08 in [benchmark](../benchmark.md).

## Next car day: the 2-thread stream and full lock (written 2026-12-23)

The 2 decoder threads (`car.py` `DECODE_THREADS`, see [benchmark](../benchmark.md) "Night benchmark") are on branch
`experiment` and on `main` after the merge. Fill `seen_ms` as in row 9; record every new number as "MEASURED (car day, date)".

**Before leaving**
- [ ] Batteries full: car, laptop, phone. Take a ruler.
- [ ] `git branch --show-current` prints `experiment` (or `main` after the merge).
- [ ] No `OPENCV_FFMPEG_CAPTURE_OPTIONS` variable set in the shell (row 2).

**Connect and safety**
- [ ] Row 1 (setup), then `python run.py probe --throttle 0x80`: the car must not move.
- [ ] One person is always ready to catch the car (it may not stop when the link drops, ESTIMATE).

**Delay:** DONE. Whole loop with 2 decoder threads: 0.21-0.23 s (MEASURED with `loop_lag`, 2026-12-25; source: `src/world/sim/random_bench.py`).
Before: median 0.64 s (MEASURED 2026-12-22, 9 races of 2026-12-19).

**Races** (on the track)
DONE 2026-12-27 with the default pilot `trial`: 12 races, results in [benchmark](../benchmark.md). To race again:
- [ ] `python run.py race --source car --speed 56 --throttle-max 0xA0 --name d1`, then `d2`, `d3`. Stop it with Ctrl+C, once; without it the car stops after 120 s. Laps count in the first 60 s.
- [ ] The start prints `decoder threads: 2`. If it does not, stop and check the branch.
- [ ] Note each race's last line (camera rate, skipped frames): the decoder's headroom in a full race is not known yet.
- [ ] Only for the older pilot (`--pilot real`): to compare with a 2026-12-19 race, repeat its `--speed` and `--turn-gas`
      (in the file name: `tg50` = turn gas 50, `s26` = speed 26). `trial` does not take `--turn-gas`.
- [ ] Film each race from above; write down where the car leaves. Keep the race folders (`outputs/races/`).

**Full-lock circles** (on the floor, filmed from above). Left is DONE at throttle 0x98 (row 6); the rest is optional.
- [ ] Clear about 50 x 50 cm (ESTIMATE); one person with a hand ready; Ctrl+C once stops. Catch a car that leaves it.
- [ ] `python run.py probe --throttle 0x93 --steer 0x30 --seconds 10` (left), then `--steer 0xC0` (right).
- [ ] The same with `--throttle 0x96` and `0x9A`.
- [ ] Measure the diameter of the circle driven by the middle of the car (radius = half of it); half a circle is
      enough if it does not close. Six numbers: left and right at each of the three throttle bytes.

**Track measurements** (mostly the lecturer's track)
- [ ] Photos straight from above, the whole track in the picture, a ruler lying on it (or the original print file).
- [ ] Road width, dash length, gap between dashes.

**If there is time**
- [ ] In VLC try `rtsp://172.16.11.1/live/ch00_0` (ESTIMATE, a guess: a smaller, faster channel may exist).

**After:** the whole-loop number above is the one for the simulator's total delay and the pilot's `latency_s`. It already holds the
stream delay and the command delay, so do not add A's 400 ms to it (this replaces the "about 1000 ms" sum in row 9).
Use the radii to decide whether the simulator should model a turning radius that depends on the throttle.
