# Car day: what to measure on the real car

The first day with the car (2026-12-09). Goal: replace the ESTIMATE numbers in the simulator and the controller with
MEASURED ones, and try one autonomous run. Do the steps in this order. Every value we write down gets "MEASURED (car day, date)".

Tools: `python run.py probe` (raw bytes in hex, e.g. 0x90, then always STOP), the lecturer's my-car-control, a ruler or the K6 mat, a phone camera.
Safety: start every probe with the car lifted (wheels in the air) or on the mat with a hand ready. Ctrl+C also sends STOP: press it once and wait half a second (the STOP burst is 10 × 0.05 s, from the lecturer's code; a second Ctrl+C cuts it short, D39).
The car may have no reliable failsafe: if the link drops it may keep driving (ESTIMATE, web research 2026-12-08). One person always stands ready to catch the car.
"A:" = a field of A's `ControllerConfig` (`src/pilot/controller.py`).

| # | What | How | The number goes to |
|---|---|---|---|
| 1 | Setup | Remote off, car on, the maker's app closed, laptop on the car WiFi | - |
| 2 | Video stream | Does `RTSP_URL` (`src/world/car.py`) open in the lecturer's tool? Note resolution and FPS (`run.py race` reads the FPS from the stream, fallback 25 = ESTIMATE, and prints it at the start. MEASURED by A, 2026-12-09: 26.3 fps with the stream alone, 25.3 in the race loop). If RTSP does not open: try UDP video on port 1234, with the start messages sent to port 23459 (ESTIMATE, web research 2026-12-08), and tell B | `car.py` `RTSP_URL`, `stream_fps`; `params.py` `img_w/img_h`, `control_hz`; A: `nominal_dt` |
| 3 | STOP works | `python run.py probe --throttle 0x80`: the car must not move | - |
| 4 | Lost link | Lifted car: `probe --throttle 0x90 --seconds 10`, switch off the laptop WiFi after 2 s. Do the wheels stop, and after how long? (Today unknown) | safety note for B and A |
| 5 | Throttle | DONE by A on car day 2026-12-09 (MEASURED): smallest byte that moves the car 0x8E, our 100 % = 0x96, `probe` limit 0xC0 (in `car.py`). Still open: cm/s per byte. Method (for the cm/s part): on the mat, each byte from 0x8E up, 2 s: distance with the ruler -> cm/s. History: the old plan (ESTIMATE, web research 2026-12-08) guessed the car starts moving near 0x8B and capped `probe` at 0xA6; the measurement replaced both | `car.py` `THROTTLE_MIN_MOVE/MAX` (the cm/s list = the calibration table `speed_to_byte` names); `params.py` `speed_max_cm_s`; A: `top_speed_cm_s` |
| 6 | Steering | Lifted: `--steer` 0x40, 0x60, 0x80, 0xA0, 0xC0 with `--throttle 0x80`: is 0x40 full left, 0x80 straight, and the steps even? Then on the mat at full left and full right with the slowest throttle: measure the circle radius R; angle = atan(wheelbase / R). If left and right differ, use the smaller one | `car.py` `STEER_LEFT/RIGHT`; `params.py` `max_steer_deg`; A: `max_steer_deg` |
| 7 | Car size | DONE by B with a ruler, 2026-12-19 (MEASURED): wheelbase 4.0 cm, width 3.0 cm, camera 3.5 cm ahead of the rear axle. Still open: where the car centre is, compared with the rear axle (D38) | `params.py` `wheelbase_cm`; A: `wheelbase_cm` (now 6.0 vs 4.5 in params); D38 |
| 8 | Camera | Pitch -2.3 deg is DONE (MEASURED by A, 2026-12-09, from the horizon in the race video, row 382 of 720: indirect, depends on the field of view; `CAR_CAMERA_PITCH_DEG`, used by the car pilot; the simulator keeps -0.7 = K6 fit). Height DONE by B with a ruler, 2026-12-19 (MEASURED): the camera is 1 cm tall, bottom 2.8 cm and top 3.8 cm above the floor, so the middle is 3.3 cm (simulator 3.3 / `--car real` 3.4: agree). Still open: field of view. Photo from the side for the pitch; save one frame with the car on the start strip of the K6 mat, so B can refit the camera (now: FOV 98.2 deg and k1 0.37, MEASURED by fitting on the K6 video, D37) | `params.py` `cam_height_cm`, `cam_pitch_deg`, `cam_fov_deg`, `lens_k1`; A: `camera_center` |
| 9 | Delay | (a) Command: phone video of the screen and the car while `probe --throttle 0x90` starts: ms from the printed start line to the first wheel motion. (b) Camera: the car camera films a phone stopwatch; the stream on the laptop shows the old time; the difference = camera delay | `params.py` `cmd_delay_ms`; A: `latency_s` = (a) + (b) + processing |
| 10 | First autonomous try | First put the step 5 numbers in `car.py`. Then `python run.py race --source car --speed 20` (ESTIMATE: A's `min_speed` is 20 %) on a track (the K6 mat or our own 100x70 cm one). Keep the two videos and the CSV (`outputs/races/`) | `docs/benchmark.md` (real run) |
| 11 | Send the numbers to A | All numbers from 2-9 in one message | A's `ControllerConfig` |

After the day: put the numbers in `params.py`, run `python -m src.world.sim.bench` again, and compare with the
results of 2026-12-08 in [benchmark](../benchmark.md).
