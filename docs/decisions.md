# Decisions — Ex4 "The Amazing Race: Real-time Autonomous Control of RC cars"

Every decision that must be taken before design and coding. Sources: the assignment statement (local only),
`docs/requirements.md` (R1–R44, open questions Q1–Q15) and `CONTRIBUTING.md`.

- **VALIDATED** = decided by the team; do not re-open without both teammates.
- **PROPOSED** = recommendation only; it becomes binding when both teammates mark it VALIDATED.
- **[ASK]** = worth confirming with the lecturer/TA (the proposed default applies until they answer).

Each entry: Question · Options considered · Choice · Justification · Impact · Status.

## Summary for the student

| D# | Decision (one line) | Status |
|---|---|---|
| D1 | The car drives centered on the black dashed middle line | VALIDATED |
| D2 | Yellow overlay line = path following the detected dashed line | VALIDATED |
| D3 | "Training" = automatic parameter tuning of a classic controller (sim, then check on real videos); no neural network | VALIDATED |
| D4 | CSV: one row per original frame, real timestamp, command in force (repeat when a frame was skipped) | VALIDATED |
| D5 | Web app: live view + wheel/speed, Start / Stop / emergency stop, max-speed setting; never steers | VALIDATED |
| D6 | Sim closeness = image (camera, track look, side-by-side) AND motion (steering/speed response) | VALIDATED |
| D7 | Live loop always processes the newest frame, drops stale ones | VALIDATED |
| D8 | Real-time target: >= 20 processed frames/s, < 100 ms frame-to-command, normal laptop | VALIDATED |
| D9 | Everything in the live loop runs offline (no Internet, no cloud, no account) | PROPOSED |
| D10 | Phone joins the car WiFi and opens the web app served by the laptop (fallback: laptop browser) [ASK] | PROPOSED |
| D11 | Stack: Python 3.11+, opencv-python, NumPy, pytest; TOML config via stdlib `tomllib` | PROPOSED |
| D12 | Web app framework: Flask (single HTML page, MJPEG stream, JSON endpoints) | PROPOSED |
| D13 | Region of interest = lower part of the image; line lost -> hold + slow down, then stop | PROPOSED |
| D14 | Line detection by contrast with configurable polarity (`auto` / `dark_on_light` / `light_on_dark`) | PROPOSED |
| D15 | Dashed line told apart from solid borders by tracking (nearest to last position) + border-midpoint fallback | PROPOSED |
| D16 | Wheel 0–100 % (50 straight, 0 full left, 100 full right), speed 0–100 % (no reverse), integers; UDP mapping in WORLD adapter [ASK] | PROPOSED |
| D17 | Controller: PD on a look-ahead point of the line + speed reduced in curves | PROPOSED |
| D18 | Smoothing and safety: rate limit, speed cap, watchdog stop, stop on any error/exit | PROPOSED |
| D19 | Lap + benchmark: sim counts laps automatically at a start/finish line; real track counted by people [ASK] | PROPOSED |
| D20 | Tuning method: seeded random search over 3–4 parameters on several sim tracks, best kept in config | PROPOSED |
| D21 | Prerequisite (a) input: recorded file played at real speed (timestamps, frame drop) + live RTSP via same interface [ASK] | PROPOSED |
| D22 | Race recording: CSV `outputs/races/<date>_<name>.csv` committed (PILOT); original + overlay videos via Drive (WORLD records) | VALIDATED |
| D23 | Overlay style: yellow polyline, "Wheel: NN%" / "Speed: NN%" top-right like the example, small status text | PROPOSED |
| D24 | Simulator: build a KISS Python simulator (top-down track + kinematic bicycle + perspective warp); confirm after TD3 review | PROPOSED |
| D25 | Sim timing: lockstep (fast, reproducible) for tuning/tests, real-time for demo; pilot only sees images | PROPOSED |
| D26 | Concurrency: plain threads (capture, pilot loop, web server, recorder) | PROPOSED |
| D27 | Repository layout: all code under `src/{common,pilot,world}`, sim inside `src/world/sim/`, config in `config/`, keep teammate's doc names | VALIDATED |
| D28 | One entry point `run.py` (main writer WORLD) with sub-commands (overlay, sim, tune, benchmark, race, app) | VALIDATED |
| D29 | Testing basics: pytest, synthetic images + tiny cropped fixtures, sim "1 lap < 60 s" test, timing test | PROPOSED |
| D30 | Error-handling policy: fail-safe (stop the car), fail fast on bad config, log to console + file | PROPOSED |
| D31 | Privacy: no personal data in repo; doc images cropped to the track; recordings only on a Drive link | PROPOSED |
| D32 | Deliverables: Markdown in the repo, Mermaid diagrams, videos via Drive link in README; submission channel [ASK] | PROPOSED |
| D33 | Deadline: team target 2026-12-16, prerequisites ~2026-12-08; official deadline [ASK] | PROPOSED |
| D34 | Demo plan: what is shown live, how it is recorded, fallback if the car fails | PROPOSED |
| D35 | Empty Q&A items 2 and 12: re-check the statement weekly, re-open affected D if they change | PROPOSED |
| D36 | The assignment statement stays local, never in the public repo; shared source = `docs/requirements.md` | VALIDATED |

---

## Validated decisions (recorded as decided)

### D1 — What does the car follow?
- **Question:** Q1 — drive inside one lane (which one?), follow the dashed middle line, or use the whole road?
- **Options considered:** (a) center on the black dashed middle line; (b) stay in the right lane (between dashed line and right border); (c) center of the whole road (midpoint of the two solid borders).
- **Choice:** (a) The car drives centered on the black dashed middle line.
- **Justification:** G2a asks to "compute in real time the middle line"; the dashed line is the most visible, single feature to track (R12). One feature for overlay and control keeps it KISS (R22).
- **Impact:** Vision detects the dashed line (D14, D15); control error = offset to this line (D17); sim "departure" is measured from the outer borders (D19).
- **Status:** VALIDATED

### D2 — What is the yellow line on the overlay?
- **Question:** Q2 — detected dashed line, lane center, or planned trajectory?
- **Options considered:** (a) path that follows the detected dashed line; (b) center of a lane; (c) planned trajectory of the car.
- **Choice:** (a) The yellow line is the path that follows the detected dashed line.
- **Justification:** Consistent with D1; G2a "compute … the middle line and mark it (say in yellow)"; TD6 "lane center" = the line the car centers on.
- **Impact:** Overlay draws the fitted line from the lane estimate (D23); the same estimate feeds the controller.
- **Status:** VALIDATED

### D3 — What is the "training mechanism"?
- **Question:** Q3 — machine learning or parameter tuning?
- **Options considered:** (a) automatic tuning of a classic controller's parameters; (b) imitation learning / neural network; (c) reinforcement learning in the sim.
- **Choice:** (a) Automatic parameter tuning (search over steering gains / speed etc. in the simulator, keep the best by benchmark score, then check on the real videos). No neural-network training.
- **Justification:** TD7 asks for a training mechanism "both in simulation and on real videos"; tuning is feasible in 2 weeks, explainable to non-CS students (G5) and needs no GPU or dataset.
- **Impact:** Tuning script + benchmark (D19, D20); tuned parameters saved in config (D11, D27).
- **Status:** VALIDATED

### D4 — CSV content and timing
- **Question:** Q4 — one row per source frame or resampled; what values?
- **Options considered:** (a) one row per original frame with its real timestamp; (b) resampled at a fixed nominal rate; (c) one row per processed frame only.
- **Choice:** (a) One row per ORIGINAL video frame, columns `time, frame, wheel, speed`; `time` = real timestamp of that frame (variable timing kept); `wheel`/`speed` = command in force at that frame (previous command repeated when the frame was skipped).
- **Justification:** TD9 "CSV … at the original video frame rate"; variable frame timing in the videos (R44).
- **Impact:** Recorder sees every frame even when the pilot drops some (D7, D22).
- **Status:** VALIDATED

### D5 — Role of the smartphone web app
- **Question:** Q5 — what may the app do given "no human in the loop"?
- **Options considered:** (a) monitoring only; (b) monitoring + Start/Stop/emergency stop + max-speed setting; (c) remote control.
- **Choice:** (b) Live view (overlay video + wheel/speed), Start / Stop / emergency stop buttons, max-speed setting before a run. It NEVER steers.
- **Justification:** Req 2 (simple web smartphone app), G4/R7 (no human in the loop: starting/stopping and safety are not driving).
- **Impact:** WORLD web app (D10, D12); safety logic (D18).
- **Status:** VALIDATED

### D6 — Meaning of "as close as possible" for the simulation
- **Question:** Q6 — how is closeness defined?
- **Options considered:** (a) image only; (b) motion only; (c) image AND motion.
- **Choice:** (c) Image (camera height/pitch/FOV, white track with black borders and dashed line, side-by-side comparison with real frames) AND motion (steering and speed response like the real car).
- **Justification:** TD4 "as close as possible to the real video and control nature of the RC mini car"; G2b.
- **Impact:** Simulator design and calibration (D24, D25); side-by-side figure in `docs/simulation_review.md`.
- **Status:** VALIDATED

### D7 — Which frame does the live loop process?
- **Question:** With processing slower than arrival, process every frame (queue) or the newest one?
- **Options considered:** (a) always the newest frame, drop stale ones; (b) process every frame in order (queue grows, latency grows).
- **Choice:** (a) The live loop always processes the NEWEST frame and drops stale ones.
- **Justification:** Lecturer's guidance in class: what matters most is to capture the latest image well and decide from it.
- **Impact:** Frame source exposes "latest frame" (D21, D26); CSV repeats commands on dropped frames (D4).
- **Status:** VALIDATED

### D8 — Real-time target
- **Question:** Q7 — what rate/latency counts as real time?
- **Options considered:** (a) >= 20 processed frames/s and < 100 ms frame-to-command; (b) every source frame (~25 fps) with no budget; (c) no target.
- **Choice:** (a) >= 20 processed frames/s and < 100 ms from frame arrival to command sent, on a normal student laptop.
- **Justification:** G2a "in real time"; source videos ~25 fps (R44); a measurable target is testable (R31).
- **Impact:** Processing resolution and algorithm choices (D14); timing test (D29); fps shown on overlay (D23).
- **Status:** VALIDATED

---

## Proposed decisions

### D9 — Online or offline? (Q8)
- **Question:** Can anything in the live loop use the Internet (cloud API, CDN, model download)?
- **Options considered:** (a) fully offline live loop; (b) cloud services allowed when available; (c) offline loop but web page loads JS/CSS from a CDN.
- **Choice:** (a) Everything used during a run (vision, control, recording, web app incl. its HTML/JS/CSS) runs locally on the laptop with no Internet, no cloud, no account. Internet is only needed once, for `pip install` and to download the FPV videos.
- **Justification:** When the laptop joins the car's WiFi it loses Internet (requirements §4 Traps, Q8, R8); "need-to-work" live demo (R9, R10); no account or cost for non-CS students (R22).
- **Impact:** No CDN links in the web page (inline/vanilla JS); README tells to install everything before joining the car WiFi; a test/checklist item "run with WiFi off".
- **Status:** PROPOSED

### D10 — How the phone reaches the web app (Q8, Q5)
- **Question:** Where does the web app run and how does the phone open it?
- **Options considered:** (a) laptop serves it; phone joins the same car WiFi and opens `http://<laptop-IP>:<port>`; (b) phone hotspot as the common network (but the laptop must stay on the car WiFi for RTSP/UDP); (c) hosted online (impossible offline, D9).
- **Choice:** (a) The web server runs on the laptop, bound to `0.0.0.0` on a fixed port (e.g. 8000); the laptop prints the URL (and a QR code if trivial) at start-up; the phone joins the car WiFi. Fallback: open the same page in the laptop browser (the app stays usable for the demo). In the pre-car phase (recorded video / sim) any common WiFi works.
- **Justification:** D9; R21 (web-based, no native app); R8 (car hosts its own WiFi).
- **Impact:** WORLD web app; README section "open the app on your phone"; firewall note (Windows asks to allow Python on private networks; macOS may ask too). **[ASK]** Does the car access point accept a second client (the phone)? Check on the first day with the car.
- **Status:** PROPOSED

### D11 — Language, libraries, configuration format
- **Question:** Which language/version, libraries and config format?
- **Options considered:** (a) Python 3.11+ with `opencv-python`, `numpy`, `pytest`, config in TOML read by stdlib `tomllib`; (b) same but config in YAML (`pyyaml`); (c) config in JSON (no comments); (d) another language (C++/JS).
- **Choice:** (a) Python 3.11 or newer (3.11/3.12 recommended), `opencv-python` (not headless: desktop windows are used), `numpy`, `flask` (D12), `pytest`. Versions pinned with `>=`/`<` ranges in `requirements.txt`. Configuration in `.toml` files (comments allowed, readable by non-CS students, no extra dependency).
- **Justification:** Lecturer's starting point is Python + OpenCV (R8); cross-platform macOS/Windows with pip only (R39); KISS (R22); no GPU needed (D8).
- **Impact:** `requirements.txt` (SHARED, phase 0); README states "Python 3.11+"; config files in `config/` (D27).
- **Status:** PROPOSED

### D12 — Web app framework
- **Question:** Which framework serves the smartphone app (live MJPEG video + buttons), offline, on both OSes?
- **Options considered:** (a) Flask: one route streams MJPEG (`multipart/x-mixed-replace`), a few JSON routes for Start/Stop/E-stop/max speed, one static HTML page; (b) FastAPI + uvicorn (async, more concepts, extra server dependency); (c) Streamlit (re-runs the script on each click, poor for continuous MJPEG and immediate E-stop; heavy); (d) stdlib `http.server` (no dependency but more hand-written code).
- **Choice:** (a) Flask with its threaded built-in server, one HTML page with plain JavaScript, no build step, no CDN.
- **Justification:** Simplest that streams MJPEG to a phone browser and works offline on both OSes (R21, R22, R39, D9); `<img src="/stream">` works in every mobile browser.
- **Impact:** WORLD task; the app talks to the run controller through a small shared object (state: running/stopped, max speed, latest overlay frame, latest command) defined in the contract (D26, D27).
- **Status:** PROPOSED

### D13 — Region of interest and "line lost" behaviour (Q9)
- **Question:** How do we avoid people/objects in the upper image, and what happens when the dashed line is not found?
- **Options considered:** (a) fixed ROI on the lower part of the image (configurable fraction) + lost-line policy hold → slow → stop; (b) full image with object detection (heavy, out of scope); (c) no ROI, stop immediately on any lost frame (stops too often: dashes have gaps).
- **Choice:** (a) Process only a configurable lower band (default: bottom ~45 % of the image, trapezoid mask if needed). Line lost: for up to ~0.3 s keep the last wheel and reduce speed (e.g. to 50 % of current); beyond ~1.0 s without line, speed = 0 (stopped) and the app shows "LINE LOST". The run resumes automatically if the line is found again within the timeout; after a full stop it needs Start again from the app/laptop.
- **Justification:** Requirements §4 (upper half shows classroom, people's legs; Q9); R4 (stay on the track); R9 (safe live demo). Detection of people is not required by the statement → KISS.
- **Impact:** Vision config `roi_top_fraction`; controller state machine (FOLLOW / LOST_HOLD / STOPPED); tests with frames where the line is masked; overlay shows the ROI and status.
- **Status:** PROPOSED

### D14 — Robustness to a different track look (R6)
- **Question:** Statement pictures show a DARK road with a WHITE dashed line; local videos show a WHITE track with BLACK lines. How does detection cope?
- **Options considered:** (a) fixed threshold for black lines on white; (b) contrast-based detection with a polarity setting `auto | dark_on_light | light_on_dark` (`auto` = compare line pixels to the ROI median brightness); (c) colour segmentation (HSV) per track; (d) edge-based (Canny + Hough) only.
- **Choice:** (b) Grayscale → blur → adaptive/relative threshold against the local background in the ROI, with `polarity` in config (default `auto`, override by hand if `auto` fails on the day), then connected components / contours filtered by size and shape. Processing at reduced resolution (e.g. half of 848x478) if needed for D8.
- **Justification:** G1 "The actual track may change"; requirements §4 Traps (two colour schemes); KISS (one parameter, no ML); D8 budget.
- **Impact:** Vision module + config; tests on synthetic images of both polarities and on real crops; sim must be able to render both looks (D24) to tune for both.
- **Status:** PROPOSED

### D15 — Telling the dashed middle line from the solid borders
- **Question:** The ROI contains two solid borders and a dashed line with gaps; which blobs are "the middle line"?
- **Options considered:** (a) dashes = short blobs whose position is nearest to the last known line position (start: nearest to image center), fitted with a low-order polynomial; fallback: midpoint between the two detected borders when no dash is visible; (b) midpoint of the two borders only (ignores the dashed line, against D1/D2); (c) explicit dash-pattern detection (periodicity) — more complex.
- **Choice:** (a) Tracking-based selection + 2nd-order polynomial fit in image coordinates (x as function of y) + border-midpoint fallback; the estimate carries a `found` flag and a confidence value.
- **Justification:** D1, D2 (follow the dashed line); gaps between dashes would otherwise cause many "lost" frames (D13); KISS.
- **Impact:** `LaneEstimate` in the contract has: points of the fitted line (pixels), `found`, `confidence`, lateral offset and heading at a look-ahead row (D26); unit tests on synthetic frames with gaps.
- **Status:** PROPOSED

### D16 — Wheel and speed scale; mapping to the real car (Q12)
- **Question:** What do the percentages mean, and how do they become UDP values for the real car?
- **Options considered:** (a) wheel 0–100 % with 50 = straight, 0 = full left, 100 = full right; speed 0–100 % of the maximum, no reverse; integer values; mapping to UDP in the WORLD adapter with a calibration file; (b) wheel −100…+100 (signed) displayed as % (contradicts "55 % = a bit right"); (c) raw UDP values everywhere (ties the pilot to one car).
- **Choice:** (a) In the contract `Command(wheel: int 0..100, speed: int 0..100)`, clamped; 50 = straight; > 50 = right (consistent with "55% wheel is a bit right of forward"). Speed 0 = stopped, never negative. The real-car adapter maps them to the car's UDP values using a small calibration file (e.g. `config/car.toml`: wheel trim for "straight", left/right limits, speed min-to-move and max), filled in once the car is received.
- **Justification:** G2a example; TD6/R15 (no reverse); R8 (UDP protocol of the starting point); keeps PILOT independent of the car (R20, R41).
- **Impact:** Contract type (frozen in phase 0); overlay text (D23); CSV values (D22); WORLD calibration procedure on day 1 with the car. **[ASK]** Confirm the scale with the lecturer if the example image is the only reference.
- **Status:** PROPOSED

### D17 — Controller structure
- **Question:** Which classic controller is tuned by D3?
- **Options considered:** (a) PD on the horizontal error of a look-ahead point of the line (+ heading term), speed reduced with curvature/steering; (b) pure P control (oscillates at speed); (c) pure pursuit with a geometric car model (needs camera calibration to metres); (d) Stanley controller (needs world coordinates).
- **Choice:** (a) `wheel = 50 + Kp*e + Kd*de/dt (+ Kh*heading)` where `e` = normalised horizontal offset of the line at a look-ahead row; `speed = max_speed * (1 - Kc*|wheel-50|/50)`, at least a minimum moving speed. Parameters: `Kp, Kd, Kh, lookahead_row, max_speed, Kc` (tuned by D20; `max_speed` also capped by the app, D5).
- **Justification:** R3 (maximise laps: fast on straights, slower in curves); R4; works in pixel space (no calibration needed); explainable to non-CS students (R22).
- **Impact:** PILOT control module; parameters in `config/pilot.toml`; tests with synthetic lane estimates (sign: line to the right → wheel > 50).
- **Status:** PROPOSED

### D18 — Smoothing and safety basics
- **Question:** How are commands smoothed and how is the car kept safe?
- **Options considered:** (a) rate limit on wheel change per frame + speed cap + watchdog + stop on error/exit; (b) moving average only (adds lag, no safety); (c) none.
- **Choice:** (a) Wheel change limited per step (e.g. max 15 points per frame, tunable); speed ramps up gradually at start; max speed cap from the app; emergency stop from the app has top priority and latches (needs Start to resume); the real-car adapter sends speed 0 if it has received no command for > 300 ms (watchdog); speed 0 sent on Ctrl+C, window close, end of video, RTSP loss or any exception (D30).
- **Justification:** R4, R9 (need-to-work live demo); D5 (E-stop); R15 (no reverse: stop = speed 0, never "backward").
- **Impact:** Contract states that `CommandSink.stop()` must always be safe to call; tests for E-stop latch, watchdog and rate limit.
- **Status:** PROPOSED

### D19 — Lap definition, counting and benchmark (Q13, R29, R30)
- **Question:** Where does a lap start/end, who counts it, and what is the benchmark score?
- **Options considered:** (a) sim: automatic count from the car's progress along the track centerline, crossing a start/finish line; real track: counted by people/staff with a stopwatch and the recorded video; (b) vision-based lap counting on the real car (detect the start line; extra work, not required); (c) no automatic counting.
- **Choice:** (a).
  - **Simulation benchmark** (per track, 60 s run): laps completed (main score), departures (any wheel outside the outer borders = departure; a run with a departure scores 0 laps after it / is marked failed), mean and max |lateral offset| to the dashed line, mean lap time. Tracks: at least 3 shapes (oval, S-curves, a mat similar to the statement picture), both driving directions, both colour schemes (D14).
  - **Real-video benchmark** (no ground truth): line detection rate (% frames `found`), processing fps and latency (D8), command smoothness (mean |Δwheel|), and optionally the pixel error against ~10 hand-labelled frames per video.
  - **Real track:** laps counted by people (staff in races, us in tests) from the start/finish line, timed for 60 s; our recorded video is the evidence.
- **Justification:** G1/G3/R3/R5 (laps in 1 min, stay on track); TD7 (benchmark in sim AND on real videos); KISS.
- **Impact:** Sim provides ground-truth progress/offset to the benchmark only (D25); benchmark tool writes a results table to `outputs/` and a summary in `docs/results` (D32). **[ASK]** How are laps counted and where is the start line in the official races? Does crossing the dashed line with part of the car count as "leaving the lane"?
- **Status:** PROPOSED

### D20 — Tuning search method (detail of D3)
- **Question:** How is the parameter search done?
- **Options considered:** (a) random search with a fixed seed, N trials (e.g. 50–200) over 3–4 parameters, each trial scored on several sim tracks; (b) grid search (explodes with the number of parameters); (c) coordinate descent / hill climbing (fast but can get stuck); (d) optimisation library (Optuna; extra dependency).
- **Choice:** (a) Seeded random search (optionally followed by a small local refinement around the best), score = mean D19 sim score over all benchmark tracks, constraint "0 departures". Best parameters written to `config/pilot.toml` (committed) and checked on the real videos with the D19 real-video metrics.
- **Justification:** D3; R6 (several tracks to avoid over-fitting one layout); reproducible; no extra dependency; runs in minutes with lockstep sim (D25).
- **Impact:** `tune` command (D28); results tables in `outputs/` (ignored) + summary in docs.
- **Status:** PROPOSED

### D21 — Input for prerequisite (a) (Q14)
- **Question:** Is a recorded file at its playback speed enough, or is a live RTSP feed expected?
- **Options considered:** (a) recorded file played at real speed (respecting its timestamps, dropping frames when processing is late) AND a live RTSP source later, both behind the same `FrameSource` interface; (b) recorded file processed as fast as possible, frame by frame (not "real time"); (c) live RTSP only (impossible before receiving the car).
- **Choice:** (a). `FrameSource` modes: `realtime` (default, for demos: paced by the video timestamps, newest-frame semantics, D7) and `every_frame` (deterministic, for tests and offline production of deliverables). Live RTSP source implemented by WORLD once the car is received.
- **Justification:** G2a "compute in real time"; D7; D8; R16 (lecturer's videos); R20 (same loop for all sources).
- **Impact:** Contract: `read_latest()` returns frame + index + timestamp; recorder still receives every frame (D4, D22). **[ASK]** Confirm that a recorded file played at real speed is accepted for the prerequisite (a) check.
- **Status:** PROPOSED

### D22 — Race recording files and exact CSV format (TD9, R32–R35)
- **Question:** File names, folder, codecs and CSV formatting?
- **Options considered:** (a) per race: CSV `outputs/races/<YYYYMMDD-HHMMSS>_<name>.csv` (committed, see CONTRIBUTING.md §3) + `original.mp4` and `overlay.mp4` in `outputs/` (ignored, shared via Drive), written with OpenCV `VideoWriter` (`mp4v`) at the nominal source fps; (b) record the raw stream with ffmpeg (keeps exact timing but adds an external tool); (c) one image file per frame (huge).
- **Choice:** (a). Who records: the race video recording (original + overlay video) is WORLD; the CSV and the overlay drawing are PILOT (CONTRIBUTING.md §1). CSV: header `time,frame,wheel,speed`; `time` in seconds from the first frame of the race, 3 decimals (from the video timestamp for files, from a monotonic clock at frame arrival for live); `frame` 0-based index of the original frame; `wheel`, `speed` integers 0–100 (D16). Overlay video has one frame per original frame (overlay of the latest estimate/command when the frame was skipped). The CSV is the authoritative timing (the MP4 is constant-fps, so tiny timing drift is accepted and documented). A small `run.json` stores the parameters used.
- **Justification:** TD9; D4; R42 (videos stay out of git; only the race CSVs in `outputs/races/` are committed); cross-platform without extra tools (R39).
- **Impact:** PILOT CSV logger + overlay, WORLD video recorder; tests on CSV row count = frame count and on repeated commands; Drive link in README (D32).
- **Status:** VALIDATED (2026-12-02, both teammates; aligned with CONTRIBUTING.md)

### D23 — Overlay content and style (R13, R14)
- **Question:** What exactly is drawn?
- **Options considered:** (a) yellow polyline along the detected line + two text lines "Wheel: NN%" / "Speed: NN%" at the top-right like the statement example + small status (fps, LOST/STOPPED, ROI outline); (b) (a) plus a steering gauge/arrow; (c) text only.
- **Choice:** (a), with a simple steering arrow as an optional extra if time allows.
- **Justification:** G2a example image ("Wheel: 55%", "Speed: 60%", yellow line); R13, R14; status text helps the live demo (R9) and debugging.
- **Impact:** One overlay function reused by the desktop window, the web stream (D12) and `overlay.mp4` (D22).
- **Status:** PROPOSED

### D24 — Simulator: build or reuse (R17, R19, R25, R26)
- **Question:** Which simulator do we use?
- **Options considered:** (a) build a KISS Python simulator: track = centerline polyline rendered top-down (white road, black borders, black dashed line; or the dark/white scheme), car = kinematic bicycle model with first-order lag on steering and speed and a latency parameter, FPV image = perspective warp (`cv2.warpPerspective`) of the top-down image for a camera of given height/pitch/FOV, upper part filled with a plain/random background; (b) Donkey Car gym simulator (Unity binaries per OS, ~GB download, its own track look, harder to match our track and camera); (c) heavier simulators (CARLA, Webots, Gazebo: GPU/large installs, overkill); (d) Duckietown gym (Python but old OpenGL dependencies, different look).
- **Choice:** (a) as the working simulator; (b)–(d) described in the review. Camera parameters estimated from the real videos (vanishing point, apparent road width), then measured on the car; motion parameters (max steering angle, lag, speed) adjusted with the real car (D6).
- **Justification:** D6 (we control both image and motion closeness); D9 (offline), R39 (pure Python, no GPU, both OSes); R6 (any track shape and colour scheme); fast lockstep runs for tuning (D20). The formal comparison is the WORLD teammate's deliverable (TD3, `docs/simulation_review.md`): this choice can be confirmed or changed after that review.
- **Impact:** WORLD tasks (sim, review, side-by-side figure); PILOT uses only images from it.
- **Status:** PROPOSED

### D25 — Simulation timing and what the pilot may see
- **Question:** Does the sim run in real time or step by step, and can the pilot use sim ground truth?
- **Options considered:** (a) two modes: lockstep (fixed dt, e.g. 1/25 s, faster than real time, reproducible) for tuning/tests, real-time for demos; pilot receives ONLY images (same interface as videos), ground truth goes only to the benchmark/stand-in; (b) real-time only (slow tuning, non-reproducible); (c) let the pilot read the sim's true lane position (would not transfer to the real car).
- **Choice:** (a), with a configurable simulated latency so lockstep runs still see the delay of the real pipeline.
- **Justification:** R20 (same control loop on sim and real); D3/D20 (many runs); R41 (stand-in for WORLD before the pilot exists may use ground truth, but only as a stand-in).
- **Impact:** Contract: sim implements `FrameSource` + `CommandSink`; a separate `GroundTruth` read only by the benchmark.
- **Status:** PROPOSED

### D26 — Concurrency model and contract conventions
- **Question:** How do capture, pilot, web server and recorder run together; which units are used?
- **Options considered:** (a) plain `threading` threads: a capture thread keeps the newest frame (D7) and hands every frame to the recorder; a main pilot loop; the Flask server thread; (b) `asyncio` (mixes poorly with OpenCV blocking calls); (c) `multiprocessing` (harder on Windows, image copies).
- **Choice:** (a). Conventions: images BGR `uint8` (OpenCV), pixel coordinates with origin top-left, timestamps in seconds (float), wheel/speed ints 0–100 (D16).
- **Justification:** KISS; OpenCV releases the GIL in heavy calls so threads reach D8; same behaviour on macOS and Windows (R39).
- **Impact:** Architect defines the contract in `src/common/` with these conventions (R41).
- **Status:** PROPOSED

### D27 — Repository layout (reconciling the skeleton and CONTRIBUTING.md)
- **Question:** The teammate's skeleton has top-level `sim/`, `src/`, `tests/`, `data/`, `outputs/`; CONTRIBUTING.md uses `src/pilot/`, `src/world/`, `src/common/`. Which layout?
- **Options considered:** (a) all code under `src/` by zone; the simulator lives in `src/world/sim/`; remove the empty top-level `sim/`; (b) keep top-level `sim/` as a WORLD-owned package and add it to the WORLD zone in CONTRIBUTING.md (two import roots); (c) flat layout without zones (merge conflicts).
- **Choice:** (a):
  ```
  run.py                   SHARED, main writer WORLD  single entry point (D28)
  config/                  pilot.toml (PILOT), world.toml + car.toml (WORLD)  — committed
  src/common/              SHARED  contract (frozen after phase 0)
  src/pilot/               PILOT   vision, control, overlay, recorder, tuning, benchmark
  src/world/sim/           WORLD   simulator + track definitions
  src/world/car/           WORLD   real-car adapter (RTSP in, UDP out)
  src/world/app/           WORLD   Flask web app (+ static/index.html)
  src/world/sources/       WORLD   video-file source (or in src/common if both need it: architect decides)
  tests/common|pilot|world/        pytest, tiny fixtures in tests/fixtures/
  docs/  requirements.md, decisions.md, design.md, srs.md, testing.md, results.md  (SHARED, one main writer each)
  docs/world/simulation_review.md   WORLD
  docs/pilot/, docs/world/          zone notes
  data/videos/                      ignored (input FPV videos)
  outputs/                          ignored (videos, tables, logs), EXCEPT outputs/races/*.csv (committed)
  ```
  Keep the teammate's doc names (`srs.md`, `simulation_review.md`, `testing.md`); update CONTRIBUTING.md accordingly. Every package folder gets an `__init__.py`.
- **Justification:** R40/R41 (zones and contract), one import style `src.<zone>`, the existing `sim/` is empty so moving costs nothing. Note `.gitignore` ignores `lib/`, `build/`, `*.log`, `data/*`, `outputs/*`: do not name code folders `lib`/`build`, and do not store committed config in `data/` or `outputs/`.
- **Impact:** Architect applies it in phase 0; needs the teammate's explicit agreement (he created `sim/`).
- **Status:** VALIDATED (2026-12-02, both teammates; applied by the WORLD teammate in commit 59bda25)

### D28 — Command-line interface
- **Question:** How does a non-CS student run things?
- **Options considered:** (a) one `run.py` with sub-commands: `overlay --video ...`, `sim`, `tune`, `benchmark`, `race --source video|sim|car`, `app`; (b) one script per feature (`python -m src.pilot.overlay ...`; more to remember); (c) a GUI launcher (extra work).
- **Choice:** (a), `argparse`, defaults so that `python run.py overlay` works on the first video in `data/videos/`. Sub-command list frozen in phase 0; each sub-command delegates to its zone.
- **Justification:** G5/R22 (KISS and fun); R39 (same command on both OSes, `python` vs `py` only).
- **Impact:** README "Quick start"; `run.py` is SHARED with WORLD as main writer (it connects a frame source, the pilot and a command sink; CONTRIBUTING.md §1, §3).
- **Status:** VALIDATED (2026-12-02, both teammates)

### D29 — Testing basics (R31)
- **Question:** Test tool and minimum test levels?
- **Options considered:** (a) pytest with unit tests on synthetic images, tiny cropped real fixtures (lower ROI only, a few KB PNG), contract tests, sim integration test, timing test; (b) manual testing only; (c) (a) + GitHub Actions on Windows/macOS/Linux.
- **Choice:** (a); (c) GitHub Actions matrix is optional if time allows (cheap way to catch Windows/macOS differences).
- **Justification:** R31 (testing strategy); D8 (timing test: median processing time < 50 ms per frame on the dev laptops); D19 ("controller completes 1 lap < 60 s without departure in the sim" as acceptance test, R5); CONTRIBUTING "never commit with failing tests".
- **Impact:** `docs/testing.md`; fixtures cropped to the track (D31); tests run without videos and without the car.
- **Status:** PROPOSED

### D30 — Error-handling policy
- **Question:** What happens on errors?
- **Options considered:** (a) fail-safe at run time (send stop, show the reason in the app and console, keep the app alive) + fail fast at start-up (bad config, missing video → clear message and exit); (b) crash on any error (car may keep the last command); (c) silently ignore errors.
- **Choice:** (a). RTSP loss → stop the car, try to reconnect for a few seconds, then stay stopped. Logging with Python `logging` to console and `outputs/logs/` (ignored).
- **Justification:** R9 (need-to-work), D18 (safety), R22 (clear messages for non-CS students).
- **Impact:** Contract `CommandSink.stop()`; tests for "exception in pilot → stop sent".
- **Status:** PROPOSED

### D31 — Privacy and personal data
- **Question:** The FPV videos show the classroom (people's legs); demo recordings may show people. What goes where?
- **Options considered:** (a) no personal data in the repo; images in docs/tests cropped to the track region; videos and recordings only via a Drive link (access "anyone with the link"); (b) commit full frames (may show people); (c) blur people automatically (extra work).
- **Choice:** (a). No names, student IDs or e-mails in tracked files or commit messages; the web app has no login and stores nothing beyond the run recordings.
- **Justification:** R42 (team rule), CONTRIBUTING §4.
- **Impact:** README figures chosen with care; fixtures cropped (D29); Drive link in README (D32).
- **Status:** PROPOSED

### D32 — Deliverable formats and submission (Q10)
- **Question:** Format of SRS, review, test strategy, results; where do large videos go; how is the work submitted?
- **Options considered:** (a) Markdown files in the repo, diagrams in Mermaid (rendered by GitHub), recorded videos via a Drive link in the README; (b) PDF documents (harder to keep in sync); (c) a wiki.
- **Choice:** (a): `README.md` (problem + scope, TD1, plus quick start and Drive link), `docs/srs.md` (TD2), `docs/simulation_review.md` (TD3), `docs/testing.md` (TD8), `docs/results.md` (TD11, new), `docs/design.md` (architecture), `docs/decisions.md`, `docs/requirements.md`. A PDF export can be produced at the end if the course asks for it.
- **Justification:** TD1 "all in the README"; R42 (no videos in git); KISS.
- **Impact:** Doc writer and architect use these names. **[ASK]** Submission channel (repo link on Moodle? form?) and whether PDFs are required: to be confirmed by the student with the lecturer/TA.
- **Status:** PROPOSED

### D33 — Deadlines (Q11)
- **Question:** Which dates do we plan against?
- **Options considered:** (a) team target 2026-12-16 for everything, prerequisites (a) and (b) ready ~2026-12-08, official deadline to be confirmed; (b) plan on "before early January" (risky: unconfirmed, and less car time).
- **Choice:** (a).
- **Justification:** R43; R11 (no car before the prerequisites, so they are on the critical path).
- **Impact:** Planning in `docs/design.md` tasks; **[ASK]** official deadline, date of the prerequisite check, dates of the TA-session races and of the class demo.
- **Status:** PROPOSED

### D34 — Demo plan and recording (R10, R18, R36, TD10)
- **Question:** What is shown live and how is it recorded?
- **Options considered:** (a) three short parts: overlay on a recorded video (prerequisite a), the controller driving in the sim (prerequisite b), the real car doing laps with the phone app (Start / E-stop) — recorded by laptop screen capture (macOS Cmd+Shift+5, Windows Win+G, or OBS) plus a phone video of the car on the track, plus the system's own recordings (D22); (b) real car only; (c) pre-recorded video only (does not meet R10).
- **Choice:** (a), with a written demo script and a fallback: if the car or WiFi fails, show the latest recorded race (original, overlay, CSV) and the sim live.
- **Justification:** R9, R10, R18, R36; D5.
- **Impact:** `docs/` demo checklist (pre-flight: battery, WiFi, firewall, config polarity D14, max speed); roles of the two students during the demo.
- **Status:** PROPOSED

### D35 — Empty Q&A items 2 and 12 (Q15)
- **Question:** The statement's Q&A has empty items 2 and 12; more answers may appear.
- **Options considered:** (a) re-check the statement/course page weekly and before each milestone; re-open only the affected decisions; (b) ignore.
- **Choice:** (a).
- **Justification:** Requirements §4 Traps (Q&A may be updated); R9.
- **Impact:** Item in the conductor's routine; any change is recorded here as a new decision or an update.
- **Status:** PROPOSED

---

## Questions worth asking the lecturer/TA

1. D10 — Can the phone join the car's WiFi together with the laptop (second client on the car access point)?
2. D16 — Is the wheel scale 0–100 % with 50 = straight, 0 = full left, 100 = full right? What are the UDP value ranges of the car?
3. D19 — How are laps counted in the official races, where is the start/finish line, and what exactly counts as "leaving the lane" when following the dashed line (D1)?
4. D21 — Is a recorded FPV file played at real speed accepted for the prerequisite (a) check?
5. D32 — Submission channel and required formats (Markdown in the repo enough? PDF needed?).
6. D33 — Official deadline; dates of the prerequisite check, TA-session races and class demo; which track (white with black lines, or the dark mat of the statement pictures) will be used.

### D36 — Assignment statement in the repository
- **Question:** Should the lecturer's statement (PDF or a Markdown copy) be committed so both teammates read the same source?
- **Options considered:** (a) keep it local on each computer; the shared source is `docs/requirements.md`, which quotes every requirement line; (b) commit a copy (`docs/assignment.md`); (c) commit it only if the lecturer allows it.
- **Choice:** (a). If the lecturer explicitly allows it, (c) can be reconsidered.
- **Justification:** the repository is public and the statement belongs to the lecturer (R42 spirit: nothing that is not ours to publish); `docs/requirements.md` already gives both teammates the same reference.
- **Impact:** `local/` and the PDF stay ignored/excluded; CONTRIBUTING.md §5.
- **Status:** VALIDATED (2026-12-02, both teammates)
