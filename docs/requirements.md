# Requirements — Ex4 "The Amazing Race: Real-time Autonomous Control of RC cars"

Source of truth: the assignment statement (2 pages, local only). Quotes below are copied from it verbatim
(including its typos). "G" = Guidelines, "Req" = Requirements, "TD" = To Do, "Q&A" = Q & A section.
Items marked **(team)** are team constraints, not lecturer requirements.

Zones: **PILOT** (vision, control, overlay, recording, benchmark) · **WORLD** (simulator, real-car adapter,
smartphone web app) · **SHARED** (contract `src/common/`, README, top-level docs).

Note on the statement itself (page 1 images checked by the conductor on a rendering of the PDF):
- The overlay example (next to G2a) is an FPV frame of a **dark road mat** (dark grey road, red/white curbs) with a
  **yellow line drawn along the road** and two lines of text at the right: **"Wheel: 55%"** and **"Speed: 60%"**.
- The header pictures show the RC cars with roof cameras, an FPV frame of a dark road with a **white dashed center
  line**, and a top-down view of a **winding racing mat** (dark road, several S-curves, start/finish checkered line).
  These tracks **differ from the white track with black lines of the local videos** (`data/videos/`): concrete
  evidence for G1 "The actual track may change".
- In the Q & A section, items **2** and **12** are present but **empty** (no question, no answer); only Q&A 1 has content.

---

## 1. Requirements

### 1.1 Goal and core function

| ID | Tag | Zone | Requirement | Source |
|---|---|---|---|---|
| R1 | [FUNC] | SHARED | The project delivers an end-to-end autonomous driving framework for a mini RC car. | "Goal: Design an end-to-end system for an autonomous driving framework for a mini RC car." |
| R2 | [FUNC] | PILOT | Given the FPV video feed of the car, a real-time control loop computes the car commands (wheel, speed) from each image. | "Given a video feed from an FPV RC car, design a real-time control loop allowing the RC car to perform as many racing loops as possible in 1 minute" |
| R3 | [PERF] | PILOT | Objective: maximise the number of laps completed in 1 minute. | Problem statement; G3 "your goal is to maximize the number of laps without getting off the track in 1 minute." |
| R4 | [FUNC] | PILOT | The car never leaves the lane / track during a run. | Problem statement "(without getting out of the lane)"; G1 "without getting off the track(stay in the lane)" |
| R5 | [PERF] | PILOT | **Minimum pass criterion:** one full loop of the given track in under 1 minute without leaving the track/lane. | G1 "the minimal requirement in order to pass is to perform a full (single) loop on the given track in under 1 minute, without getting off the track(stay in the lane)." |
| R6 | [NONFUNC] | PILOT | The solution must not depend on one specific track layout: it must cope with a changed track. | G1 "The actual track may change" |
| R7 | [FUNC] | PILOT | Control is fully autonomous: no human input (keyboard, phone, joystick) steers or throttles the car during a run; the computer does all the controlling. | G4 "The RC car control should be done without any “human in the loop” - your computer should be doing all the controlling autonomously" |
| R8 | [DESIGN] | WORLD | The real-car interface builds on (or is compatible with) the lecturer's starting point: Python + OpenCV, car hosts its own WiFi, default IP 172.16.11.1, UDP control port 23458, video `rtsp://172.16.11.1/live/ch00_1`. Its keyboard driving (A/D steer, W forward, S backward, SPACE stop throttle, X full stop) is a reference only and must not be used for driving (R7). | G4 "here is a starting point." (hyperlink to the `my-car-control` repository) |
| R9 | [NONFUNC] | SHARED | "Need-to-work": the solution fully addresses the requirements and can actually be demonstrated live. | Note "This assignment should be addressed as a “need-to-work” challenge: make sure your solution fully addresses the requirements and can actually be demonstrated in a live demo." |
| R10 | [DEMO] | SHARED | The system works in the classroom, shown in a real demo. | Req 1 "It should work in this class, represented in a real demo." |

### 1.2 Prerequisite (a) — real-time overlay (gate to receive the car)

| ID | Tag | Zone | Requirement | Source |
|---|---|---|---|---|
| R11 | [PROCESS] | SHARED | Prerequisites (a) and (b) must be demonstrated to the course staff **before** the team receives an RC car. | G2 "Each group will get an RC mini car for testing, yet in order to get such a car you need to demonstrate the following two preliminary requirements" |
| R12 | [FUNC] | PILOT | Given an FPV video from the car, compute the middle line **in real time**. | G2a "Given a video (FPV from the car), compute in real time the middle line" |
| R13 | [UI] | PILOT | Draw the middle line / lane center on the video (yellow suggested). | G2a "and mark it (say in yellow)"; TD6 "add an overlay showing the lane center" |
| R14 | [UI] | PILOT | Display the required controls on the video: wheel and speed, as percentages, following the example image (e.g. "55% wheel" = a bit right of forward). | G2a "mark the required controls in terms of wheel and speed (see image example - 55% wheel is a bit right of forward)."; TD6 "your required controls: Wheel and Speed" |
| R15 | [FUNC] | PILOT | No reverse: speed is never negative; the overlay and the commands only cover forward speed (and stop). | TD6 "(no reverse needed)" |
| R16 | [FUNC] | PILOT | The overlay works on the provided FPV videos (the lecturer's videos, incl. the additional folder). | G2a "Given a video (FPV from the car)"; TD6 "Given a video from the RC car"; Q&A 1 |

### 1.3 Prerequisite (b) — simulation

| ID | Tag | Zone | Requirement | Source |
|---|---|---|---|---|
| R17 | [FUNC] | WORLD | Find or build a simulation of an FPV car. | G2b "Find (or construct) a related simulation for an FPV car simulation"; TD4 "Find or construct your optimal simulation" |
| R18 | [DEMO] | SHARED | Demonstrate the team's control solution driving in the simulation. | G2b "demonstrate your control solution on the simulation" |
| R19 | [NONFUNC] | WORLD | The simulation is as close as possible to the real FPV video (look) **and** to the control nature of the RC mini car (dynamics). | G2b "make sure the simulation is as close as possible to the physical video (fpv car)."; TD4 "should be as close as possible to the real video and control nature of the RC mini car." |
| R20 | [DESIGN] | SHARED | The same control loop drives the simulated car and (later) the real car / recorded videos. | TD5 "Given a simulation video, design a control loop framework for driving the car in the simulation."; G2b "your control solution" |

### 1.4 App, simplicity

| ID | Tag | Zone | Requirement | Source |
|---|---|---|---|---|
| R21 | [UI] | WORLD | Provide a simple smartphone application, web-based. | Req 2 "KISS - the students should have a simple smartphone app (web-based application)." |
| R22 | [NONFUNC] | SHARED | KISS and fun: the repository is usable by a common (non-CS) student (simple install, simple commands, clear README). | G5 "Your repository should be applicable for the common student (not just CS) → KISS and fun."; Req 2 "KISS" |

### 1.5 To Do list (deliverables)

| ID | Tag | Zone | Requirement | Source |
|---|---|---|---|---|
| R23 | [DOC] | SHARED | A repository exists; its README defines the problem and the scope of the project. | TD1 "Create a repository, define the problem and the scope of the project (all in the README)." |
| R24 | [DOC] | SHARED | An SRS (Software Requirements Specification) document. | TD2 "Define an SRS document (Software Requirements Spec)." |
| R25 | [DOC] | WORLD | A short technical review of related simulations. | TD3 "Perform a short technical review on related simulations." |
| R26 | [FUNC] | WORLD | The chosen ("optimal") simulation is delivered in the repository (see R17, R19). | TD4 |
| R27 | [DESIGN] | PILOT | A control-loop framework that drives the car in the simulation from the simulation video. | TD5 "Given a simulation video, design a control loop framework for driving the car in the simulation." |
| R28 | [FUNC] | PILOT | Overlay on a real RC car video: lane center + Wheel + Speed (see R12–R15). | TD6 "Given a video from the RC car, add an overlay showing the lane center and your required controls: Wheel and Speed (no reverse needed)." |
| R29 | [DOC] | PILOT | Define a training mechanism for the car, both in simulation and on real videos. | TD7 "Define the training mechanism & benchmark for the car, both in simulation and on real videos." |
| R30 | [PERF] | PILOT | Define a benchmark for the car, both in simulation and on real videos. | TD7 (same line) |
| R31 | [DOC] | SHARED | A testing strategy document. | TD8 "Define a testing strategy." |
| R32 | [PROCESS] | PILOT | Perform a set of races (more than one). | TD9 "Perform a set of races" |
| R33 | [FUNC] | WORLD | For every race record the original video. | TD9 "make sure to record everything: Original video" |
| R34 | [FUNC] | WORLD | For every race record the overlay video. | TD9 "Overlay Video" |
| R35 | [FUNC] | PILOT | For every race record a CSV with columns time, frame, wheel, speed (one row per command), at the original video frame rate. | TD9 "CSV file with <time, frame. wheel, and speed> commands at the original video frame rate." |
| R36 | [DEMO] | SHARED | Perform a demo in class and record it well (the demo itself is recorded). | TD10 "Perform a well-recorded demo in class." |
| R37 | [DEMO] | SHARED | Take part in the actual races in TA sessions and in class. | G3 "The actual racing will be held in TA sessions and in class" |
| R38 | [DOC] | SHARED | Conclude: a short written description of the framework results. | TD11 "Conclude the assignment; write down a short description of the framework results." |

### 1.6 Team constraints (not lecturer requirements)

| ID | Tag | Zone | Requirement | Source |
|---|---|---|---|---|
| R39 | [NONFUNC] (team) | SHARED | Everything runs on macOS and Windows: Python only, `pathlib` paths, deps in `requirements.txt`, README commands for both OSes. | CONTRIBUTING.md §5 |
| R40 | [PROCESS] (team) | SHARED | Work is split into PILOT and WORLD zones; each member edits only their zone; shared files change only by agreement. | CONTRIBUTING.md §1 |
| R41 | [DESIGN] (team) | SHARED | A shared contract in `src/common/` (lane estimate, wheel/speed command, frame source and command sink interfaces) is written first and then frozen; each zone uses stand-ins until the other is ready. | CONTRIBUTING.md §2 |
| R42 | [PROCESS] (team) | SHARED | Videos, recordings, secrets and personal data are never committed; videos are referenced by Drive links in the README. | CONTRIBUTING.md §4 |
| R43 | [PROCESS] (team) | SHARED | Team target: everything finished by 2026-12-16; prerequisites (a) and (b) ready by ~2026-12-08. Official deadline only known as "before early January" (unconfirmed, not in the statement). | Team planning |
| R44 | [NONFUNC] (team) | PILOT | Overlay and recording tools run offline on the local FPV videos (`data/videos/4.mp4 … 8.mp4`, h264 848x478, ~25 fps average, variable frame timing, 24–60 s). | Local data facts |

---

## 2. Priorities (as stated or implied by the statement)

1. **It must actually work live** ("need-to-work" challenge, Req 1 real demo in class). A working simple solution beats an elegant one that fails in class.
2. **Pass bar: one full lap in < 1 min without leaving the lane** (G1). Then maximise laps (G3, problem statement).
3. **Prerequisites (a) and (b) are a gate**: no car without them (G2). They are on the critical path.
4. **No human in the loop** (G4): autonomy is mandatory.
5. **KISS and fun, for non-CS students** (G5, Req 2), including a simple web smartphone app.
6. **Record everything** for the races (TD9): original video, overlay video, CSV.
7. Course context (OOP/OOD, software engineering): documents (README, SRS, review, test strategy, conclusions) are graded deliverables, not extras.

## 3. Step-by-step plan (order implied by the statement)

1. Create the repository; README with problem and scope (TD1, R23). Agree on the `src/common/` contract (R41).
2. Write the SRS (TD2, R24) from this file and the validated decisions.
3. Short technical review of related simulations (TD3, R25) → pick or build the simulation (TD4, R17, R19, R26).
4. Lane detection + overlay on the lecturer's FPV videos: middle line in yellow, wheel % and speed % (G2a, TD6, R12–R16). → **Prerequisite (a)**.
5. Control loop driving the car in the simulation (TD5, R27, R20). → **Prerequisite (b)** demo (R18).
6. Show (a) and (b) to the course staff; receive the RC car (G2, R11).
7. Real-car adapter (RTSP video in, UDP commands out) based on the starting point (R8); web smartphone app (R21).
8. Define training mechanism and benchmark, in simulation and on real videos (TD7, R29, R30); tune.
9. Testing strategy (TD8, R31).
10. Races in TA sessions: record original video, overlay video, CSV (TD9, R32–R35, R37).
11. Well-recorded demo in class (TD10, R36, R10).
12. Conclusions: short description of the results (TD11, R38).

## 4. Traps (where points can be lost)

- **The car is gated** behind (a) and (b). Late prerequisites = no car = no real testing time.
- **"Stay in the lane"**, not just "stay on the track": the statement uses both phrasings; the strict reading is lane (see Q1).
- **"In real time"** for the overlay: an offline-only post-processing script may not count. No fps/latency target is given (see Q7).
- **Wheel as a percentage**: the only calibration hint is "55% wheel is a bit right of forward", which suggests 50% = straight, > 50% = right. Not stated explicitly.
- **No reverse** (TD6): the starting point has S = backward; the autonomous loop must not use it.
- **No human in the loop**: the keyboard driving of the starting point must not drive during a race; the smartphone app must not become a remote control (see Q5).
- **CSV columns**: `<time, frame. wheel, and speed>` → four columns time, frame, wheel, speed (the "." is a typo). "At the original video frame rate" with variable frame timing is ambiguous (see Q4).
- **Three artefacts per race**, for **a set of** races, not one: original video, overlay video, CSV.
- **The demo must be well recorded** (TD10): plan the camera/screen capture in advance.
- **README must hold problem AND scope** ("all in the README").
- **The track may change** (G1): no hard-coded track geometry, tunable thresholds. The statement's pictures show a
  dark road with a white dashed line, while the local videos show a white track with black lines: lane detection must
  not assume one colour scheme (e.g. detect contrast/edges or make the polarity configurable).
- **Simulation closeness is double**: visual (the video) AND control nature (dynamics) (TD4).
- **Training mechanism & benchmark** must exist **both** in simulation **and** on real videos (TD7).
- **Web-based** smartphone app, not a native app (Req 2).
- **Non-CS user** (G5): install and run must be trivial on both OSes.
- **Additional FPV videos** exist (Q&A 1): test on all of them, not only one.
- **Real-world image content**: the upper half of the FPV image shows the classroom (tables, boxes, people's legs); people or objects may enter the view during a demo (see Q9).
- **Network**: the laptop joins the car's WiFi and may lose Internet; nothing in the live loop may need Internet (see Q8).
- **Variable frame timing** in the videos (4 ms to 175 ms gaps on 4.mp4): fixed-fps assumptions will drift.
- **Never commit videos** (large files, R42); share recordings via a Drive link.
- **Empty Q&A items 2 and 12**: the Q&A may be updated later; re-check the statement.

## 5. External resources

| Resource | Purpose | Local availability |
|---|---|---|
| Google Drive folder `https://drive.google.com/drive/folders/1jj92klRiupMEFItmWtfEUqrbJhAcGD6k` | FPV videos for prerequisite (a) (G2a "video") | Downloaded: `data/videos/` (4.mp4 … 8.mp4; not committed). Not checked which folder each file came from. |
| Google Drive folder `https://drive.google.com/drive/folders/1zMIV-rVv_wuREcIlwvaJFOS4YzLVBvpX?usp=sharing` | Additional FPV videos (Q&A 1 "this folder") | Presumably among `data/videos/`; to confirm that both folders were fully downloaded. |
| GitHub `https://github.com/naomital/my-car-control/tree/master` | Starting point for the real-car control (G4) | Not cloned locally; inspected by the conductor (facts in R8). |
| Example image (statement page 1) | Shows the expected overlay style ("55% wheel is a bit right of forward") | Only inside the PDF. |
| `docs/supplementary/` | — | Does not exist. |

No form, submission link or shared upload folder is given in the statement.

## 6. Open questions (not resolved here)

- **Q1 — Lane vs. dashed line.** The track looks like a two-lane road (two solid black outer borders, a black dashed line in the middle). Must the car drive inside one lane (which one? right?), or may it follow the dashed line / the whole road? "Stay in the lane" vs. "getting off the track" are both used.
- **Q2 — What is the "middle line" to draw in yellow?** The detected dashed center line of the road, the center of the driving lane (TD6 "lane center"), or the planned trajectory?
- **Q3 — "Training mechanism".** Machine learning (data collection + model training), or parameter tuning / calibration of a classic controller? What must be trained, and what counts as a benchmark score (laps, lap time, lane departures, deviation from center)?
- **Q4 — CSV "at the original video frame rate".** The videos have variable frame timing (~25 fps average, gaps 4–175 ms). One row per source frame with its real timestamp, or resampled at a fixed nominal rate? Time unit and origin? Range/units of wheel and speed (percent 0–100, 50 = straight)?
- **Q5 — Role of the smartphone web app given "no human in the loop".** Monitoring (live overlay, telemetry), start/stop, parameter setting? Is a start/emergency-stop button allowed? Does it run on the laptop and get opened on the phone?
- **Q6 — "As close as possible" for the simulation.** How is closeness measured (visual similarity of frames, camera height/FOV, track look, dynamics such as speed and steering response)? Find vs. construct: which is expected?
- **Q7 — Real-time budget.** No fps or latency target is stated. What minimal processing rate / end-to-end latency is acceptable for the overlay and for the control loop?
- **Q8 — Network.** When the laptop joins the car's WiFi it loses Internet. Must everything run offline? How does the phone reach the web app (same car WiFi)?
- **Q9 — People/objects in view.** The upper half of the image shows the classroom and people walking by. Is robustness to people/objects entering the view required, and how much?
- **Q10 — Deliverable formats and submission channel.** Not stated: format of the SRS, review, test strategy, conclusions (Markdown in repo? PDF?), how and where to submit (repo link? Moodle? form?), where to put large videos.
- **Q11 — Official deadline.** Not in the statement; only "before early January" is known (unconfirmed). Dates of the prerequisite check and of the races in TA sessions/class are unknown.
- **Q12 — Wheel and speed scale.** Is 50% exactly straight and 0%/100% full left/right? What does speed % map to on the real car (UDP command values of the starting point)?
  For now (`src/world/car.py`): wheel 0/50/100 % = byte 0x40/0x80/0xC0 (steering direction checked by A on car day 2026-12-09;
  dead zone and full-lock turn radius MEASURED by A, 2026-12-13, D37); speed 0 % = 0x80 (stop), 1-100 % linear from `THROTTLE_MIN_MOVE` 0x8E to `THROTTLE_MAX` 0x96,
  9 levels (MEASURED by A on car day 2026-12-09: below 0x8E the car does not move on the floor). `run.py race --throttle-max`
  can go up to 0xC0 (the top value tried by `probe`). Byte -> cm/s was MEASURED by A (2026-12-13, 16.3 cm/s at 0x93 to 32.8 cm/s at 0x9B) and is used by the simulator's
  measured car (`run.py sim --car real`, D37).
- **Q13 — "Full loop".** Where does a lap start/end and how are laps counted in the race (by staff, by the system)?
- **Q14 — Overlay on real-time input.** For prerequisite (a), is processing a recorded file at its playback speed enough, or is a live RTSP feed expected?
- **Q15 — Empty Q&A items 2 and 12.** Are more answers expected later?
- **Q16 — Other tracks.** The black-on-white track (sheet 100x70 cm, road about 18-24 cm, MEASURED by A) is our own training track, not the lecturer's. More tracks of rising difficulty will come, about K6 size (ESTIMATE). The lecturer's track may be bigger or smaller: the car must finish it anyway. Open: which sizes and road widths the pilot can handle (question to A), and the size of the lecturer's track (question to the lecturer). The simulator has K6, road1, road2 and track1 (D42); all sizes except the K6 product size are ESTIMATE.
