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
  The lecturer's videos show both this dark mat (K1-K3) and a **white track with black lines** (D4-D8): concrete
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
| R39 | [NONFUNC] (team) | SHARED | Everything runs on macOS and Windows: Python only, `pathlib` paths, deps in `requirements.txt`, README commands for both OSes. | Team agreement |
| R40 | [PROCESS] (team) | SHARED | Work is split into PILOT and WORLD zones; each member edits only their zone; shared files change only by agreement. | Team agreement |
| R41 | [DESIGN] (team) | SHARED | A shared contract in `src/common/` (lane estimate, wheel/speed command, frame source and command sink interfaces) is written first and then frozen; each zone uses stand-ins until the other is ready. | Team agreement |
| R42 | [PROCESS] (team) | SHARED | Race videos, secrets and personal data are never committed; selected videos are referenced by Drive links in the README. Exception: the two small demo videos in `videos/`, asked for by the lecturer. The CSV and JSON files of the races are committed (D22). | Team agreement |
| R43 | [PROCESS] (team) | SHARED | Submission: 2026-12-29, 00:00 (the date is not in the statement). The earlier team target, 2026-12-16, was not met. | Team planning |
| R44 | [NONFUNC] (team) | PILOT | Overlay and recording tools run offline on the lecturer's FPV videos: D4-D8 (white track, 848x478) and K1-K3 (dark mat, 1920x1080), about 25 fps, variable frame timing, 24-60 s. | Local data facts |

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

History: this was the plan at the start. What is done and what is open is in the [test plan](test_plan.md) and the [SoW](sow.md).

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
- **"Stay in the lane"**, not just "stay on the track": the statement uses both phrasings; the strict reading is lane (decided: Q1).
- **"In real time"** for the overlay: an offline-only post-processing script may not count. No fps/latency target is given (ours: Q7).
- **Wheel as a percentage**: the only calibration hint is "55% wheel is a bit right of forward", which suggests 50% = straight, > 50% = right. Not stated explicitly.
- **No reverse** (TD6): the starting point has S = backward; the autonomous loop must not use it.
- **No human in the loop**: the keyboard driving of the starting point must not drive during a race; the smartphone app must not become a remote control (decided: Q5).
- **CSV columns**: `<time, frame. wheel, and speed>` → four columns time, frame, wheel, speed (the "." is a typo). "At the original video frame rate" with variable frame timing is ambiguous (decided: Q4).
- **Three artefacts per race**, for **a set of** races, not one: original video, overlay video, CSV.
- **The demo must be well recorded** (TD10): plan the camera/screen capture in advance.
- **README must hold problem AND scope** ("all in the README").
- **The track may change** (G1): no hard-coded track geometry, tunable thresholds. The statement's pictures show a
  dark road with a white dashed line, while the D videos show a white track with black lines: lane detection must
  not assume one colour scheme (e.g. detect contrast/edges or make the polarity configurable).
- **Simulation closeness is double**: visual (the video) AND control nature (dynamics) (TD4).
- **Training mechanism & benchmark** must exist **both** in simulation **and** on real videos (TD7).
- **Web-based** smartphone app, not a native app (Req 2).
- **Non-CS user** (G5): install and run must be trivial on both OSes.
- **Additional FPV videos** exist (Q&A 1): test on all of them, not only one.
- **Real-world image content**: the upper half of the FPV image shows the classroom (tables, boxes, people's legs); people or objects may enter the view during a demo (see Q9).
- **Network**: the laptop joins the car's WiFi and may lose Internet; nothing in the live loop may need Internet (see Q8).
- **Variable frame timing** in the videos (4 ms to 175 ms gaps on 4.mp4): fixed-fps assumptions will drift.
- **Do not commit race videos** (large files, R42); share recordings via a Drive link.
- **Empty Q&A items 2 and 12**: the Q&A may be updated later; re-check the statement.

## 5. External resources

| Resource | Purpose | Local availability |
|---|---|---|
| Google Drive folder `https://drive.google.com/drive/folders/1jj92klRiupMEFItmWtfEUqrbJhAcGD6k` | FPV videos for prerequisite (a) (G2a "video") | Downloaded, not committed: 10 files (D4-D8, K1-K3 and two demo clips). Not checked which folder each file came from. To run the overlay tool, put them in `data/videos/` (README). |
| Google Drive folder `https://drive.google.com/drive/folders/1zMIV-rVv_wuREcIlwvaJFOS4YzLVBvpX?usp=sharing` | Additional FPV videos (Q&A 1 "this folder") | Presumably among the same 10 files; not confirmed that both folders were fully downloaded. |
| GitHub `https://github.com/naomital/my-car-control/tree/master` | Starting point for the real-car control (G4) | Copied locally (`local/my-car-control/`, not committed); facts in R8. |
| Example image (statement page 1) | Shows the expected overlay style ("55% wheel is a bit right of forward") | Only inside the PDF. |

No form, submission link or shared upload folder is given in the statement.

## 6. Questions

### 6.1 Answered
D = [decisions](decisions.md). "Our decision" = the statement does not say, so we chose.

- **Q1: Lane or dashed line?** The car follows the dashed middle line (D1). Leaving the road = half of the car is outside it (lecturer, D38).
- **Q2: What is the yellow "middle line"?** The path that follows the detected dashed line (D2). Our decision.
- **Q3: "Training mechanism"?** Tuning a classic controller by hand, no machine learning (D3). Scores: [benchmark](benchmark.md). Our decision.
- **Q4: CSV "at the original video frame rate"?** One row per source frame with its real timestamp (D4). Wheel and speed in percent, 50 = straight. Our decision.
- **Q5: Role of the phone app with no human in the loop?** Live view, Start, Stop, emergency stop, maximum speed. It never steers (D5). Our decision.
- **Q7: Real-time budget?** At least 20 frames per second and less than 100 ms from frame to command (D8). Our decision; the results are in the [test plan](test_plan.md), TC-16 and TC-17.
- **Q12: Wheel and speed scale?** Wheel 0/50/100 % = byte 0x30/0x80/0xC0 (`src/world/car.py`). Full left was 0x40 until
  2026-12-25; 0x30 turns tighter: radius 13.7-13.9 cm against 16.4-16.5 cm (MEASURED 2026-12-24, from above).
  Speed 0 % = 0x80 (stop); 1-100 % is linear from 0x8E, the smallest byte that moves the car (MEASURED 2026-12-09), to
  0x96, or to the value of `--throttle-max` (the default pilot needs 0xA0). Byte to cm/s: MEASURED 2026-12-13, 16.3 cm/s at 0x93 to
  32.8 cm/s at 0x9B (D37).

### 6.2 Partly answered
- **Q6: "As close as possible" for the simulation.** We built our own simulator (D37), close in the image and in the motion (D6). Open: one number that says how close (NFR-07).
- **Q8: Network.** The live loop needs no Internet. Open: how the phone reaches the laptop while the laptop is on the car's WiFi.
- **Q11: Deadline.** Submission is 2026-12-29, 00:00. The date of the race in class is not written here yet.
- **Q13: "Full loop".** We count laps from a phone video taken from above ([benchmark](benchmark.md)). Open: who counts in the class race.
- **Q16: Other tracks.** The black-on-white 100x70 cm sheet is our own training track, not the lecturer's (MEASURED). The simulator also has
  K6, road1, road2 and track1 (D42; sizes ESTIMATE). Open: the size of the lecturer's track, and which road widths the pilot can handle.

### 6.3 Open
- **Q9: People and objects in view.** The upper half of the image shows the classroom and people walking by. Is robustness to them required, and how much?
- **Q10: Submission.** In git, with two videos: the car's view and the car from above (lecturer, 2026-12-28). They are in `videos/`; the other videos are on Drive. Open: if a link must also be sent somewhere.
- **Q14: Overlay on real-time input.** For prerequisite (a), is a recorded file at its playback speed enough, or is a live feed expected? (In a race our overlay is drawn live.)
- **Q15: Empty Q&A items 2 and 12.** Are more answers expected later?
