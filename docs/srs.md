# Software Requirements Specification (SRS): Ex4

## 1 Introduction

**Purpose.** This document says exactly what the system must do. It is written for developers and testers.
How it is done goes in the design document ([SDD](sdd.md)). Why a choice was made goes in [decisions](decisions.md).

**Scope.** See the [README](../README.md) (problem and scope).

**Definitions**
- **Frame:** one image from the car's camera (FPV), from a recorded video, the simulator or the real car.
- **Run / race:** one continuous drive, started and stopped by the operator, with no human input in between.
- **Loop:** one full lap of the track, from the start line back to it.
- **Wheel %:** steering command, 0-100. `WHEEL_STRAIGHT` (50) = straight, above = right, below = left.
- **Speed %:** forward speed command, 0-100. 0 = stopped. No reverse.
- **Lane departure:** half of the car is outside the road (lecturer, [D38](decisions.md)).
- **Frame source:** where frames come from (recorded video, simulator, real car).
- **Command sink:** where commands go (simulator, real car).
- **Parameter file:** the external, documented file that holds every tunable value (not built, see NFR-05).

**References:** [README](../README.md) · [decisions](decisions.md) · [requirements](requirements.md) (quotes from the
assignment) · [SDD](sdd.md) (design) · [test plan](test_plan.md) (test cases TC-nn) ·
[use cases](use_cases.md) · [SoW](sow.md) (deliverables and milestones).

## 2 Overall description

- **Product perspective:** a program on a laptop that sits between a frame source and a command sink. The same
  program drives the simulator and the real car.
- **User classes:** operator, developer, course staff. See [use cases](use_cases.md), Actors.
- **Operating environment:** a normal student laptop, macOS or Windows.
- **Constraints:** no human in the loop during a run; no reverse; every tunable value has a name (NFR-05);
  keep it simple (KISS).
- **Assumptions:** the track has a dashed center line and two edges; the car sends a video stream and accepts
  commands; security is not needed.

## 3 Specific requirements

Priority: M = Must, S = Should, C = Could. Source: assignment / lecturer / README / decision (Dn).
Test: the planned test case in [test plan](test_plan.md); "Gap" = no test can be defined yet.

### 3.1 Functional requirements

| ID | The system shall ... | Pri | Source | Test |
|---|---|---|---|---|
| FR-01 | read frames from a recorded FPV video, the simulator or the real car. | M | assignment | TC-01 |
| FR-02 | always process the newest frame and drop older ones. | M | decision D7 | TC-02 |
| FR-03 | compute the lane center line for each processed frame. | M | assignment | TC-03, TC-27 |
| FR-04 | compute a wheel value from 0 to 100 %, `WHEEL_STRAIGHT` = straight, above = right. | M | lecturer | TC-04, TC-28 |
| FR-05 | compute a speed value from 0 to 100 %, never negative. | M | lecturer | TC-05, TC-28 |
| FR-06 | send each command to the command sink with no human input during a run. | M | assignment | TC-06 |
| FR-07 | draw the lane center line in yellow on the frame. | M | assignment, lecturer | TC-07 |
| FR-08 | write "Wheel: NN%" and "Speed: NN%" on the frame. | M | assignment, lecturer | TC-08 |
| FR-09 | produce this overlay in real time on the provided FPV videos. | M | assignment | TC-09 |
| FR-10 | drive the simulator with the same control loop that drives the real car. | M | assignment | TC-10 |
| FR-11 | save the original video of each race. | M | assignment | TC-11, TC-30 |
| FR-12 | save the overlay video of each race. | M | assignment | TC-12, TC-30 |
| FR-13 | write one CSV per race with `time, frame, wheel, speed`, one row per original frame. | M | assignment, D4 | TC-13, TC-30 |
| FR-14 | allow extra debug columns in the CSV after the four required ones. | C | lecturer | TC-14 |
| FR-15 | tune the parameters in the simulator, check them on real videos, and give each run a benchmark score. | M | assignment, D3 | TC-15, TC-29 |
| FR-16 | offer a simple web-based smartphone app that shows the live overlay with wheel % and speed %, and has Start, Stop, emergency stop and a maximum-speed setting. The app never steers. | M | assignment, decision D5 | TC-24 |
| FR-17 | send STOP to the real car when the race ends: on Ctrl+C, after 120 s (safety limit), on an error, or when no new frame comes for 1 s. | M | decisions D39, D41 | TC-32 |
| FR-18 | write for each race a telemetry CSV (one row per processed frame) and a file with the settings and the end reason. | S | decision D22 | TC-25, TC-26 |
| FR-19 | offer a dashboard on the laptop for testing: live view, automatic or manual driving. Manual driving is never used in a race (FR-06). | C | team | TC-33 |

### 3.2 External interfaces

- **Frame source:** gives frames with their index and time in the original stream.
- **Command sink:** takes wheel % and speed %. The real car's video and command channels follow the lecturer's
  starting point.
- **Parameter file:** not built. The values are named constants with a comment in the code ([SDD](sdd.md), Data).
- **Smartphone app:** a web page opened in the phone's browser (FR-16).
- **CSV file:** one per race, columns of FR-13. **Overlay video:** one per race, same frames as the original.

### 3.3 Non-functional requirements

| ID | Requirement | Pri | Source | Test |
|---|---|---|---|---|
| NFR-01 | The system processes at least `MIN_FPS` (20) frames per second on a normal laptop. | M | decision D8 | TC-16 |
| NFR-02 | The time from frame arrival to command sent is below `MAX_LATENCY_MS` (100 ms). | M | decision D8 | TC-17 |
| NFR-03 | The car completes one loop in under `LOOP_MAX_SEC` (60 s) without lane departure. | M | assignment | TC-18, TC-29, TC-31 |
| NFR-04 | The car completes as many loops as possible in `RACE_SEC` (60 s) without lane departure. | S | assignment | TC-19 |
| NFR-05 | Every tunable number is a named parameter in the parameter file; no unnamed numbers in the code. **Partly met:** the values are named in the code, there is no file. | M | lecturer | TC-20 |
| NFR-06 | A changed track look needs only parameter changes, no code change (the colors and the light/dark polarity of the line are parameters). Looks to cover: (1) dark road with white or yellow edges and a dashed center line (the K6 mat, D37); (2) white track with black edges and a black dashed center line (some local videos; the simulator's road1, road2 and track1, D42). | M | lecturer | TC-21 |
| NFR-07 | The simulation is close to the real car in image and in motion. Measure: OPEN. | M | assignment, decision D6 | Gap |
| NFR-08 | A non-CS student can install and run the system using only the README, on macOS and on Windows. | M | assignment, README | TC-23 |

## 4 Appendices

### A. Traceability and parameters
The Source and Test columns above form the traceability matrix. TC-22 is reserved for NFR-07 once its measure is set.
Names used in the documents (not names in the code): `WHEEL_STRAIGHT` (50), `MIN_FPS` (20), `MAX_LATENCY_MS` (100),
`LOOP_MAX_SEC` (60), `RACE_SEC` (60).

### B. Open items
1. Lane departure: closed, see [D38](decisions.md). Left to do: measure the car centre on the real car.
2. Smartphone app: how the phone connects to the laptop while the laptop is on the car's WiFi (question to the lecturer).
3. Simulation closeness (NFR-07): how it is measured.
4. Benchmark score (FR-15): agreed by both of us, see [benchmark](benchmark.md); not confirmed by the lecturer.
5. Loop counting in a race: we count from a phone video taken from above. Who counts in the class race is open.
6. Mapping of wheel % and speed % to the real car's command values: throttle range MEASURED (0x8E to 0x96, A, 2026-12-09); cm/s per byte, right turning radius (12.9 cm, rear axle) and steering dead zone MEASURED by A (2026-12-13, D37). Full left is byte 0x30 since 2026-12-25, radius 13.7-13.9 cm (MEASURED 2026-12-24).
7. Track size: our own training track is 100x70 cm (MEASURED, A); the lecturer's track size is unknown and the system must not depend on it. The simulator has K6, road1, road2 and track1; their sizes are ESTIMATE (D42, requirements Q16).
