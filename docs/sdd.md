# Software Design Description (SDD)

Purpose: how the system is split into parts and how they connect, in one page. What it must do is in the [SRS](srs.md); the types are in [contract.md](../contract.md).

## Context
One program on the laptop sits between a frame source and a command sink. Outside it: the real car (video in, commands out over its own WiFi), the phone (a browser), the recorded FPV videos, and the race files (CSV, videos).

## Decomposition
```mermaid
flowchart LR
    S["FrameSource<br/>video / simulator / car"] --> P["Pilot<br/>TrialPilot (default)"]
    P --> K["CommandSink<br/>simulator / car"]
    P --> O["Overlay + CSV + video"]
    W["Web app<br/>dashboard / phone"] -. "Start, Stop, max speed" .-> R["run.py"]
    R --- S
    R --- P
    R --- K
```

| Component | Zone | Code | Status |
|---|---|---|---|
| Recorded-video source | PILOT | src/pilot/video_source.py | exists |
| Simulator source and sink | WORLD | src/world/sim/simulator.py | exists |
| Car source (RTSP) and sink (UDP) | WORLD | src/world/car.py (`run.py race --source car`) | exists; used in races on the car since 2026-12-09 ([benchmark](benchmark.md)) |
| Pilot, default (`trial`) | PILOT | src/pilot/trial/ | exists |
| Older pilot (LanePilot, `--pilot default` / `real`) | PILOT | src/pilot/lane_pilot.py, lane_detector.py, controller.py | exists; also used by overlay_video.py and bench.py |
| Overlay | PILOT | src/pilot/overlay.py, overlay_video.py | exists |
| Race CSV log (a sink) | PILOT | per-video CSV in overlay_video.py; race sink `src/pilot/race_csv.py` (used in `run.py race`) | exists |
| `run.py` (single entry point, D28) | WORLD | run.py (`sim`, `dashboard`, `race` (`--throttle-max`, videos at the measured camera rate of the car or the file's own rate for `--video`, written by background threads, one summary line at the end, car pilot built with the measured camera pitch), `probe` = car-day measuring tool for SRS B.6, [car day](world/car_day.md)), src/world/sim/demo.py, src/world/race.py | partly |
| Race recorder (`RaceRecorder`) | WORLD | src/world/race.py (`run_race`) | exists: one thread and one queue for each video file (original, overlay), a frame is never dropped (D4), a file that cannot be opened is an error, one `recorder:` summary line at the end of a race (D43) |
| Car-day tools | WORLD | src/world/locate_failure.py | exists; used by hand on car day, not part of a race |
| Web dashboard | WORLD | src/world/dashboard/ (`run.py dashboard`) | exists on the laptop only (127.0.0.1); auto, or manual with W A S D |
| Phone web app (D5) | WORLD | not yet | in work, built on the dashboard |

Zones and who edits what: see [CONTRIBUTING](../CONTRIBUTING.md).

## The default pilot (`src/pilot/trial/`)
| Step | File | What it does |
|---|---|---|
| Detect | lab_detector.py | finds the dashes by their colour distance from the sheet (CIE Lab, calibrates itself), puts them on the floor in cm, chains them with a beam search |
| Remember | dash_memory.py | estimates the car's motion from the dashes of two frames and carries the last line on for up to 0.6 s |
| Steer | trial_pilot.py | pure pursuit on a point 12 cm ahead (8.4 cm in tight bends), after moving the line by the commands still on their way (0.20 s) |

States: `SCAN` (learning the colours, speed 0), `TRACK`, `MEMORY` (no line now, follow the remembered one), `RECOVER` (turn
to the side the line went), `STOPPED` (restarts after 0.5 s of line). It needs `--throttle-max 0xA0` and `--speed` 56 or more
on the car. The numbers are named values at the top of trial_pilot.py.

## Interfaces
Four small interfaces connect the parts: `FrameSource`, `Pilot`, `CommandSink` and the `Command` type (wheel and speed, 0-100). They are frozen. See [contract.md](../contract.md); not repeated here.

## Data
- A `Frame` goes in, a `PilotOutput` (command, yellow-line path, line found) comes out.
- Every tunable value is in one parameter object (NFR-05, D3).
- Per race: a folder in `outputs/races/` with the race CSV, a telemetry CSV, a meta JSON and two videos shared by
  Drive link (D22). `src/world/race_log.py` writes the telemetry and the meta file; an error there never stops a race.

## Deployment
Everything runs on the laptop (tested on Windows; macOS not tried). The car only has the camera and the motor, reached over its WiFi. The phone opens a web page served by the laptop (how it connects: SRS Appendix B, item 2).

## Rationale
- Own simulator instead of a ready-made one: [D37](decisions.md).
- Same loop for the simulator and the car, one entry point: [D28](decisions.md).
- Always the newest frame: [D7](decisions.md).
- Tuning instead of a neural network: [D3](decisions.md).
- Folders by zone: [D27](decisions.md).
