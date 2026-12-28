# Software Design Description (SDD)

Purpose: how the system is split into parts and how they connect, in one page. What it must do is in the [SRS](srs.md); the types are in [contract.md](../contract.md).

## Context
One program on the laptop sits between a frame source and a command sink. Users: the operator, the developer and the course staff
([use cases](use_cases.md)). Outside it: the real car (video in, commands out over its own WiFi), the phone (a browser), the recorded FPV videos, and the race files (CSV, videos).

## Decomposition
```mermaid
flowchart LR
    S["FrameSource<br/>video / simulator / car"] --> P["Pilot<br/>TrialPilot (default)"]
    P --> K["CommandSink<br/>simulator / car"]
    P --> O["Overlay + CSV + video"]
    W["Laptop dashboard"] -. "Start, Stop, max speed, manual keys" .-> R["run.py"]
    H["Phone page"] -. "Start, Stop, max speed" .-> R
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
| Older pilot (LanePilot, `--pilot default` / `real`) | PILOT | src/pilot/lane_pilot.py, lane_detector.py, controller.py | exists; also used by overlay_video.py and bench.py, so the overlay on recorded videos does not run the default pilot |
| Overlay | PILOT | src/pilot/overlay.py, overlay_video.py | exists |
| Race CSV log (a sink) | PILOT | per-video CSV in overlay_video.py; race sink `src/pilot/race_csv.py` (used in `run.py race`) | exists |
| `run.py` (single entry point, D28) | WORLD | run.py (`sim`, `dashboard`, `race` (`--throttle-max`, videos at the measured camera rate of the car or the file's own rate for `--video`, written by background threads, one summary line at the end, car pilot built with the measured camera pitch), `probe` = car-day measuring tool for SRS B.6, [car day](world/car_day.md)), src/world/sim/demo.py, src/world/race.py | partly |
| Race recorder (`RaceRecorder`) | WORLD | src/world/race.py (`run_race`) | exists: one thread and one queue for each video file (original, overlay), a frame is never dropped (D4), a file that cannot be opened is an error, one `recorder:` summary line at the end of a race (D43) |
| Car-day tools | WORLD | src/world/locate_failure.py (older pilot only), src/world/track_from_above.py | exists; used by hand, not part of a race |
| Benchmark tools | WORLD | src/world/sim/random_bench.py (default pilot), bench.py, night_bench.py, reach.py (older pilot) | exists; how we tune: [benchmark](benchmark.md) |
| Web dashboard | WORLD | src/world/dashboard/ (`run.py dashboard`) | exists on the laptop only (127.0.0.1); auto, or manual with W A S D (for testing, never in a race) |
| Phone web app (D5) | WORLD | `src/world/dashboard/phone.py`, `phone.html`, `phone_code.html` | done in the simulator (`run.py dashboard --phone`); not tried on a real phone or on the car |

Zones: PILOT = image in, command out; WORLD = where images come from and where commands go.

`trial` still uses parts of the older pilot: the speed table in lane_pilot.py, `LaneEstimate` and the floor projection in
lane_detector.py, and the camera model in ground.py. So those files must stay.

## The default pilot (`src/pilot/trial/`)
| Step | File | What it does |
|---|---|---|
| Detect | lab_detector.py | finds the dashes by their colour distance from the sheet (CIE Lab, calibrates itself), puts them on the floor in cm, chains them with a beam search |
| Remember | dash_memory.py | estimates the car's motion from the dashes of two frames and carries the last line on for up to 0.6 s (ESTIMATE) |
| Steer | trial_pilot.py | pure pursuit on a point 12 cm ahead (8.4 cm in tight bends; ESTIMATE, chosen in the simulator), after moving the line by the commands still on their way (0.20 s, MEASURED 2026-12-23) |

States: `SCAN` (learning the colours, speed 0), `TRACK`, `MEMORY` (no line now, follow the remembered one), `RECOVER` (turn
to the side the line went; back to `TRACK` after 0.2 s of line), `STOPPED` (after 2 s of `RECOVER`, or at once if the side is not
known; restarts after 0.5 s of line). These times are ESTIMATE. On the car it needs `--throttle-max 0xA0` and `--speed` 56 or
more, and it refuses `--turn-gas` and `--dead-zone`.

## Stop and safety (real car)
- The race sends STOP on Ctrl+C (pressed once, [D39](decisions.md)), after 120 s (safety limit), on an error, and when no frame comes for 1 s ([D41](decisions.md)).
- STOP is sent 10 times, because UDP can lose packets. The car sink is closed first, before the files.
- If the WiFi link drops, STOP cannot arrive: one person always stands ready to catch the car.

## Interfaces
Three small interfaces connect the parts: `FrameSource`, `Pilot` and `CommandSink`, with the types `Frame`, `Command` and
`PilotOutput`. They are frozen: see [contract.md](../contract.md). `run.py`, the race loop and the dashboard also call the overlay and
the pilot classes of `src/pilot/` directly.

Outside interfaces: the car's video (RTSP) and commands (UDP, port 23458), the dashboard page (HTTP on the laptop), and the
command line of `run.py` (`--help`).

## Data
- A `Frame` goes in, a `PilotOutput` (command, yellow-line path, line found) comes out.
- Tunable values are named constants with a comment, not one file (NFR-05 is only partly met). Default pilot: trial_pilot.py,
  dash_memory.py, `LabConfig` in lab_detector.py. Older pilot: the config classes in lane_detector.py and controller.py. Car:
  car.py. Simulator: params.py and measured_car.py.
- Per race: a folder in `outputs/races/` with the race CSV, a telemetry CSV, a meta JSON and two videos shared by
  Drive link (D22). `src/world/race_log.py` writes the telemetry and the meta file; an error there never stops a race.

## Deployment
Everything runs on the laptop (tested on Windows and macOS; the final car races were run from Windows). The car only has the camera and the motor, reached over its WiFi. The phone opens a web page served by the laptop (how it connects: SRS Appendix B, item 2).

## Rationale
- Own simulator instead of a ready-made one: [D37](decisions.md).
- `run.py race` uses the same loop for the simulator and the car. `sim` and the dashboard have their own loop around the same pilot. One entry point: [D28](decisions.md).
- `trial` as the default pilot, and its known risk on the lecturer's videos: [D44](decisions.md).
- Always the newest frame: [D7](decisions.md).
- Tuning instead of a neural network: [D3](decisions.md).
- Folders by zone: [D27](decisions.md).
