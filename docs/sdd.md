# Software Design Description (SDD)

Purpose: how the system is split into parts and how they connect, in one page. What it must do is in the [SRS](srs.md); the types are in [contract.md](../contract.md).

## Context
One program on the laptop sits between a frame source and a command sink. Outside it: the real car (video in, commands out over its own WiFi), the phone (a browser), the recorded FPV videos, and the race files (CSV, videos).

## Decomposition
```mermaid
flowchart LR
    S["FrameSource<br/>video / simulator / car"] --> P["Pilot<br/>LaneDetector + LaneController"]
    P --> K["CommandSink<br/>simulator / car"]
    P --> O["Overlay + CSV + video"]
    W["Phone web app"] -. "Start, Stop, max speed" .-> R["run.py"]
    R --- S
    R --- P
    R --- K
```

| Component | Zone | Code | Status |
|---|---|---|---|
| Recorded-video source | PILOT | src/pilot/video_source.py | exists |
| Simulator source and sink | WORLD | src/world/sim/simulator.py | exists |
| Car source (RTSP) and sink (UDP) | WORLD | src/world/car.py (`run.py race --source car`) | partly: tested with a video file and a local UDP receiver, not yet on the car |
| Pilot (LanePilot) | PILOT | src/pilot/lane_pilot.py | exists |
| Overlay | PILOT | src/pilot/overlay.py, overlay_video.py | exists |
| Race CSV log (a sink) | PILOT | per-video CSV in overlay_video.py; race sink `src/pilot/race_csv.py` (used in `run.py race`) | exists |
| `run.py` (single entry point, D28) | WORLD | run.py (`sim`, `race` (`--throttle-max`, videos at the measured camera rate of the car or the file's own rate for `--video`, written by background threads, one summary line at the end, car pilot built with the measured camera pitch), `probe` = car-day measuring tool for SRS B.6, [car day](world/car_day.md)), src/world/sim/demo.py, src/world/race.py | partly |
| Race recorder (`RaceRecorder`) | WORLD | src/world/race.py (`run_race`) | exists: one thread and one queue for each video file (original, overlay), a frame is never dropped (D4), a file that cannot be opened is an error, one `recorder:` summary line at the end of a race (D43) |
| Car-day tools | WORLD | src/world/stream_latency.py (stream delay), src/world/replay_latency.py (`latency_s` replay), src/world/locate_failure.py | exists; used by hand on car day, not part of a race |
| Phone web app (D5) | WORLD | not yet | planned |

Zones and who edits what: see [CONTRIBUTING](../CONTRIBUTING.md).

## Interfaces
Four small interfaces connect the parts: `FrameSource`, `Pilot`, `CommandSink` and the `Command` type (wheel and speed, 0-100). They are frozen. See [contract.md](../contract.md); not repeated here.

## Data
- A `Frame` goes in, a `PilotOutput` (command, yellow-line path, line found) comes out.
- Every tunable value is in one parameter object (NFR-05, D3).
- Per race: a folder in `outputs/races/` with the race CSV, a telemetry CSV, a meta JSON and two videos shared by
  Drive link (D22). `src/world/race_log.py` writes the telemetry and the meta file; an error there never stops a race.

## Deployment
Everything runs on the laptop, on macOS or Windows. The car only has the camera and the motor, reached over its WiFi. The phone opens a web page served by the laptop (how it connects: SRS Appendix B, item 2).

## Rationale
- Own simulator instead of a ready-made one: [D37](decisions.md).
- Same loop for the simulator and the car, one entry point: [D28](decisions.md).
- Always the newest frame: [D7](decisions.md).
- Tuning instead of a neural network: [D3](decisions.md).
- Folders by zone: [D27](decisions.md).
