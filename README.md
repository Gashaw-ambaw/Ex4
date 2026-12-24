# Ex4: The Amazing Race
Autonomous lane following for a mini RC car, driven only by its FPV video.

## Problem
A laptop reads the live FPV video of an RC car and decides the wheel and speed commands in real time,
with no human in the loop. The car must drive loops on a marked track without leaving its lane.

- **To pass:** one full loop in under 60 seconds without leaving the lane.
- **Goal:** as many loops as possible in one minute.
- **Before we get the car:** (a) a real-time overlay on the FPV videos and (b) a simulation driven by our control loop.

## Scope
**In:** lane center detection, control (wheel and speed in %, no reverse), overlay (yellow line, wheel %, speed %),
a simulator, race recording (original video, overlay video, CSV), a simple smartphone web app.

**Out:** reverse, any human control during a race, extra sensors, other car models.

## Setup
You need Python 3 (tested with 3.13 on Windows) and git. Run everything from the repository folder.

| Step | macOS | Windows |
|---|---|---|
| Get the code | `git clone https://github.com/Gashaw-ambaw/Ex4.git` then `cd Ex4` | same |
| Create the environment | `python3 -m venv .venv` | `py -m venv .venv` |
| Activate it | `source .venv/bin/activate` | PowerShell: `.venv\Scripts\Activate.ps1`<br>Git Bash: `source .venv/Scripts/activate` |
| Install | `pip install -r requirements.txt` | same |
| Check | `pytest` | same |

After activating, the command line starts with `(.venv)`. If PowerShell says that running scripts is disabled, run
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` once and activate again. The check ends with `... passed` and no
`failed`.

## Usage

### Simulator (no car needed)
```
python run.py sim --speed 30
```
It drives the K6 track and writes `outputs/sim/demo_s30_seed1.mp4`: the camera view with the yellow line, wheel % and
speed %, next to a map from above. It takes a few minutes (127 s on one laptop, MEASURED 2026-12-13) and prints
nothing until the end; then it prints the video path and the score (`lap=True departures=0 ...` = a clean lap).
Open the video by double-clicking it.

The same with a model of our real car on our track (measured from overhead videos, D37):
```
python run.py sim --track track1 --car real --pilot real --speed 30
```
The changed options appear in the file name (`demo_track1_realcar_realpilot_s30_seed1.mp4`).
This lap is not clean yet: `lap=False departures=2` (MEASURED 2026-12-13, seed 1).

| Option | Meaning |
|---|---|
| `--speed` | maximum speed in % (default 15) |
| `--track` | `k6` (default), `road1`, `road2`, `track1` |
| `--car` | `stock` (default) or `real` (the measured car) |
| `--pilot` | `default` or `real` (the pilot's real-car settings) |
| `--throttle-max` | throttle byte at speed 100 %, hex (with `--car real`, default `0x96`) |
| `--delay-ms`, `--turn-loss` | change the simulated car's delay and speed loss in turns |
| `--dead-zone`, `--turn-gas` | change the pilot's steering dead-zone compensation and its throttle boost in turns |

`python -m src.world.sim.bench` scores the pilot over 5 seeds (see [Benchmark](docs/benchmark.md)); it takes much longer.

### Overlay on a recorded FPV video
Download the FPV videos (link under [Data](#data-drive-links)) into a new folder `data/videos/`, then:
```
python -m src.pilot.overlay_video
```
The overlay videos and a per-frame CSV are written to `outputs/overlay/`.

### The real car
Try first without the car. This runs a race in the simulator and writes the two videos and the CSV to `outputs/dry/`:
```
python run.py race --source sim --speed 30 --out outputs/dry
```

1. Connect the laptop to the car's WiFi. Keep one person ready to catch the car: if the link drops it may keep driving.
2. Race: `python run.py race --source car --speed 20`
3. Stop by hand with Ctrl+C, **once**.

A's real-car settings: `python run.py race --source car --pilot real --speed 30 --throttle-max 0xA0` (optional: `--turn-gas 65`,
more throttle at full lock). `run.py` refuses `--pilot real` on the car without `--throttle-max 0xA0`, with `--speed` under 26,
or with `--dead-zone` (they break the profile).

After a run that left the road, find where and why from its original video and CSV (nothing is sent to the car):
`python -m src.world.locate_failure outputs/races/<date>_<name>/<date>_<name>_original.mp4 --csv outputs/races/<date>_<name>/<date>_<name>.csv --speed 30 --turn-gas 65`.
Use the same `--speed` and `--turn-gas` as the run. It prints the segments (line lost, full lock), a verdict and 3 pictures.

Each race gets its own folder `outputs/races/<date>_<name>/`: the original video, the overlay video, a CSV
(`time, frame, wheel, speed`), a telemetry CSV and a meta JSON (the settings of the run).
Before the first run read [car day](docs/world/car_day.md). `python run.py race --help` lists all the options.

### Project layout
| Folder | Contents |
|---|---|
| `src/pilot/` | camera image in, wheel and speed out |
| `src/world/` | simulator (`sim/`), real-car link, race recording |
| `src/common/` | the contract between the two |
| `tests/` | pytest tests |
| `docs/` | requirements, design, tests, decisions |

## Data (Drive links)
- FPV videos: TODO (link)
- Race videos: TODO (link). The race CSV files are in `outputs/races/` (one folder per race).

## Docs
- Start here: [Status](docs/status.md) · [CONTRIBUTING](CONTRIBUTING.md) (who owns what, git routine)
- What and why: [Requirements](docs/requirements.md) · [SRS](docs/srs.md) · [Use cases](docs/use_cases.md) · [SoW](docs/sow.md) · [Decisions](docs/decisions.md)
- How: [SDD](docs/sdd.md) · [Contract](contract.md) · [Simulation review](docs/world/simulation_review.md)
- Checks: [Test plan](docs/test_plan.md) · [Benchmark](docs/benchmark.md)
- How we use AI: [AI_USAGE](AI_USAGE.md)

## Results

**Simulator** (MEASURED 2026-12-13, K6 track, stock car, default pilot, seed 1 only):

| Max speed | Lap time | Departures | Checkpoints |
|---|---|---|---|
| 15 % | 57.25 s | 0 | 15 / 15 |
| 30 % | 39.45 s | 0 | 15 / 15 |

**Real car** (on our own hand-drawn track, not the lecturer's; details in [Benchmark](docs/benchmark.md)):
- 2026-12-09: 60 s with no exit, about 2 laps (laps ESTIMATE from the CSV and video), with an earlier version of the code.
- Faster settings tried after that left the road. The simulator's real-car model is being used to find out why; it is
  not yet confirmed to match the car.

**Not done yet:** the smartphone web app, and a full lap on the lecturer's track with the current code.
