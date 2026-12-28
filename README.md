# Ex4: The Amazing Race
Autonomous lane following for a mini RC car, driven only by its FPV video.

**Demo, one race of 60 seconds on our own track (2026-12-28), the same race in both videos:**
What the car sees, with the yellow line, wheel % and speed % (the first 13 seconds):

![What the car sees](videos/demo_car_pov.gif)

The car from above (one lap):

![The car from above](videos/demo_from_above.gif)

The full race: [what the car sees](videos/demo_car_pov.mp4?raw=true) (8 MB) and [the car from above](videos/demo_from_above.mp4?raw=true)
(4 MB). GitHub does not play these files in the browser: the links download them, then open them with a double click.

Four full laps in 50.7 s, the fifth was not finished when the 60 s ended (counted from the video from above). The videos are
cut to the track only.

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
You need Python 3 (tested with 3.13 on Windows and 3.15 on macOS) and git. Run everything from the repository folder.

| Step | macOS | Windows |
|---|---|---|
| Get the code | `git clone --depth 1 https://github.com/Gashaw-ambaw/Ex4.git` then `cd Ex4` | same |
| Create the environment | `python3 -m venv .venv` | `py -m venv .venv` |
| Activate it | `source .venv/bin/activate` | PowerShell: `.venv\Scripts\Activate.ps1`<br>Git Bash: `source .venv/Scripts/activate` |
| Install | `pip install -r requirements.txt` | same |
| Check | `pytest` | same |

Keep `--depth 1`: without it, git also downloads about 1.5 GB of old history.

After activating, the command line starts with `(.venv)`. If PowerShell says that running scripts is disabled, run
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` once and activate again. The check takes a few
minutes and ends with `... passed` and no `failed`. If a speed or dashboard test fails on a busy computer, run it again.

## Usage

### Simulator (no car needed)
```
python run.py sim --speed 30
```
It drives one lap of the K6 track and writes `outputs/sim/demo_trial_s30_seed1.mp4`: the camera view with the yellow line,
wheel % and speed %, next to a map from above. It takes about a minute and prints nothing until the end. Then it prints the
video path and the score: `lap=True lap_time_s=28.9 departures=0 ...` is a clean lap. Open the video by double-clicking it.

The same with a model of our real car, on our own track:
```
python run.py sim --track track1 --car real --speed 56 --throttle-max 0xA0 --delay-ms 200
```
This is a clean lap too: `lap=True lap_time_s=13.8 departures=0`. Keep `--delay-ms 200`: it is close to the delay we measured
on the car. Without it the simulator uses an older value, 400 ms, and the car leaves the road.

| Option | Meaning |
|---|---|
| `--speed` | maximum speed in % (default 15) |
| `--track` | `k6` (default), `road1`, `road2`, `track1` |
| `--car` | `stock` (default) or `real` (the measured car) |
| `--pilot` | `trial` (the default, our final pilot), or the older pilot: `default`, or `real` (its real-car settings) |
| `--throttle-max` | throttle byte at speed 100 %, hex (with `--car real`, default `0x96`) |
| `--delay-ms`, `--turn-loss` | change the simulated car's delay and speed loss in turns |
| `--dead-zone`, `--turn-gas` | older pilot only (`trial` refuses them): steering dead-zone compensation, throttle boost in turns |

The changed options appear in the video's file name.

To score the final pilot with 8 random cars in both directions (this takes much longer):
`python -m src.world.sim.random_bench --pilot trial --track road1 --n 8`. See [Benchmark](docs/benchmark.md).

### Overlay on a recorded FPV video
Download the FPV videos (link under [Data](#data-drive-links)) into a new folder `data/videos/`, then:
```
python -m src.pilot.overlay_video
```
The overlay videos and a per-frame CSV are written to `outputs/overlay/`.
This tool uses the older pilot. For one video, add its path at the end of the command.

### The real car
Try first without the car. This runs a race in the simulator and writes the two videos and the CSV to `outputs/dry/`:
```
python run.py race --source sim --speed 30 --out outputs/dry
```

1. Connect the laptop to the car's WiFi. Keep one person ready to catch the car: if the link drops it may keep driving.
2. Race: `python run.py race --source car --speed 56 --throttle-max 0xA0`
3. The car stops by itself after 60 seconds. To stop it earlier, press Ctrl+C **once**.

These are the settings of our final races. `run.py` refuses a lower `--speed` or another `--throttle-max` with this pilot.

Each race gets its own folder `outputs/races/<date>_<name>/`: the original video, the overlay video, a CSV
(`time, frame, wheel, speed`), a telemetry CSV and a meta JSON (the settings of the run).
Before the first run read [car day](docs/world/car_day.md). `python run.py race --help` lists all the options.

### Dashboard and phone
**On the computer:**
```
python run.py dashboard --source sim
```
A web page opens (its text is in Hebrew). It shows what the car sees and decides. The car drives by itself, or you drive with
the W A S D keys. Driving by hand is for testing only, never for a race. The space bar stops the car.
Each drive is saved in `outputs/races/`; add `--no-record` to save nothing.

**On a phone:**
1. Run `python run.py dashboard --source sim --phone --speed 56`. The phone can not go above this `--speed` (15 % if you leave it out).
2. Connect the phone to the same WiFi as the computer.
3. On the phone, open the address printed after `phone, on the same WiFi` (not `127.0.0.1`) and type the code printed there.

If the page does not open, the WiFi may keep devices apart: turn on the phone's hotspot, connect the computer to it and run the
command again (the address changes). If the computer asks whether Python may use the network, allow it. If the port is busy, add `--port 8001`.

The phone shows the camera with the yellow line, wheel % and speed %. It has Start, Stop and a maximum speed. It never steers.
If the phone that pressed Start locks or loses the WiFi, the car is stopped.
With the final pilot the maximum speed on the car stays at 56 %, the lowest value this pilot can drive with; in the simulator it
can be changed.

For the car, use `--source car --speed 56 --throttle-max 0xA0` instead of `--source sim`. Before you close the terminal, always
stop the car with the red button.
**The phone version was tried on a real iPhone with the simulator (Start, and the stop when the phone locks), not yet with the car.**

### Find why the older pilot left the road
`src.world.locate_failure` replays a recorded race and shows where the line was lost. It knows only the older pilot
(`--pilot default` or `real`), so do not use it on races of `trial`: `python -m src.world.locate_failure --help`.

### Project layout
| Folder | Contents |
|---|---|
| `src/pilot/` | camera image in, wheel and speed out |
| `src/world/` | simulator (`sim/`), real-car link, race recording, dashboard (`dashboard/`) |
| `src/common/` | the contract between the two |
| `tests/` | pytest tests |
| `docs/` | requirements, design, tests, decisions |

## Data (Drive links)
- Demo videos: in this repository, `videos/`. All the other videos are on Drive.
- FPV videos: the lecturer's Drive folder, linked in the assignment.
- Our videos: [Drive folder](https://drive.google.com/drive/folders/1GXZWks3lW-YWVXmmT6kikE9V8LrJ47Gj)

| Video | What it shows |
|---|---|
| `simulation_final_pilot_road1` | the final pilot in the simulator, one clean lap in 15.2 s |
| `2026-12-09_essai5` | real car, older pilot, our first 60 s with no exit, about 2 laps |
| `2026-12-14_lect1_voiture2_essai2` | real car, older pilot, on the lecturer's track: about 80 % of a lap, then off the road |

The camera videos of the three final races are `look12_..._track_only`, cut to the track because people were in the picture.

The race CSV files are in `outputs/races/`: one folder per race since 2026-12-24, single files before that.

## Docs
- Results in one page: [Conclusions](docs/conclusions.md)
- What and why: [Requirements](docs/requirements.md) · [SRS](docs/srs.md) · [Use cases](docs/use_cases.md) · [SoW](docs/sow.md) · [Decisions](docs/decisions.md)
- How: [SDD](docs/sdd.md) · [Contract](contract.md) · [Simulation review](docs/world/simulation_review.md)
- Checks: [Test plan](docs/test_plan.md) · [Benchmark](docs/benchmark.md)
- How we use AI: [AI_USAGE](AI_USAGE.md)

## Results
**Real car**, final driving code, 2026-12-27, 60 seconds per race, on **our own hand-drawn track** (70 x 100 cm):

| Race | Laps in 60 s | Car centre left the road |
|---|---|---|
| `look12_back2` | **4.55** | no |
| `look12_fwd4` | **4.01** | no |
| `look12_fwd3` | **3.69** | no |

Laps were counted from a phone video taken from above. The centre of the car stayed on the road, but part of its body crossed
a border line for part of the time (2.8 % in `look12_back2`, 5.2 % in `look12_fwd4`). Not every run that day was clean.

**Simulator**, 2026-12-28, one lap each, no departure: 28.9 s on K6 with the stock car; 13.8 s on `track1` with the model of
our car.

**Not done:**
- The final code has not been run on the lecturer's track.
- The phone page was tried on a real phone with the simulator only, not with the car.
- The demo videos were filmed at home, not in class.

All the runs, also the bad ones: [Benchmark](docs/benchmark.md). What we learned: [Conclusions](docs/conclusions.md).
