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
Simulation demo (prerequisite b): `python run.py sim` writes `outputs/sim/demo_s15_seed1.mp4` (options: `--speed`, `--seed`, and for another track or a car like the real one `--track`, `--car real`, `--pilot real`, `--throttle-max`, `--delay-ms`, `--dead-zone`, `--turn-gas`, `--turn-loss`).
Full setup: TODO (after the first working code). The environment commands for macOS and Windows are in [CONTRIBUTING](CONTRIBUTING.md) section 6.

## Data (Drive links)
- FPV videos: TODO
- Race videos: TODO

## Docs
- Start here: [Status](docs/status.md) · [CONTRIBUTING](CONTRIBUTING.md) (who owns what, git routine)
- What and why: [Requirements](docs/requirements.md) · [SRS](docs/srs.md) · [Use cases](docs/use_cases.md) · [SoW](docs/sow.md) · [Decisions](docs/decisions.md)
- How: [SDD](docs/sdd.md) · [Contract](contract.md) · [Simulation review](docs/world/simulation_review.md)
- Checks: [Test plan](docs/test_plan.md) · [Benchmark](docs/benchmark.md)
- How we use AI: [AI_USAGE](AI_USAGE.md)

## Results
TODO
