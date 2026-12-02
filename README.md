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
TODO (after the first working code). Will give the commands for macOS and Windows.

## Data (Drive links)
- FPV videos: TODO
- Race videos: TODO

## Docs
[CONTRIBUTING](CONTRIBUTING.md) · [Requirements](docs/requirements.md) · [Decisions](docs/decisions.md)

## Results
TODO
