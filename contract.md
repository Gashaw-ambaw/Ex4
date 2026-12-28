# PILOT / WORLD contract

**Status: VALIDATED by both teammates (2026-12-02; `set_max_speed` added 2026-12-28).** Code: [`src/common/contract.py`](src/common/contract.py).
Kept minimal on purpose: it grows only when both teammates agree (small separate commit, code + this page).

- **PILOT** = the driver: **image in → command out** (vision, control, overlay drawing, race CSV).
- **WORLD** = where images come from and where commands go (recorded video, simulator, real car, web app, `run.py`).

## The types

| Type | What it is |
|---|---|
| `Frame` | `image` (H×W×3 `uint8`, BGR), `index` in the original stream (gaps = skipped frames), `timestamp` (s since start), `skipped_timestamps` (dropped frames just before, so the CSV keeps one row per original frame) |
| `Command` | `wheel` 0–100 (0 full left, 50 straight, 100 full right), `speed` 0–100 (no reverse); out of range → `ValueError` |
| `STOP` | `Command(50, 0)` |
| `PilotOutput` | `command`, `path` (yellow line points `(x, y)`, empty if lost), `line_found` |
| `FrameSource` | `latest()` → newest frame not returned before, `None` at end of stream; `close()` |
| `CommandSink` | `send(command, frame)`; `close()` — a sink that moves the car or the simulator sends `STOP` first |
| `Pilot` | `process(frame) -> PilotOutput`; `reset()` before each run; `set_max_speed(percent)`, 0–100: the pilot never asks for more speed than this (exception: the older pilot's turn boost, `--turn-gas`). `run.py` calls it before the run, and the dashboard at each Start. Every pilot in `src/pilot/` has it, but it is not in the abstract class of `contract.py` |

## Loop run by `run.py`

```python
pilot.reset()
while (frame := source.latest()) is not None:
    output = pilot.process(frame)
    for sink in sinks:                 # car or simulator, CSV log
        sink.send(output.command, frame)
# on exit (end, error, Ctrl+C): close every sink first (the car receives STOP), then the source
```

## Who implements what

- **PILOT:** the real `Pilot`, the overlay drawing, the CSV log sink, the recorded-video `FrameSource`
  (needed first, for prerequisite (a)).
- **WORLD:** simulator source + sink, real-car source (RTSP) + sink (UDP, % → car values), web app, `run.py`.
- **Stand-ins:** PILOT tests on the lecturer's recorded videos; WORLD tests the simulator with a dummy pilot
  (always straight, speed 30).
