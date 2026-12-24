# Race CSV (PILOT) — `time,frame,wheel,speed`

Scope: the race CSV of FR-13 / D4 / D22. Code: `src/pilot/race_csv.py` (`CsvCommandSink`, a
`CommandSink` of the contract). Tests: `tests/pilot/test_race_csv.py`.

## Format

- One file per race: `<out_dir>/<name>.csv`; in a race, `outputs/races/<date>_<name>/<date>_<name>.csv`
  (D22, same folder and base name as the two race videos).
- Header exactly `time,frame,wheel,speed`, then one row per frame of the **original** video:
  - `time`: timestamp of the frame in seconds since the start of the stream, 3 decimals;
  - `frame`: index of the frame in the original stream (0, 1, 2, ... without gaps);
  - `wheel`, `speed`: the command in percent, integers (50 = straight, 0 = stopped).
- No debug columns (FR-14 is optional; the per-frame debug data of the overlay tool is in
  `outputs/overlay/<name>_frames.csv`).
- Written as the race runs, flushed after every processed frame: Ctrl+C or a crash leaves a
  readable file with all rows so far.

## Skipped frames (D4, D7)

The loop processes only the newest frame (D7). The frames dropped just before it are listed in
`frame.skipped_timestamps`. For each processed frame the sink writes:

1. one row per skipped timestamp, in order, with `frame = frame.index - len(skipped) + i` and the
   **command in force** at that moment, i.e. the last command sent (STOP = `50,0` before the first one);
2. then the row of the processed frame with its new command.

So the CSV has as many rows as the original video recorded by `RaceRecorder` (which writes
`1 + len(skipped)` images per step). Checked by the end-to-end test and by a 200-frame simulator race
(200 rows = 200 video frames). The simulator never skips frames; the real-car source does
(`frame.index` counts every camera frame, the skipped ones are exactly the indices in the gap).

`close()` can be called twice. `send()` after `close()` is ignored on purpose: a log must never stop a
race or the STOP of the car.

## The line to add in `run.py` (WORLD)

In `run_race_cmd`, replace the comment `# Later: + A's CSV sink in sinks (D22).` with:

```python
    from src.pilot.race_csv import CsvCommandSink
    sinks.append(CsvCommandSink(folder, name))  # folder: this race's own folder, name: its base name
```

(Put it after the car/simulator sink: `run_race` closes the sinks in order, so the car still gets
STOP first.) Optionally print `sinks[-1].path` with the two video paths.
