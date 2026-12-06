# AI usage

Each teammate adds own rows when a step ends. Who = A or B only (no names). The "What I did" column is written by the human.

| Date | Who | Tool | What I asked | What the AI did | What I did (checked, changed) | Commit |
|---|---|---|---|---|---|---|
| 2026-12-03 to 2026-12-05 | B | Claude Code | Build an OpenCV simulator of the K6 mat and move it into the repo with tests | Wrote the simulator (params, vehicle, renderer, track, lap, loop, contract adapters) and 39 tests, plus the simulation review | TODO (B fills in: what I checked and changed) | ec22026..12a924b |
| 2026-12-06 | B | Claude Code | Check which documents the lectures require, index the lectures, then write the test plan | Indexed the lectures (local, not in git), wrote `docs/test_plan.md`, updated links, ran doc-reviewer and fixed its cheap findings | TODO (B fills in: what I checked and changed) | 57153c8 |
| 2026-12-06 | B | Claude Code | Plan and write `docs/benchmark.md` (metric, fixed seeds, tuning instead of training) | Read the assignment, lecture notes, SRS and simulator code; asked guiding questions; wrote the benchmark with a proposed metric; ran doc-reviewer and fixed its findings; updated B.4, TC-15 and the SOW row | Chose the metric with Claude: success = full lap, 0 departures, under 60 s; count departures and time off the road; no separate "return to road" test (KISS); left B.1 for the lecturer. Checked doc-reviewer's findings against the code, accepted all but its request for dates and owners (no source). Approved the edits to `srs.md`, `test_plan.md` and `sow.md`. | 9c9fdd6..741c68d |
