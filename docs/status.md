# Status

## What this file is
A short "where are we" page for both of us and for our AI assistants. `git log` already shows what changed;
this file adds what git cannot: where we stand, who is on what, and what comes next.
Read it first when you start a session. A = PILOT, B = WORLD (see [CONTRIBUTING](../CONTRIBUTING.md)).

## How to update
- Update it when you finish a task, or after a few pushes. Not only at the end of the day.
- Edit only your own rows (A = PILOT, B = WORLD). To change a shared row, tell the other one first.
- One line per item: date, who, what. Keep the file short (about 40 lines): when Done grows, delete the oldest
  lines (git history keeps them).
- Not here: agreed decisions go to [decisions](decisions.md); questions for the lecturer go to
  [SRS](srs.md) Appendix B.

## Done
| Date | Who | What |
|---|---|---|
| 2026-12-02 | A | Lane detection and overlay prototype (prerequisite a); lane-following controller and `LanePilot` in `src/pilot/` |
| 2026-12-02 | B | README slimmed; `decisions.md` cut to the 12 agreed decisions; CONTRIBUTING rule on changing decisions softened |
| 2026-12-02 | B | SRS written and pushed (`docs/srs.md`: 16 FR, 8 NFR, open items in Appendix B) |
| 2026-12-02 | B | Simulator review started (To-Do 3): tried Donkey and tinycarlo on Windows. Neither matches our two tracks; not written up yet |

## Next
| Who | What |
|---|---|
| B | Decide which track is used in the class race; get a top-down image or the size of each track |
| B | Write `docs/world/simulation_review.md`, then the simulator (To-Do 4) |
| B | `docs/sdd.md`, `docs/use_cases.md`, `docs/testing.md` |
| A | (A fills in) |
| Both | Fix D1/D2 wording: the center line is white on the colored mat, black on the white board |
| Both | Review `src/common/contract.py` together, then freeze it |
