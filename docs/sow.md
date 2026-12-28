# Statement of Work (SoW)

Purpose: what we deliver, when, and how each deliverable is accepted. Problem and scope are in the [README](../README.md); what the system must do is in the [SRS](srs.md).

## 1 Objectives
- Pass: one full loop in under 60 s (assignment, G1) without leaving the lane.
- Goal: as many loops as possible in 60 s (assignment, G3).
- The car is driven only from its FPV video, with no human in the loop.

## 2 Deliverables and acceptance criteria
"(n)" is the To Do number in the assignment. FR/NFR are in the [SRS](srs.md), TC in [test plan](test_plan.md).
"Open: B.n" = an open item in SRS Appendix B. Results of the checks are in the test plan.

| # | Deliverable (To Do) | Where | Accepted when |
|---|---|---|---|
| 1 | Repository, problem and scope (1) | README | Problem and Scope sections exist |
| 2 | SRS (2) | docs/srs.md | every FR/NFR has a TC in the test plan or "Gap" |
| 3 | Simulation review (3) | docs/world/simulation_review.md | the chosen simulator and why are stated |
| 4 | Simulator close to the real video (4) | src/world/sim/ | NFR-07; open: B.3 (no measure yet) |
| 5 | Control loop in the simulator (5) | src/, run.py | FR-10, NFR-03 |
| 6 | Overlay on real FPV video (6) | src/pilot/ | FR-07, FR-08, FR-09 |
| 7 | Training and benchmark (7) | docs/benchmark.md | FR-15; the metric is agreed by both of us, not confirmed by the lecturer (B.4) |
| 8 | Testing strategy (8) | docs/test_plan.md | every TC the SRS names is in the table (TC-01 to TC-33) |
| 9 | Races: original video, overlay video, CSV (9) | CSV: outputs/races/; videos: Drive link | FR-11, FR-12, FR-13 (TC-30) |
| 10 | Recorded demo in class (10) | videos/ | one loop live in under 60 s (assignment), NFR-03 (TC-31); open: who counts the loops (B.5) |
| 11 | Conclusion (11) | README, Results | numbers MEASURED, with their source |
| 12 | Smartphone web app (Req 2) | src/world/ | FR-16; open: B.2 (how the phone connects) |

## 3 In and out of scope
See README, Scope.

## 4 Milestones
Submission: 2026-12-29, 00:00. The first team target was 2026-12-16; the phone app, the demo and the conclusion moved past it.

| Phase | What | Planned until | State (2026-12-28) |
|---|---|---|---|
| P1 | Prerequisites (a) overlay, (b) simulator and control loop | 2026-12-08 | done |
| P2 | Documents | 2026-12-11 | done, updated until submission |
| P3 | Real car | 2026-12-13 | done, first car day 2026-12-09 |
| P4 | Smartphone web app | 2026-12-14 | done in the simulator, tried on a real iPhone; not tried with the car |
| P5 | Races, recording, README results | 2026-12-16 | races done on our own track (2026-12-27); demo recorded at home (2026-12-28, `videos/`); open: demo in class, races in TA sessions and class (G3, dates not written here) |

## 5 Assumptions and roles
- Roles: Teammate A = PILOT, Teammate B = WORLD (see [SDD](sdd.md)). In the last part A builds the phone app, and B, who has the car, also tunes the pilot.
- We got the car only after prerequisites (a) and (b); the first car day was 2026-12-09.
- On the car's WiFi the laptop has no Internet: nothing in the live loop needs it.
- Submission: 2026-12-29, 00:00.
