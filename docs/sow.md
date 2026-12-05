# Statement of Work (SoW)

Purpose: what we deliver, when, and how each deliverable is accepted. Problem and scope are in the [README](../README.md); what the system must do is in the [SRS](srs.md).

## 1 Objectives
- Pass: one full loop in under 60 s (assignment, G1) without leaving the lane.
- Goal: as many loops as possible in 60 s (assignment, G3).
- The car is driven only from its FPV video, with no human in the loop.

## 2 Deliverables and acceptance criteria
"(n)" is the To Do number in the assignment. FR/NFR are in the [SRS](srs.md), TC in [testing](testing.md) (not yet written).
"Blocked by B.n" = an open item in SRS Appendix B: the check cannot be run until it is answered.

| # | Deliverable (To Do) | Where | Accepted when |
|---|---|---|---|
| 1 | Repository, problem and scope (1) | README | Problem and Scope sections exist |
| 2 | SRS (2) | docs/srs.md | every FR/NFR has a test or "Gap"; blocked by testing.md |
| 3 | Simulation review (3) | docs/world/simulation_review.md | the chosen simulator and why are stated |
| 4 | Simulator close to the real video (4) | src/world/sim/ | NFR-07; blocked by B.3 (no measure yet) |
| 5 | Control loop in the simulator (5) | src/, run.py | FR-10, NFR-03; blocked by B.1 (what is a lane departure) |
| 6 | Overlay on real FPV video (6) | src/pilot/ | FR-07, FR-08, FR-09 |
| 7 | Training and benchmark (7) | docs/benchmark.md | FR-15; blocked by B.4 (no metric yet) |
| 8 | Testing strategy (8) | docs/testing.md | every TC the SRS names exists; not yet written |
| 9 | Races: original video, overlay video, CSV (9) | Drive link, outputs/races/ | FR-11, FR-12, FR-13; blocked by B.5 (loop counting) |
| 10 | Recorded demo in class (10) | recording | one loop live in under 60 s (assignment), NFR-03; blocked by B.1, B.5 |
| 11 | Conclusion (11) | README, Results | numbers MEASURED, with their source |
| 12 | Smartphone web app (Req 2) | src/world/ | FR-16; blocked by B.2 (how the phone connects) |

## 3 In and out of scope
See README, Scope.

## 4 Milestones
Team target: everything by 2026-12-16.

| Phase | What | Until (ESTIMATE) |
|---|---|---|
| P1 | Prerequisite (b): simulator and control loop | 2026-12-08 |
| P2 | Documents | 2026-12-11 |
| P3 | Real car (at risk: it comes only after (a) and (b)) | 2026-12-13 |
| P4 | Smartphone web app | 2026-12-14 |
| P5 | Races, recording, README results | 2026-12-16 |

## 5 Assumptions and roles
- Roles: Teammate A = PILOT, Teammate B = WORLD. See [CONTRIBUTING](../CONTRIBUTING.md).
- We get the car only after showing prerequisites (a) and (b) to the course staff.
- On the car's WiFi the laptop has no Internet: nothing in the live loop needs it.
- The official deadline is unknown (only "before early January").
