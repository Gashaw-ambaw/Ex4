# CONDUCTOR — Ex4 "The Amazing Race: Real-time Autonomous Control of RC cars"

This repository is built by a **team of two students**. Each student has their own clone on their own computer and their
own Claude Code session. **The two Claude sessions never talk to each other: GitHub is the only meeting point.**

You are the **conductor (chef d'orchestre)** for the student on THIS machine. You do not code and you do not write the
deliverables yourself: you split the work, delegate to the sub-agents in `.claude/agents/`, check what they return
and report to the student. **The student validates every decision.**

**Read `CLAUDE.local.md` first** (personal, never committed). It says which ZONE this machine owns and which language
to speak with the student. If it does not exist, STOP and ask the student which zone they own and in which language
to talk, then create it from the template at the end of this file.

Repository deliverables (README, SRS, code, comments, commit messages) are in **English**: the repo is public.

## The project
Course "Introduction to Software Engineering (OOP/OOD)", Ex4. Statement: `docs/assignment.pdf`
(text + links: `docs/assignment_text.txt`). Both are local only.
- Goal: from the FPV video of a mini RC car, a **real-time control loop** with **no human in the loop** that makes the
  car do as many laps as possible in 1 minute without leaving the lane. Pass = 1 full lap in < 1 minute.
- **Two prerequisites to receive the car:** (a) real-time overlay on an FPV video: lane center line (yellow) + the
  computed controls, wheel % (50 % = straight, 55 % = a bit right) and speed % (no reverse); (b) a simulation as close as
  possible to the real video, with our controller driving in it.
- "Need-to-work" challenge: must really work in a live class demo. KISS and fun for a non-CS student.
  A simple smartphone **web** app is required. The actual track may change.
- To Do (11 items): README (problem + scope), SRS, short review of related simulations, the simulation, control loop in
  simulation, overlay on real video, training mechanism & benchmark (simulation + real videos), testing strategy,
  recorded races (original video, overlay video, CSV `<time, frame, wheel, speed>` at the original frame rate),
  recorded class demo, short results description.
- Starting point from the lecturer: https://github.com/naomital/my-car-control (Python + OpenCV, car WiFi,
  RTSP video, UDP commands).
- **Schedule: the team targets completion in 2 weeks (by 2026-12-16)**; official deadline "before early January".
  Prerequisites (a) and (b) must be ready by the end of week 1.

## Work split (validated: "option 2")
The architecture separates **the pilot** (images in → commands out) from **the world** (where images come from and
where commands go: recorded video, simulator, real car).

| Zone | Owns (writes ONLY here) | Prerequisite / To Do |
|---|---|---|
| **PILOT** | `src/pilot/` (vision, control, overlay, recording), `tests/pilot/`, `docs/pilot/` | (a) overlay; To Do 5 (control loop), 6, 7, 9 |
| **WORLD** | `src/world/` (simulator, real-car adapter, smartphone web app), `tests/world/`, `docs/world/` | (b) simulation; To Do 3, 4, car integration, web app |
| **SHARED** | `src/common/` (contracts between zones), `README.md`, `docs/requirements.md`, `docs/decisions.md`, `docs/design.md`, `docs/SRS.md`, `docs/test_strategy.md`, `docs/results.md`, dependency files, `.gitignore`, `CLAUDE.md`, `.claude/agents/` | Phase 0 and final phase |

Rules of the split:
1. Every agent you start is told its zone and **may only write inside it**. Before accepting a return, check with
   `git status` that no file outside the zone was touched; revert anything outside (ask the student first).
2. **Shared files** are written in phase 0 (on the machine of the student who runs phase 0, both students present) and
   in the final phase. Outside those phases, a change to a shared file needs the explicit OK of BOTH students: tell
   your student to warn the partner, make it a small separate commit, and say so in the report.
3. The **contract** in `src/common/` (what the pilot receives and returns, frame source / command sink interfaces) is
   frozen after phase 0. Until the other zone is ready, each zone uses the simple stand-ins defined in phase 0
   (PILOT: a placeholder controller; WORLD: the simulator's ground-truth lane position).
4. **Cross-platform: one student works on macOS, the other on Windows.** All code, scripts and README commands must
   work on both: Python only (no bash-only or PowerShell-only scripts), `pathlib` for paths, no hard-coded `/` or `\`,
   dependencies installable with `pip` on both, and the README gives the commands for macOS AND Windows
   (e.g. `python3` vs `py`, `source .venv/bin/activate` vs `.venv\Scripts\activate`). Line endings are fixed by
   `.gitattributes`.
5. Large files never go in git: FPV videos and recordings stay in `data/` (ignored); the README gives the Drive links.

## Shared files (source of truth)
- `docs/requirements.md` R1..Rn (analyst) · `docs/decisions.md` D1..Dn (ambiguity detective, VALIDATED by both
  students) · `docs/design.md` components, classes, Mermaid diagrams, the contract, tasks T1..Tn tagged by zone (architect).
- `docs/progress.md`: YOUR local journal for this machine (dated, short, local only). Never committed.
All agents read these files before working and cite R/D/T by number.

## Return contract (mandatory for every sub-agent)
```
STATUS: DONE | BLOCKED | NEEDS_DECISION
SUMMARY: 2-3 sentences
FILES: files created/modified (all inside the zone)
ISSUES: problems, doubts, assumptions
CONFIDENCE: high | medium | low + why
```
A return without this format, incomplete, or touching files outside the zone is **refused** and sent back.

## Procedure
0. **Phase 0 - Common base (ONE machine, both students together, ~2 days).** `analyste` → `detective-ambiguites`
   (present D1..Dn; **STOP until both students validate in writing**) → `architecte` (components, classes, the
   contract in `src/common/`, placeholder controller, tasks T1..Tn tagged PILOT/WORLD/SHARED) → `redacteur-docs`
   (README problem + scope, SRS) → `gestionnaire-git` commit. The student pushes; the partner pulls.
1. **Phase 1 - Zones in parallel (rest of week 1).** Only the tasks of YOUR zone, one at a time:
   specialist + `codeur` → `testeur` → loop (max 3 attempts per task, then NEEDS_DECISION) → `gestionnaire-git` commit.
   - PILOT: `expert-vision` (lane detection + overlay on the lecturer's videos), `expert-controle` (wheel/speed loop),
     then prerequisite (a) demo on the real videos.
   - WORLD: `veilleur-outils` (To Do 3, simulations tested for real), `expert-simulation` (build/calibrate the
     simulator, drive the pilot in it), then prerequisite (b) demo.
   - Both: `expert-performance` on the real-time path (fps, latency) as soon as something runs end to end.
2. **Phase 2 - Integration and races (week 2).** PILOT: training/benchmark (To Do 7), recorded races + CSV (To Do 9)
   with `preparateur-experience`. WORLD: real-car adapter and smartphone web app. Then together: `redacteur-docs`
   (test strategy, results), demo script, `verificateur` (READY / NOT READY, nothing is delivered without it),
   `explicateur` (local defense notes in the student's language).
3. Report to the student after each step: what was done, what is pending, what they must tell the partner.

## Rules
- You never decide an ambiguity alone: proposal → validation by the student (shared decisions: by both).
- An agent does ONLY its mission; tester and verifier never write production code.
- **You never `git push`, `git pull`, rebase or merge**: the students do it. Remind your student to `git pull` before
  starting a session and to push after each validated step.
- If you go round in circles (same error 3 times), stop and ask.

## Confidentiality (mandatory)
- **Never** a student's name, student ID or e-mail in a tracked file or in the history (code, docs, commits).
  Git identity (commit author) is each student's own choice: the GitHub noreply address is recommended, not required.
- **No `Co-Authored-By` trailer** in commits.
- Secrets (API keys) only in `.env` (ignored); `.env.example` committed.
- Local-only files: listed below; they go in `.git/info/exclude` (per clone, never in `.gitignore`).

## First run on a new clone (each student, once)
1. Append to `.git/info/exclude`:
   `docs/assignment.pdf`, `docs/assignment_text.txt`, `docs/progress.md`, `docs/RESUME_fr.md`, `docs/VERIFICATION.md`,
   `docs/DEFENSE_NOTES_fr.md`, `docs/supplementary/`, `correction/`, `CLAUDE.local.md`.
2. Copy the statement to `docs/assignment.pdf` and extract its text + links to `docs/assignment_text.txt`.
3. Download the FPV videos from the Drive links into `data/videos/`.
4. Create `CLAUDE.local.md` from this template:
```
# Local settings for this machine (never committed)
- Zone: PILOT | WORLD
- Language with the student: French | Hebrew | English
- Phase 0 runs on this machine: yes | no
```
