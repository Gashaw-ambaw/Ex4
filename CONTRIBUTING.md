# Contributing — how the two of us work on this repository

This project is built by a team of two. Each of us has a clone on their own computer (one on **macOS**, one on
**Windows**) and pushes their own commits. GitHub is our only meeting point, so these few rules keep us from
overwriting each other's work.

## 1. Who owns what

The system is split into **the pilot** (camera image in → wheel/speed command out) and **the world** (where images
come from and where commands go: a recorded video, the simulator, or the real car).

| Zone | Owner | Folders | Assignment items |
|---|---|---|---|
| **PILOT** | Teammate A | `src/pilot/`, `tests/pilot/`, `docs/pilot/` | Prerequisite (a) overlay · control loop · training & benchmark · race CSV logs |
| **WORLD** | Teammate B | `src/world/` (simulator in `src/world/sim/`), `tests/world/`, `docs/world/` | Prerequisite (b) simulation · simulation review (`docs/world/simulation_review.md`) · real-car adapter · race video recording · smartphone web app |
| **SHARED** | Both | `src/common/`, `run.py`, `README.md`, `docs/*.md` (top level), `requirements.txt`, `.gitignore`, `.gitattributes`, this file | Problem & scope, SRS, test strategy, decisions, results |

- Each of us edits **only our own zone**. Two people never edit the same file at the same time, so there are no merge
  conflicts.
- **Shared files** change only when we agree: tell the other one first (a message is enough), then make a small,
  separate commit.
- Each shared document has **one main writer**; the other one reviews and comments instead of editing:

| Shared file | Main writer |
|---|---|
| `README.md` (problem, scope, setup, Drive links) | Both (each edits the parts of their zone) |
| `docs/srs.md` | Teammate B |
| `docs/test_plan.md` | Teammate B |
| `contract.md` (the contract in words; frozen, see section 2) | Both — change only by agreement |
| `AI_USAGE.md` (how we use AI) | Both — each adds own rows |
| `run.py` (connects a frame source, the pilot and a command sink) | Teammate B |
| `docs/decisions.md` | Both — add new entries at the end; change or remove an old one only when both of us agree |

## 2. The contract (`src/common/`)

`src/common/` defines what passes between the zones: the lane estimate, the wheel/speed command, and the frame
source / command sink interfaces. [`contract.md`](contract.md) describes it in words. It is written together **before any zone code**, then **frozen**: changing it needs
the OK of both of us, because both zones depend on it.

Until the other zone is ready, each side uses a simple stand-in (PILOT: a placeholder controller; WORLD: the lane
position known by the simulator), so nobody waits for the other.

## 3. Integration: races and the demo

- `run.py` is the single entry point for the simulator, a recorded video and the real car.
- Every race produces three outputs:
  - the original video and the overlay video → shared through the Drive link in the README (never in git);
  - a CSV with `time, frame, wheel, speed` at the original frame rate → `outputs/races/<date>_<name>/<date>_<name>.csv`, committed (with the folder's telemetry CSV and meta JSON).
- The class demo is run together; both of us must be able to start it from a fresh clone using the README alone.

## 4. Daily git routine

```bash
git pull --rebase   # every time you start working
# ... work in your zone, commit small steps with clear messages ...
pytest              # all tests must pass
git push            # after each step that works
```

- Run once on each computer so plain `git pull` also rebases: `git config pull.rebase true`.
- Commit messages in English, one change per commit ("Add lane-center overlay on FPV video").
- If `git push` is refused, run `git pull --rebase` first, then push again.
- Never commit with failing tests.

## 5. Never commit

- **Videos and recordings** (`data/`, `*.mp4`…): too large. Download the FPV videos from the Drive links in the
  README into `data/videos/`. Race videos are shared through a Drive link in the README.
- **Other outputs**: everything in `outputs/` stays local, except the race CSV and JSON files in `outputs/races/`.
- **Secrets**: `.env` (use `.env.example` for the variable names).
- **Personal data**: names, student IDs, e-mail addresses in files.
- Personal tool settings and notes (editor or AI-assistant configuration, `local/`).

## 6. Code that runs on macOS and Windows

- Python for code and scripts (no bash-only or PowerShell-only scripts). The one exception is the smartphone web app:
  it is served by Python (e.g. Flask) and may use a small amount of HTML/JavaScript for the page itself.
- Paths with `pathlib`, never hard-coded `/` or `\`.
- Dependencies in `requirements.txt`, installed with `pip`. Tests use `pytest`.
- The README gives the commands for both systems, e.g.:

| | macOS | Windows |
|---|---|---|
| Create the environment | `python3 -m venv .venv` | `py -m venv .venv` |
| Activate it | `source .venv/bin/activate` | `.venv\Scripts\activate` |
| Install | `pip install -r requirements.txt` | `pip install -r requirements.txt` |
| Run the tests | `pytest` | `pytest` |

Line endings are normalized by `.gitattributes`, so files look the same on both systems.
