# Contributing — how the two of us work on this repository

This project is built by a team of two. Each of us has a clone on their own computer (one on **macOS**, one on
**Windows**) and pushes their own commits. GitHub is our only meeting point, so these few rules keep us from
overwriting each other's work.

## 1. Who owns what

The system is split into **the pilot** (camera image in → wheel/speed command out) and **the world** (where images
come from and where commands go: a recorded video, the simulator, or the real car).

| Zone | Owner | Folders | Assignment items |
|---|---|---|---|
| **PILOT** | Teammate A | `src/pilot/`, `tests/pilot/`, `docs/pilot/` | Prerequisite (a) overlay · control loop · training & benchmark · recorded races + CSV |
| **WORLD** | Teammate B | `src/world/`, `tests/world/`, `docs/world/` | Prerequisite (b) simulation · simulation review · real-car adapter · smartphone web app |
| **SHARED** | Both | `src/common/`, `README.md`, `docs/*.md` (top level), `requirements.txt`, `.gitignore`, `.gitattributes`, this file | Requirements, decisions, design, SRS, test strategy, results |

- Each of us edits **only our own zone**. Two people never edit the same file at the same time, so there are no merge
  conflicts.
- **Shared files** change only when we agree: tell the other one first, then make a small, separate commit.

## 2. The contract (`src/common/`)

`src/common/` defines what passes between the zones: the lane estimate, the wheel/speed command, and the frame
source / command sink interfaces. It is written together at the start and then **frozen**: changing it needs the OK of
both of us, because both zones depend on it.

Until the other zone is ready, each side uses a simple stand-in (PILOT: a placeholder controller; WORLD: the lane
position known by the simulator), so nobody waits for the other.

## 3. Daily git routine

```bash
git pull            # every time you start working
# ... work in your zone, commit small steps with clear messages ...
git push            # after each step that works
```

- Commit messages in English, one change per commit ("Add lane-center overlay on FPV video").
- If `git push` is refused, run `git pull` first, then push again.
- Never commit with failing tests.

## 4. Never commit

- **Videos and recordings** (`data/videos/`, `data/recordings/`, `*.mp4`…): too large. Download the FPV videos from
  the Drive links in the README into `data/videos/`. Race videos are shared through a Drive link in the README.
- **Secrets**: `.env` (use `.env.example` for the variable names).
- **Personal data**: names, student IDs, e-mail addresses in files.
- Personal tool settings and notes (editor or AI-assistant configuration).

## 5. Code that runs on macOS and Windows

- Python only for code and scripts (no bash-only or PowerShell-only scripts).
- Paths with `pathlib`, never hard-coded `/` or `\`.
- Dependencies in `requirements.txt`, installed with `pip`.
- The README gives the commands for both systems, e.g.:

| | macOS | Windows |
|---|---|---|
| Create the environment | `python3 -m venv .venv` | `py -m venv .venv` |
| Activate it | `source .venv/bin/activate` | `.venv\Scripts\activate` |
| Install | `pip install -r requirements.txt` | `pip install -r requirements.txt` |

Line endings are normalized by `.gitattributes`, so files look the same on both systems.
