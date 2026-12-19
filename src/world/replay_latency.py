"""Offline check: replay a race video through A's real pilot with a different latency_s and see when it turns in.
Usage: python -m src.world.replay_latency VIDEO [--csv CSV] [--latency 0.42 0.7 1.0 1.1] [--turn-gas 50] [--speed 26] [--first 60 --last 118]"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

START_SKIP = 40  # frames: the car is still starting, a low wheel there is not a turn-in
WINDOW_FIRST, WINDOW_LAST = 60, 118  # frames before the corner where the car left the road in the 2026-12-19 races (about 2.4-4.7 s)


def make_pilot(latency_s: float, turn_gas: float | None = None, speed: int = 26):
    """A's real-car pilot with another latency_s. Only this pilot object changes, never A's settings in the repo."""
    import run

    pilot = run.car_pilot("real", turn_gas, None)
    pilot.set_max_speed(speed)
    object.__setattr__(pilot.controller.config, "latency_s", latency_s)  # the config may be frozen: set it on this object only
    return pilot


def first_at_or_below(wheels: list[int], limit: int) -> int | None:
    """First frame after the start where the wheel is at or below the limit (0 = full left)."""
    return next((i for i, w in enumerate(wheels) if i > START_SKIP and w <= limit), None)


def summarize(rows, first: int = WINDOW_FIRST, last: int = WINDOW_LAST) -> dict:
    """First turn-in frames (wheel <= 30 and <= 10), and in the window [first, last): share of frames with the line seen, SEARCH frames."""
    window = rows[first:last]
    wheels = [r.wheel for r in rows]
    return {
        "first_30": first_at_or_below(wheels, 30),
        "first_10": first_at_or_below(wheels, 10),
        "seen": sum(r.line_found for r in window) / len(window) if window else 0.0,
        "search": sum(r.state == "SEARCH" for r in window),
        "frames": len(window),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Replay a race video with different latency_s values (open loop, nothing is sent anywhere).")
    parser.add_argument("video", type=Path, help="the race's *_original.mp4")
    parser.add_argument("--csv", type=Path, default=None, help="the same race's CSV: prints when the live run turned in")
    parser.add_argument("--latency", type=float, nargs="+", default=[0.42, 0.7, 1.0, 1.1], help="latency_s values to try (A's setting is 0.42)")
    parser.add_argument("--turn-gas", type=float, default=50, help="the live run's --turn-gas")
    parser.add_argument("--speed", type=int, default=26, help="the live run's --speed")
    parser.add_argument("--first", type=int, default=WINDOW_FIRST)
    parser.add_argument("--last", type=int, default=WINDOW_LAST)
    args = parser.parse_args(argv)
    from src.world.locate_failure import replay

    for latency in args.latency:
        rows, _ = replay(args.video, make_pilot(latency, args.turn_gas, args.speed))
        s = summarize(rows, args.first, args.last)
        print(f"latency_s {latency}: wheel<=30 at frame {s['first_30']}, <=10 at frame {s['first_10']}; "
              f"line seen in frames {args.first}-{args.last - 1}: {s['seen']:.0%}; SEARCH {s['search']} of {s['frames']}")
    if args.csv:
        live = [int(r["wheel"]) for r in csv.DictReader(open(args.csv, newline=""))]
        print(f"live run: wheel<=30 at frame {first_at_or_below(live, 30)}, <=10 at frame {first_at_or_below(live, 10)}")
    print("Limit: open loop. The car is where the live run put it; this shows when the pilot would ask for the turn, not what another drive would do.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
