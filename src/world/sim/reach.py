"""Search: can the measured car drive from a start gate to a goal box with its point always more than c cm inside the road?
Usage: python -m src.world.sim.reach <track> <x> <y> <heading> <gx0> <gx1> <gy0> <gy1> <goal_heading> [options, see --help]"""

from __future__ import annotations

import argparse
import math

import cv2
import numpy as np

from .measured_car import MeasuredParams
from .track import Track

# Full-lock turn radius of the measured car, cm: MEASURED by A in an overhead video on A's white sheet (D37, 2026-12-13).
RIGHT_RADIUS_CM = 12.9
LEFT_RADIUS_CM = 15.6
STEP_CM = 1.0  # one search step; a full-lock step turns 3.7-4.4 degrees, more than one heading cell
HEADING_CELLS = 180  # 2 degree heading cells
CELLS_PER_CM = 2  # 0.5 cm position cells
GOAL_HEADING_DEG = 30  # at the goal the heading may be up to this far from the goal heading


def _inside(dist: np.ndarray, ppc: int, x: np.ndarray, y: np.ndarray, clearance_cm: float) -> np.ndarray:
    """True where the point (cm) is on the mask and more than clearance_cm from the nearest off-road pixel."""
    px, py = (x * ppc).astype(int), (y * ppc).astype(int)
    ok = (px >= 0) & (py >= 0) & (px < dist.shape[1]) & (py < dist.shape[0])
    out = np.zeros(x.shape, bool)
    out[ok] = dist[py[ok], px[ok]] > clearance_cm
    return out


def reachable(track_name: str, start: tuple[float, float, float], goal_box: tuple[float, float, float, float],
              goal_heading_deg: float, clearance_cm: float = 0.0, gate_cm: float = 8.0, gate_deg: int = 30,
              turn_scale: float = 1.0, max_len_cm: float = 200.0) -> float | None:
    """Length in cm of the shortest path from the start gate to the goal box, or None if the car cannot get there.

    start = (x_cm, y_cm, heading_deg), goal_box = (x0, x1, y0, y1) in cm. Image angles: 0 = east, 90 = south (y points down).
    The start gate: points up to gate_cm left and right of the start, headings up to gate_deg off, so a rough pose counts.
    Breadth-first search over steps of full right, straight and full left: any path of the car can be approximated by
    switching between these. turn_scale 0.5 = the car turns twice as wide."""
    params = MeasuredParams(seed=1)
    ppc = params.px_per_cm  # 10 pixels per cm in the road mask
    road = Track(params, name=track_name).road
    dist = cv2.distanceTransform(road, cv2.DIST_L2, 5) / ppc  # cm to the nearest off-road pixel; 0 off the road
    h, w = road.shape
    sx, sy, sth = start[0], start[1], math.radians(start[2])
    gx0, gx1, gy0, gy1 = goal_box
    gth = math.radians(goal_heading_deg)
    # Start gate: a point every 0.5 cm across the start heading, a heading every 2 degrees.
    offs = np.arange(-gate_cm, gate_cm + 0.01, 0.5)
    ths = sth + np.radians(np.arange(-gate_deg, gate_deg + 1, 2))
    o, t = np.meshgrid(offs, ths, indexing="ij")
    x, y, th = sx - np.sin(sth) * o.ravel(), sy + np.cos(sth) * o.ravel(), t.ravel()
    keep = _inside(dist, ppc, x, y, clearance_cm)
    x, y, th = x[keep], y[keep], th[keep]
    # Curvature 1/cm in the order full right, straight, full left. + = right turn = the heading grows (y points down).
    kappa = turn_scale * np.array([1 / RIGHT_RADIUS_CM, 0.0, -1 / LEFT_RADIUS_CM])[None, :]
    row = w // ppc * CELLS_PER_CM + 2  # position cells per row; +2 so a mask width that is not whole cm still fits
    visited = np.zeros((h // ppc * CELLS_PER_CM + 2) * row * HEADING_CELLS, bool)
    for step in range(int(max_len_cm / STEP_CM)):
        goal = ((x >= gx0) & (x <= gx1) & (y >= gy0) & (y <= gy1)
                & (np.cos(th - gth) > math.cos(math.radians(GOAL_HEADING_DEG))))
        if goal.any():
            return step * STEP_CM
        # Every state takes one step on each of the 3 curvatures (chord of the arc); the midpoint must be inside too.
        xm = x[:, None] + STEP_CM / 2 * np.cos(th[:, None] + kappa * STEP_CM / 4)
        ym = y[:, None] + STEP_CM / 2 * np.sin(th[:, None] + kappa * STEP_CM / 4)
        x2 = x[:, None] + STEP_CM * np.cos(th[:, None] + kappa * STEP_CM / 2)
        y2 = y[:, None] + STEP_CM * np.sin(th[:, None] + kappa * STEP_CM / 2)
        th2 = th[:, None] + kappa * STEP_CM
        x, y, th, xm, ym = x2.ravel(), y2.ravel(), th2.ravel(), xm.ravel(), ym.ravel()
        ok = _inside(dist, ppc, x, y, clearance_cm) & _inside(dist, ppc, xm, ym, clearance_cm)
        x, y, th = x[ok], y[ok], th[ok]
        # Keep one exact state per 0.5 cm x 2 degree cell, and only cells not reached before: this keeps the search small.
        cell = (((y * CELLS_PER_CM).astype(int) * row + (x * CELLS_PER_CM).astype(int)) * HEADING_CELLS
                + ((np.mod(th, 2 * math.pi) / (2 * math.pi) * HEADING_CELLS).astype(int) % HEADING_CELLS))
        cell, idx = np.unique(cell, return_index=True)
        new = ~visited[cell]
        visited[cell[new]] = True
        x, y, th = x[idx[new]], y[idx[new]], th[idx[new]]
        if len(x) == 0:
            return None
    return None


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Can the measured car drive from a start gate to a goal box inside the road?")
    parser.add_argument("track", help="track name, e.g. track1")
    for name, what in (("x", "start x, cm"), ("y", "start y, cm"), ("heading", "start heading, degrees (0 east, 90 south)"),
                       ("gx0", "goal box left, cm"), ("gx1", "goal box right, cm"), ("gy0", "goal box top, cm"),
                       ("gy1", "goal box bottom, cm"), ("goal_heading", "goal heading, degrees (30 degrees either side count)")):
        parser.add_argument(name, type=float, help=what)
    parser.add_argument("--clearance", type=float, default=0.0, help="cm the car's point must stay inside the road edge")
    parser.add_argument("--gate", type=float, default=8.0, help="start points up to this many cm left and right")
    parser.add_argument("--gate-deg", type=int, default=30, help="start headings up to this many degrees off")
    parser.add_argument("--scale", type=float, default=1.0, help="turn this many times tighter (0.5 = twice as wide)")
    a = parser.parse_args(argv)
    got = reachable(a.track, (a.x, a.y, a.heading), (a.gx0, a.gx1, a.gy0, a.gy1), a.goal_heading,
                    a.clearance, a.gate, a.gate_deg, a.scale)
    print(f"reachable, path {got:.0f} cm" if got is not None else "NOT reachable")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
