"""Dash memory: work out how the car moved from the dashes it sees in two frames, and carry the last line along,
so that it can be followed for a short time when the dashes are gone. No commands are used: a hand push works too."""

from __future__ import annotations

import math

import numpy as np

Node = tuple[float, float]  # (forward_cm, right_cm) from the camera
MATCH_SPACINGS = 0.4  # a dash is the same one if it is this close to where the last motion puts it (ESTIMATE)
KEEP_S = 0.6  # the remembered line, and the last motion, are trusted this long (ESTIMATE)


def _fit(before: np.ndarray, after: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Rotation and shift with after = R @ before + t (least squares, rigid)."""
    cb, ca = before.mean(axis=0), after.mean(axis=0)
    h = (before - cb).T @ (after - ca)
    angle = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
    r = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
    return r, ca - r @ cb


class DashMemory:
    """update() once per frame with every dash seen; give `chain` when the line was found. path() = the line now."""

    def __init__(self, spacing_cm: float) -> None:
        self.spacing_cm = spacing_cm
        self.reset()

    def reset(self) -> None:
        self.age_s = math.inf  # seconds since a line was stored
        self.turn_deg = 0.0  # how much the car turned in the last frame (+ = right)
        self._t_last: float | None = None
        self._rate = np.zeros(3)  # last motion per second: floor rotation (rad), shift forward and right (cm)
        self._known = np.zeros((0, 2))  # dashes of the previous frame
        self._line = np.zeros((0, 2))
        self._line_t = -math.inf
        self._r, self._t = np.eye(2), np.zeros(2)  # motion since the last frame: p_now = R @ p_before + t
        self._matched_t = -math.inf

    def update(self, dashes: list[Node], t: float, chain: list[Node] | None = None) -> None:
        now = np.array(dashes, dtype=float).reshape(-1, 2)
        dt = 0.0 if self._t_last is None else max(0.0, t - self._t_last)
        self._t_last = t
        self._set_motion(self._rate * dt)  # expected motion for the time that really passed
        before, after = self._match(now)
        if len(before) >= 2:
            r, shift = _fit(before, after)
            if len(before) >= 3:  # drop the worst match (a badly measured dash) and fit again
                error = np.linalg.norm(before @ r.T + shift - after, axis=1)
                keep = np.argsort(error)[:-1]
                r, shift = _fit(before[keep], after[keep])
            self._r, self._t, self._matched_t = r, shift, t
            if dt > 0:
                self._rate = np.array([math.atan2(r[1, 0], r[0, 0]), shift[0], shift[1]]) / dt
        elif len(now) >= 3 and len(self._known) >= 3:  # many dashes, none where expected: the car was moved
            self._line = np.zeros((0, 2))
            self._rate = np.zeros(3)
            self._set_motion(self._rate)
        elif t - self._matched_t > KEEP_S:
            self._rate = np.zeros(3)
            self._set_motion(self._rate)
        self.turn_deg = -math.degrees(math.atan2(self._r[1, 0], self._r[0, 0]))  # the floor turns against the car
        if chain:
            self._line, self._line_t = np.array(chain, dtype=float), t
        else:
            self._line = self._line @ self._r.T + self._t
        self._known = now if len(now) else self._known @ self._r.T + self._t
        self.age_s = t - self._line_t

    def _set_motion(self, step: np.ndarray) -> None:
        angle = float(step[0])
        self._r = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
        self._t = step[1:].copy()

    def _match(self, now: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Pairs (dash before, dash now), each dash used once, closest pairs first."""
        if not len(now) or not len(self._known):
            return now[:0], now[:0]
        predicted = self._known @ self._r.T + self._t
        d = np.linalg.norm(predicted[:, None, :] - now[None, :, :], axis=2)
        pairs, used_i, used_j = [], set(), set()
        for i, j in zip(*np.unravel_index(np.argsort(d, axis=None), d.shape)):
            if d[i, j] > MATCH_SPACINGS * self.spacing_cm:
                break
            if i not in used_i and j not in used_j:
                pairs.append((i, j))
                used_i.add(i)
                used_j.add(j)
        return self._known[[i for i, _ in pairs]], now[[j for _, j in pairs]]

    def path(self) -> list[Node]:
        """The remembered line in the car's floor coordinates, near to far; empty when too old or behind."""
        if self.age_s > KEEP_S:
            return []
        return [(float(f), float(r)) for f, r in self._line if f > 0]
