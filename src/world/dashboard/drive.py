"""Who drives right now and with which command: stopped, the autopilot, or a person with W/A/S/D.
Pure rules, no network and no camera, so every safety rule can be tested."""

from __future__ import annotations

import threading

from src.common import STOP, Command

MODES = ("auto", "manual")
# Seconds without a sign of life from the page before the car is stopped.
MANUAL_SILENCE_S = 0.5  # ESTIMATE: the page reports every 0.1 s
AUTO_SILENCE_S = 1.5  # ESTIMATE: longer, a browser slows the timers of a hidden tab to 1 per second
WHEEL_RATE = 300.0  # wheel points per second while A or D is held (ESTIMATE: full lock in about 0.17 s)

MAX_STEP_S = 0.1  # a slow frame must not turn the wheel to full lock in one jump


class DriveControl:
    """Stopped until start(). Only the page that pressed Start can steer and keep the car alive; any page can stop."""

    def __init__(self, manual_speed: int = 15, auto_speed: int = 100, auto_min: int = 0) -> None:
        # auto_speed: the top of the autopilot's maximum speed (run.py --speed). auto_min: the lowest maximum speed that
        # run.py accepts for this pilot, so no page can choose a setting that the command line would refuse.
        self.lock = threading.RLock()  # the web server and the car loop both use this object
        self.mode = "auto"
        self.running = False
        self.reason = "not started"  # why the car is stopped
        self.drive_number = 0  # counts the starts: one recording folder per start
        self.driver: str | None = None
        self.keys: frozenset[str] = frozenset()
        self.manual_speed = 0
        self.set_manual_speed(manual_speed)
        self.auto_min, self.auto_max = auto_min, auto_speed
        self.auto_speed = auto_speed
        self._heard = 0.0
        self._wheel = 50.0
        self._last: float | None = None

    def set_mode(self, mode: str) -> bool:
        with self.lock:
            if self.running or mode not in MODES:
                return False  # locked while driving: no hand takes over in the middle of an autonomous run
            self.mode = mode
            return True

    def set_manual_speed(self, percent: float) -> None:
        with self.lock:
            self.manual_speed = int(min(100, max(0, percent)))

    def set_auto_speed(self, percent: float) -> None:
        with self.lock:
            self.auto_speed = int(min(self.auto_max, max(self.auto_min, percent)))

    def start(self, driver: str, now: float) -> None:
        with self.lock:
            if self.running:
                return
            self.running, self.reason, self.driver, self._heard = True, "", driver, now
            self.keys, self._wheel, self._last = frozenset(), 50.0, None
            self.drive_number += 1

    def stop(self, reason: str) -> None:
        with self.lock:
            if self.running:
                self.running, self.reason = False, reason
            self.keys = frozenset()

    def heartbeat(self, driver: str, keys, now: float) -> None:
        with self.lock:
            if driver == self.driver:
                self.keys, self._heard = frozenset(keys), now

    def _gas(self) -> bool:
        return "KeyW" in self.keys and "KeyS" not in self.keys  # S = brake (no reverse, R15)

    def check_silence(self, now: float) -> None:
        with self.lock:
            silence = MANUAL_SILENCE_S if self.mode == "manual" else AUTO_SILENCE_S
            if self.running and now - self._heard > silence:
                self.stop("the page stopped answering")

    def coast(self) -> Command | None:
        """In manual without W: the command that takes the throttle off now, the wheel stays. Else None."""
        with self.lock:
            if not self.running or self.mode != "manual" or self._gas():
                return None
            turning = ("KeyA" in self.keys) != ("KeyD" in self.keys)
            return Command(wheel=round(self._wheel) if turning else 50, speed=0)

    def command(self, pilot: Command, now: float) -> Command:
        """The command to send for this frame. `pilot` = what the autopilot wants."""
        with self.lock:
            dt = 0.0 if self._last is None else min(MAX_STEP_S, max(0.0, now - self._last))
            self._last = now
            self.check_silence(now)
            if not self.running:
                return STOP
            if self.mode == "auto":
                return pilot
            keys = self.keys
            turn = ("KeyD" in keys) - ("KeyA" in keys)  # both = straight
            if turn:
                step = WHEEL_RATE * (dt or 0.04)  # 0.04 s = one camera frame, for the first call
                self._wheel = min(100.0, max(0.0, self._wheel + turn * step))
            else:
                self._wheel = 50.0  # released: straight at once
            return Command(wheel=round(self._wheel), speed=self.manual_speed if self._gas() else 0)
