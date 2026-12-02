"""Shared contract between the PILOT zone and the WORLD zone (see docs/contract.md).

PILOT turns one camera image into one driving command; WORLD provides the images
(recorded video, simulator, real car) and receives the commands. These types are the
only thing both zones share. Kept minimal on purpose: extend it only when both
teammates agree (small separate commit).
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True, eq=False)
class Frame:
    """One camera image and its place in the original stream."""

    image: np.ndarray  # H x W x 3 uint8, BGR (OpenCV convention)
    index: int  # index in the original stream; gaps = skipped frames
    timestamp: float  # seconds since the start of the stream
    skipped_timestamps: tuple[float, ...] = ()  # dropped frames just before this one (CSV needs one row each)


@dataclass(frozen=True)
class Command:
    """Driving command in percent, independent of any particular car."""

    wheel: int  # 0-100: 0 = full left, 50 = straight, 100 = full right
    speed: int  # 0-100: 0 = stopped, no reverse

    def __post_init__(self) -> None:
        # Never let an absurd command reach the car.
        if not (0 <= self.wheel <= 100 and 0 <= self.speed <= 100):
            raise ValueError(f"wheel and speed must be in 0..100, got {self.wheel}, {self.speed}")


STOP = Command(wheel=50, speed=0)


@dataclass(frozen=True)
class PilotOutput:
    """What the pilot decided for one frame."""

    command: Command
    path: tuple[tuple[int, int], ...] = ()  # yellow line points (x, y) in the image; empty if the line is lost
    line_found: bool = False


class FrameSource(ABC):
    """Where frames come from: recorded video, simulator or real car."""

    @abstractmethod
    def latest(self) -> Frame | None:
        """Newest frame not returned before (older ones are dropped); None = end of stream."""

    @abstractmethod
    def close(self) -> None:
        """Release the file / connection."""


class CommandSink(ABC):
    """Where commands go: simulator, real car, CSV log."""

    @abstractmethod
    def send(self, command: Command, frame: Frame) -> None:
        """Deliver the command decided for this frame."""

    @abstractmethod
    def close(self) -> None:
        """Finish cleanly. A sink that moves the car or the simulator sends STOP first (safety)."""


class Pilot(ABC):
    """The driver: one image in, one decision out."""

    @abstractmethod
    def process(self, frame: Frame) -> PilotOutput:
        """Decide the command for this frame (never modifies frame.image)."""

    @abstractmethod
    def reset(self) -> None:
        """Forget previous frames before a new run."""
