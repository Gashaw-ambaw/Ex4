"""The simulator as a FrameSource and a CommandSink (the same contract the real car will use)."""

from __future__ import annotations

from src.common import STOP, Command, Frame, FrameSource, CommandSink

from .params import SimParams
from .renderer import Renderer
from .track import Track
from .vehicle import Vehicle


class Simulator:
    """Lock-step world: one command in, the car moves one control step, the next frame shows the new view."""

    def __init__(self, params: SimParams | None = None, track: Track | None = None) -> None:
        self.p = params or SimParams()
        self.track = track or Track(self.p)
        self.renderer = Renderer(self.p, self.track.mat)
        self.vehicle = Vehicle(self.p)
        self.reset()

    def reset(self) -> None:
        self.vehicle.reset(*self.track.start_pose)
        self.index = 0
        self.closed = False
        self.sent: list[Command] = []
        self.path: list[tuple[float, float, float]] = [self.track.start_pose]  # x, y, heading after each step

    def view(self) -> Frame:
        v = self.vehicle
        return Frame(image=self.renderer.render(v.x, v.y, v.th), index=self.index, timestamp=self.index / self.p.control_hz)

    def apply(self, command: Command) -> None:
        self.vehicle.step(command.wheel, command.speed)
        self.sent.append(command)
        self.index += 1
        self.path.append((self.vehicle.x, self.vehicle.y, self.vehicle.th))


class SimFrameSource(FrameSource):
    def __init__(self, sim: Simulator) -> None:
        self.sim = sim

    def latest(self) -> Frame | None:
        return None if self.sim.closed else self.sim.view()

    def close(self) -> None:
        self.sim.closed = True


class SimCommandSink(CommandSink):
    def __init__(self, sim: Simulator) -> None:
        self.sim = sim

    def send(self, command: Command, frame: Frame) -> None:
        self.sim.apply(command)

    def close(self) -> None:
        if not self.sim.closed:
            self.sim.apply(STOP)  # safety: a sink that moves the car sends STOP first
        self.sim.closed = True
