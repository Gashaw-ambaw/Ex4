"""The simulator as a FrameSource and a CommandSink (the same contract the real car will use)."""

from __future__ import annotations

import math

from src.common import STOP, Command, Frame, FrameSource, CommandSink

from .measured_car import MeasuredParams, MeasuredVehicle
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
        # The car model (steering, speed, command delay): the measured car for MeasuredParams, else the stock car.
        model = MeasuredVehicle if isinstance(self.p, MeasuredParams) else Vehicle
        self.vehicle = model(self.p)
        self.reset()

    def reset(self) -> None:
        self.vehicle.reset(*self.track.start_pose)
        self.index = 0  # number of steps done so far = frame number
        self.closed = False  # True when the stream has ended
        self.sent: list[Command] = []
        self.path: list[tuple[float, float, float]] = [self.track.start_pose]  # x, y, heading after each step

    def view(self) -> Frame:
        # What the car camera sees now, drawn from the mat at the car position.
        v = self.vehicle
        ahead = self.p.cam_ahead_cm  # the car's position is its rear axle; the camera may sit in front of it
        image = self.renderer.render(v.x + ahead * math.cos(v.th), v.y + ahead * math.sin(v.th), v.th)
        return Frame(image=image, index=self.index, timestamp=self.index / self.p.control_hz)

    def apply(self, command: Command) -> None:
        # One control step: move the car, then remember the command and the new position.
        self.vehicle.step(command.wheel, command.speed)
        self.sent.append(command)
        self.index += 1
        self.path.append((self.vehicle.x, self.vehicle.y, self.vehicle.th))


class SimFrameSource(FrameSource):
    """Gives the pilot the simulated camera frames, like the real car camera will."""

    def __init__(self, sim: Simulator) -> None:
        self.sim = sim

    def latest(self) -> Frame | None:
        return None if self.sim.closed else self.sim.view()

    def close(self) -> None:
        self.sim.closed = True


class SimCommandSink(CommandSink):
    """Takes the pilot commands and moves the simulated car, like the real car sink will."""

    def __init__(self, sim: Simulator) -> None:
        self.sim = sim
        self.stopped = False  # own flag: STOP must not depend on whether the source was closed first

    def send(self, command: Command, frame: Frame) -> None:
        self.sim.apply(command)

    def close(self) -> None:
        if not self.stopped:
            self.sim.apply(STOP)  # safety: a sink that moves the car sends STOP first, once
            self.stopped = True
        self.sim.closed = True
