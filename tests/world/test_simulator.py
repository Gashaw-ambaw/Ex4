"""Tests for the simulator as a frame source and a command sink (the contract used by the real car too)."""

import dataclasses
import math

import numpy as np

from src.common import STOP, Command
from src.world.sim.params import SimParams
from src.world.sim.simulator import SimCommandSink, SimFrameSource, Simulator

P = SimParams()
DELAY_STEPS = round(P.cmd_delay_ms / 1000 * P.control_hz)


def make():
    sim = Simulator(P)
    return sim, SimFrameSource(sim), SimCommandSink(sim)


def test_first_frame_is_the_view_from_the_start_pose():
    sim, source, _ = make()
    f = source.latest()
    assert f.index == 0 and f.timestamp == 0.0 and f.image.shape == (P.img_h, P.img_w, 3)
    assert (sim.vehicle.x, sim.vehicle.y, sim.vehicle.th) == sim.track.start_pose


def test_each_command_advances_the_frame_index_and_the_clock():
    sim, source, sink = make()
    f0 = source.latest()
    sink.send(Command(50, 0), f0)
    f1 = source.latest()
    assert f1.index == 1 and abs(f1.timestamp - 1 / P.control_hz) < 1e-9


def test_a_driving_command_moves_the_car_after_the_delay():
    sim, source, sink = make()
    x0 = sim.vehicle.x
    for _ in range(DELAY_STEPS + 5):
        sink.send(Command(50, 50), source.latest())
    assert sim.vehicle.x > x0 + 1.0


def test_closing_the_sink_sends_stop_and_ends_the_stream():
    # After driving at full speed, close() must send STOP and the source must return None (end of stream).
    sim, source, sink = make()
    for _ in range(DELAY_STEPS + 5):
        sink.send(Command(50, 100), source.latest())
    sink.close()
    sent = sim.sent[-1]
    assert sent == STOP
    assert source.latest() is None


def test_closing_the_source_first_still_sends_stop():
    # The contract closes the source and the sinks on exit, in any order. STOP must not depend on the order.
    sim, source, sink = make()
    for _ in range(DELAY_STEPS + 5):
        sink.send(Command(50, 100), source.latest())
    source.close()  # source first: this used to make the sink skip STOP
    sink.close()
    assert sim.sent[-1] == STOP


def test_closing_the_sink_twice_sends_stop_only_once():
    # A second close() must not add another command.
    sim, source, sink = make()
    sink.send(Command(50, 100), source.latest())
    sink.close()
    count = len(sim.sent)
    sink.close()
    assert len(sim.sent) == count


def test_the_returned_frame_image_is_a_fresh_array_each_time():
    _, source, _ = make()
    a, b = source.latest(), source.latest()
    assert a.image is not b.image and isinstance(a.image, np.ndarray)


def test_a_camera_ahead_of_the_axle_sees_what_a_car_further_forward_would_see():
    # The real camera is 3.5 cm in front of the rear axle; the picture moves with it, the car does not.
    quiet = dataclasses.replace(P, noise_sigma=0.0)
    sim = Simulator(dataclasses.replace(quiet, cam_ahead_cm=3.5))
    v = sim.vehicle
    ahead = sim.renderer.render(v.x + 3.5 * math.cos(v.th), v.y + 3.5 * math.sin(v.th), v.th)
    assert np.array_equal(sim.view().image, ahead)
    assert not np.array_equal(sim.view().image, Simulator(quiet).view().image)
    assert (v.x, v.y, v.th) == sim.track.start_pose and quiet.cam_ahead_cm == 0.0
