"""Tests for the simulation demo: the map view, one side-by-side demo frame, and the recorded video file."""

import cv2
import numpy as np

from src.common import Command, Frame, Pilot, PilotOutput
from src.world.sim.demo import demo_frame, map_view, record_demo
from src.world.sim.params import SimParams
from src.world.sim.simulator import Simulator
from src.world.sim.track import Track

FAST = SimParams(supersample=1)  # coarser rendering: these tests only check sizes and the file


class FixedPilot(Pilot):
    """Always the same command (a stand-in pilot for the tests)."""

    def __init__(self, wheel=50, speed=30):
        self.command = Command(wheel, speed)

    def process(self, frame: Frame) -> PilotOutput:
        return PilotOutput(self.command)

    def reset(self) -> None:
        pass


def test_map_view_has_the_camera_height_and_marks_the_car():
    sim = Simulator(FAST)
    plain = map_view(sim.track, [], FAST.img_h)  # no path: the mat only
    marked = map_view(sim.track, sim.path, FAST.img_h)  # path = the start pose
    assert plain.shape[0] == FAST.img_h and plain.shape[2] == 3
    # The car dot changes the pixel at the start position.
    x, y, _ = sim.track.start_pose
    k = FAST.img_h / sim.track.mat.shape[0]  # mat pixels -> map pixels
    px, py = int(x * FAST.px_per_cm * k), int(y * FAST.px_per_cm * k)
    assert not np.array_equal(plain[py, px], marked[py, px])


def test_demo_frame_puts_the_camera_and_the_map_side_by_side():
    sim = Simulator(FAST)
    frame = sim.view()
    out = demo_frame(frame, PilotOutput(Command(55, 20)), sim)
    map_w = map_view(sim.track, sim.path, FAST.img_h).shape[1]
    assert out.shape == (FAST.img_h, FAST.img_w + map_w, 3)


def test_record_demo_writes_one_video_frame_per_step(tmp_path):
    path = tmp_path / "demo.mp4"
    score = record_demo(FixedPilot(), path, FAST, max_frames=5)
    assert score.frames == 5 and path.exists()
    video = cv2.VideoCapture(str(path))
    count = int(video.get(cv2.CAP_PROP_FRAME_COUNT))
    video.release()
    assert count == 5


def test_record_demo_drives_the_given_track(tmp_path):
    track = Track(FAST, name="track1")
    score = record_demo(FixedPilot(), tmp_path / "demo.mp4", FAST, max_frames=2, track=track)
    assert score.frames == 2 and score.checkpoints_total == len(track.checkpoints) != len(Track(FAST).checkpoints)
