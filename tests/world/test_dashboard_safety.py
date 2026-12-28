"""The car always gets STOP when it must, and never when a race may be driving it beside an idle dashboard."""

import pytest

import run
from src.common import STOP
from src.world.dashboard.camera import CameraError
from src.world.dashboard.drive import DriveControl
from src.world.dashboard.session import STOP_FRAMES, STOP_HOLD_S, DashboardSession


class CarSink:
    """Stands for the car: remembers every command it gets, from the loop and from the guard."""

    def __init__(self):
        self.sent = []

    def send(self, command, frame):
        self.sent.append(command)

    def close(self):
        pass


@pytest.fixture
def car_session():
    """A session on the simulator's pictures whose commands go to a fake car. The test moves the clock."""
    pilot, source, _, _, _ = run.open_drive(run.parse_args(["dashboard", "--source", "sim"]))
    sink, now = CarSink(), [100.0]
    session = DashboardSession(lambda: source, pilot, [sink], DriveControl(manual_speed=20, auto_speed=15),
                               urgent_sink=sink, clock=lambda: now[0])
    session.source, session.link = source, "live"
    return session, sink, now


def test_an_idle_dashboard_sends_nothing_to_the_car(car_session):
    session, sink, _ = car_session
    for _ in range(5):
        session.step()
        session.guard()
    assert sink.sent == [] and session.shown == 5


def test_a_drive_ends_with_repeated_stops_and_then_silence(car_session):
    session, sink, now = car_session
    session.control.set_mode("manual")
    session.start("p")
    session.control.heartbeat("p", ["KeyW"], now[0])
    session.step()
    assert sink.sent[-1].speed == 20
    session.stop("stop button")
    session.step()
    assert sink.sent[-1] == STOP and len(sink.sent) >= 3
    now[0] += 0.1
    session.guard()
    now[0] += STOP_HOLD_S + 1
    count = len(sink.sent)
    session.step()
    session.guard()
    assert len(sink.sent) == count


def test_a_refused_camera_sends_no_stop_but_the_stop_button_does(car_session):
    session, sink, _ = car_session

    def refused():
        if len(tries) == 3:
            session.close()
        tries.append(1)
        raise CameraError("no_video")

    tries = []
    session.open_source, session.reconnect, session.link = refused, True, "connecting"
    session._quit.wait = lambda seconds=None: None  # no pause between the tries
    session.run()
    assert len(tries) == 4 and sink.sent == []
    session.stop("stop button", by_hand=True)
    assert sink.sent == [STOP]


def test_a_lost_picture_shows_a_standing_car(car_session):
    session, _, now = car_session
    session.control.set_mode("manual")
    session.start("p")
    session.control.heartbeat("p", ["KeyW", "KeyA"], now[0])
    session.step()
    assert session.data["speed"] == 20 and session.data["wheel"] < 50
    session.source = type("Lost", (), {"latest": lambda self: None, "stop_reason": "end of stream"})()
    session.step()
    assert session.data["speed"] == 0 and session.data["wheel"] == 50


def test_a_bug_in_the_pilot_is_not_shown_as_the_end_of_the_video(car_session):
    session, _, _ = car_session

    def broken(frame):
        session.close()
        raise KeyError("bug")

    session.pilot.process = broken
    session.run()
    assert session.link == "crashed" and "bug" in session.link_error


def test_a_recording_ends_with_the_stopped_frames(car_session):
    session, _, _ = car_session
    rows = []

    class Recording:
        name = "drive"

        def write(self, frame, sent, *rest):
            rows.append(sent.command)

        def close(self, reason):
            rows.append(reason)

    session.record = lambda mode, speed: Recording()
    session.control.set_mode("manual")
    session.start("p")
    session.step()
    session.stop("stop button")
    for _ in range(STOP_FRAMES + 3):
        session.step()
    session.wait_recordings()
    assert rows[1:] == [STOP] * STOP_FRAMES + ["stop button"]
