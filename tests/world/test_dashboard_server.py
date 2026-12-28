"""Tests of the dashboard loop and web server on the simulator (no car, no browser)."""

import json
import socket
import struct
import threading
import time
import urllib.error
import urllib.request

import pytest

import run
from src.common import STOP
from src.world import car
from src.world.dashboard import camera
from src.world.dashboard import server as server_module
from src.world.dashboard.camera import CameraError
from src.world.dashboard.drive import DriveControl
from src.world.dashboard.server import DashboardServer, close_older
from src.world.dashboard.session import DashboardSession, DriveRecording


def make(tmp_path=None, record=False):
    args = run.parse_args(["dashboard", "--source", "sim", "--speed", "15"])
    pilot, source, sinks, fps, sim = run.open_drive(args)

    def recording(mode, speed):
        return DriveRecording(tmp_path, mode, speed, fps, pilot, None, {}, {})

    session = DashboardSession(lambda: source, pilot, sinks, DriveControl(manual_speed=20, auto_speed=15),
                               record=recording if record else None)
    session.source, session.link = source, "live"  # the tests that call step() themselves skip run()
    return session, sim


def test_nothing_moves_before_start():
    session, sim = make()
    for _ in range(3):
        session.step()
    assert sim.sent == [STOP] * 3


def test_manual_keys_move_the_car_and_show_what_auto_would_do():
    session, sim = make()
    session.control.set_mode("manual")
    session.control.start("p", session.clock())
    session.control.heartbeat("p", ["KeyW"], session.clock())
    session.step()
    assert sim.sent[-1].speed == 20 and "pilot_wheel" in session.data


def test_each_drive_is_recorded_in_its_own_folder(tmp_path):
    session, _ = make(tmp_path, record=True)
    for _ in range(2):
        session.control.start("p", session.clock())
        for _ in range(3):
            session.step()
        session.stop("stop button")
        for _ in range(12):
            session.step()
    session.wait_recordings()
    folders = sorted(tmp_path.iterdir())
    assert len(folders) == 2 and session.recording_name is None
    for folder in folders:
        meta = json.loads((folder / f"{folder.name}_meta.json").read_text())
        assert meta["options"]["mode"] == "auto" and meta["end_reason"] == "stop button"
        rows = (folder / f"{folder.name}.csv").read_text().splitlines()
        assert len(rows) == meta["stats"]["processed"] + 1 > 3


@pytest.fixture
def server():
    session, sim = make()
    server = DashboardServer(session, port=0)
    session.pace_s = 0.02

    def serve():  # like run.py: the port is freed after the page's close button
        server.serve_forever(0.05)
        server.server_close()

    threads = [threading.Thread(target=serve), threading.Thread(target=session.run)]
    for thread in threads:
        thread.start()
    yield server, sim
    session.close()
    server.shutdown()
    for thread in threads:
        thread.join(5)


def call(server, message=None, path="/api", headers=None):
    url = f"http://127.0.0.1:{server.server_address[1]}{path}"
    data = None if message is None else json.dumps(message).encode()
    request = urllib.request.Request(url, data, {"Content-Type": "application/json", **(headers or {})})
    with urllib.request.urlopen(request, timeout=5) as reply:
        return reply.read()


def test_page_start_stop_over_http(server):
    server, sim = server
    assert "דאשבורד".encode() in call(server, path="/", headers={})
    state = json.loads(call(server, {"id": "p", "seq": 1, "action": "start", "keys": []}))
    assert state["running"] and state["driver"]
    time.sleep(0.2)
    state = json.loads(call(server, {"id": "q", "seq": 1, "action": "stop"}))
    assert not state["running"] and state["reason"] == "stop button"
    time.sleep(0.1)
    assert sim.sent[-1] == STOP


def test_an_older_message_does_not_bring_a_key_back(server):
    server, _ = server
    call(server, {"id": "p", "seq": 1, "action": "mode", "mode": "manual"})
    call(server, {"id": "p", "seq": 2, "action": "start"})
    call(server, {"id": "p", "seq": 4, "keys": []})
    call(server, {"id": "p", "seq": 3, "keys": ["KeyW"]})
    assert server.session.control.keys == frozenset()


def test_frame_gives_a_new_picture(server):
    server, _ = server
    assert call(server, path="/frame?after=0")[:2] == b"\xff\xd8"


class FakeCamera:
    """Gives `frames` pictures, then `then` ("end of stream" = connection lost, else a stall), like CarFrameSource."""

    def __init__(self, sim, frames, then="end of stream"):
        self.sim, self.left, self.stop_reason, self.then, self.closed = sim, frames, None, then, False

    def latest(self):
        if self.left <= 0:
            self.stop_reason = self.then
            return None
        self.left -= 1
        return self.sim.view()

    def close(self):
        self.closed = True


def wait_for(condition, seconds=8):
    end = time.monotonic() + seconds
    while not condition() and time.monotonic() < end:
        time.sleep(0.02)
    assert condition()


def test_page_side_survives_no_camera_and_a_lost_stream():
    session, sim = make()
    cameras = [FakeCamera(sim, 3), FakeCamera(sim, 10**6)]
    tries = []

    def open_source():
        tries.append(1)
        if len(tries) == 1:
            raise CameraError("no_network")
        return cameras[len(tries) - 2]

    session.open_source, session.reconnect, session.link = open_source, True, "connecting"
    thread = threading.Thread(target=session.run)
    thread.start()
    try:
        wait_for(lambda: session.link_error == "no_network")
        session.start("p")
        assert not session.control.running  # no picture, no driving
        wait_for(lambda: session.shown >= 5)
        assert session.link == "live" and cameras[0].closed and len(tries) == 3
    finally:
        session.close()
        thread.join(5)
    assert cameras[1].closed


def test_a_short_gap_stops_the_car_but_keeps_the_connection():
    session, sim = make()
    session.source = FakeCamera(sim, 1, then="no new frame for 0.5 s")
    session.start("p")
    session.step()
    assert session.control.running and session.step()
    assert not session.control.running and session.link == "stalled"
    session.source.left = 1
    session.step()
    assert session.link == "live" and not session.control.running  # driving starts only by hand


def test_a_new_dashboard_closes_the_older_one(server):
    server, _ = server
    assert close_older(server.server_address[1])
    assert server.session.quit


def test_camera_error_says_whether_the_car_answers(monkeypatch):
    listener = socket.create_server(("127.0.0.1", 0))
    port = listener.getsockname()[1]
    monkeypatch.setattr(car, "RTSP_URL", f"rtsp://127.0.0.1:{port}/x")
    assert camera._answers(car.RTSP_URL)
    listener.close()
    with pytest.raises(CameraError) as error:
        camera.open_camera(0.5)
    assert error.value.code == "no_network"


@pytest.mark.parametrize("headers", [{"Host": "evil.example"}, {"Content-Type": "text/plain"}])
def test_other_web_sites_are_refused(server, headers):
    server, _ = server
    with pytest.raises(urllib.error.HTTPError):
        call(server, {"id": "p", "seq": 1, "action": "start"}, headers=headers)
    assert not server.session.control.running


@pytest.mark.parametrize("args", [["--source", "car", "--track", "k6"], ["--source", "car", "--video", "a.mp4", "--car-ip", "172.16.11.1"],
                                  ["--source", "car", "--pilot", "real", "--speed", "56"]])
def test_dashboard_keeps_the_safety_checks_of_race(args):
    with pytest.raises(SystemExit):
        run.parse_args(["dashboard", *args])


# ---- safety that must not depend on the next camera frame (guard) ----
class Urgent:
    def __init__(self):
        self.sent = []

    def send(self, command, frame):
        self.sent.append(command)


def guarded(**kwargs):
    """A session with a clock the test moves by hand and a sink that records what the guard sends."""
    session, sim = make(**kwargs)
    now = [100.0]
    session.clock, session.urgent_sink = lambda: now[0], Urgent()
    return session, sim, now


def test_stop_is_repeated_for_a_while_after_a_drive_ends():
    session, _, now = guarded()
    session.start("p")
    session.step()
    session.guard()
    session.stop("stop button")
    for _ in range(100):  # 5 s of guard ticks
        now[0] += 0.05
        session.guard()
    stops = session.urgent_sink.sent.count(STOP)
    assert 10 <= stops <= 45  # enough to survive lost packets, and not for ever (a race may run beside the dashboard)


def test_guard_stops_the_car_when_the_loop_stops_giving_commands():
    session, _, now = guarded()
    session.start("p")
    session.step()
    now[0] += 0.6
    session.control.heartbeat("p", [], now[0])  # the page is fine, the pilot or the camera is stuck
    session.guard()
    assert not session.control.running and session.control.reason == "no new frame in time"
    assert session.urgent_sink.sent[-1] == STOP


def test_guard_stops_a_silent_page_without_a_frame():
    session, _, now = guarded()
    session.control.set_mode("manual")
    session.start("p")
    session.step()
    now[0] += 0.6
    session.guard()
    assert not session.control.running and session.control.reason == "the page stopped answering"


def test_guard_releases_the_throttle_without_waiting_for_a_frame():
    session, sim, now = guarded()
    session.control.set_mode("manual")
    session.start("p")
    session.control.heartbeat("p", ["KeyW"], now[0])
    session.step()
    assert sim.sent[-1].speed == 20
    session.control.heartbeat("p", [], now[0])
    session.guard()
    assert session.control.running and session.urgent_sink.sent[-1].speed == 0


def test_a_start_while_the_pilot_is_working_drives_only_from_the_next_frame():
    session, sim = make()
    process = session.pilot.process

    def process_and_press_start(frame):
        session.pilot.process = process
        session.start("p")
        return process(frame)

    session.pilot.process = process_and_press_start
    session.step()
    assert sim.sent[-1] == STOP and session.control.running
    for _ in range(10):  # the pilot needs a few frames before it moves
        session.control.heartbeat("p", [], session.clock())
        session.step()
    assert max(command.speed for command in sim.sent) > 0


def test_a_slow_recording_does_not_hold_the_car_loop(tmp_path):
    class Slow:
        name = "slow"

        def write(self, *args):
            time.sleep(1)

        def close(self, reason):
            time.sleep(1)

    session, _ = make()
    session.record = lambda mode, speed: Slow()
    begin = time.monotonic()
    for _ in range(2):  # stop and start again: the old drive is closed while the new one runs
        session.start("p")
        session.step()
        session.stop("stop button")
        session.step()
    assert time.monotonic() - begin < 1


def test_the_guard_runs_beside_a_stuck_pilot_and_the_car_closes_first():
    session, sim = make()
    order, urgent = [], Urgent()
    camera = FakeCamera(sim, 10**6)
    camera.close = lambda: order.append("camera")
    sim_sink_close = session.sinks[0].close
    session.sinks[0].close = lambda: (order.append("car"), sim_sink_close())
    session.open_source, session.urgent_sink, session.link = lambda: camera, urgent, "connecting"
    session.pace_s = 0.02
    process, stuck = session.pilot.process, threading.Event()
    session.pilot.process = lambda frame: (time.sleep(2) if stuck.is_set() else None, process(frame))[1]
    thread = threading.Thread(target=session.run)
    thread.start()
    try:
        wait_for(lambda: session.shown >= 3)
        stuck.set()
        session.start("p")
        wait_for(lambda: not session.control.running, seconds=1.5)
        wait_for(lambda: urgent.sent.count(STOP) >= 3, seconds=0.5)
    finally:
        session.close()
        thread.join(8)
    assert order[0] == "car"


def test_a_refusal_comes_only_after_the_whole_request_was_read(server):
    """A server that answers and closes while the body is still arriving makes Windows reset the connection."""
    server, _ = server
    body = b'{"id": "p"}'
    with socket.create_connection(server.server_address, timeout=2) as sock:
        sock.sendall(b"POST /api HTTP/1.1\r\nHost: evil.example\r\nContent-Type: application/json\r\n"
                     b"Content-Length: %d\r\n\r\n" % len(body))
        sock.settimeout(0.3)
        with pytest.raises(TimeoutError):
            sock.recv(100)
        sock.sendall(body)
        sock.settimeout(2)
        assert b"403" in sock.recv(100)


# ---- parallel requests, closing an older dashboard, failed sends, other tabs ----
def held(server, message, method):
    """Send `message` in a thread and hold it inside session/control `method`. Returns (thread, release event)."""
    owner = server.session if hasattr(server.session, method) else server.session.control
    original, inside, release = getattr(owner, method), threading.Event(), threading.Event()

    def slow(*args):
        inside.set()
        release.wait(0.5)
        return original(*args)

    setattr(owner, method, slow)
    thread = threading.Thread(target=server.api, args=(message,))
    thread.start()
    assert inside.wait(2)
    setattr(owner, method, original)
    return thread, release


@pytest.fixture
def api():
    """A server that is only asked through api(): no network, and the car loop does not run."""
    session, _ = make()
    server = DashboardServer(session, port=0)
    yield server
    server.server_close()


def test_a_newer_message_is_applied_after_the_older_one(api):
    api.session.control.set_mode("manual")
    api.api({"id": "p", "seq": 1, "action": "start"})
    older, release = held(api, {"id": "p", "seq": 2, "keys": ["KeyW"]}, "heartbeat")
    api.api({"id": "p", "seq": 3, "keys": []})
    release.set()
    older.join()
    assert api.session.control.keys == frozenset()  # W was released last


def test_a_start_in_progress_does_not_win_over_a_later_stop(api):
    older, release = held(api, {"id": "p", "seq": 1, "action": "start"}, "start")
    api.api({"id": "p", "seq": 2, "action": "stop"})
    release.set()
    older.join()
    assert not api.session.control.running


def test_close_older_waits_until_the_port_is_free():
    """The older dashboard stops answering first, and frees the port only after its videos are saved."""
    session, _ = make()
    old = DashboardServer(session, port=0)
    port = old.server_address[1]

    def serve():
        old.serve_forever(0.05)
        time.sleep(2.5)
        old.server_close()

    thread = threading.Thread(target=serve)
    thread.start()
    assert close_older(port)
    DashboardServer(session, port).server_close()  # raises if the port is still taken
    thread.join()


def test_close_older_says_when_the_older_one_does_not_close(api, monkeypatch):
    monkeypatch.setattr(server_module, "CLOSE_WAIT_S", 0.5)
    monkeypatch.setattr(api, "shutdown", lambda: None)  # it answers "quit" but keeps running
    thread = threading.Thread(target=api.serve_forever, args=(0.05,))
    thread.start()
    try:
        with pytest.raises(ConnectionError, match="older dashboard"):
            close_older(api.server_address[1])
    finally:
        DashboardServer.shutdown(api)
        thread.join()


def test_close_older_works_when_the_quit_answer_is_lost(api, monkeypatch):
    def quit_without_answer(message):
        threading.Thread(target=api.shutdown).start()
        raise ConnectionResetError

    monkeypatch.setattr(api, "api", quit_without_answer)

    def serve():
        api.serve_forever(0.05)
        api.server_close()

    thread = threading.Thread(target=serve)
    thread.start()
    assert close_older(api.server_address[1])
    thread.join()


def test_close_older_leaves_a_free_port_alone(api):
    port = api.server_address[1]
    api.server_close()
    assert not close_older(port)


class BrokenUrgent(Urgent):
    """The network refuses every packet while `broken`, by an exception or (like the car's sink) by a counter."""

    def __init__(self, raises):
        super().__init__()
        self.raises, self.broken, self.send_errors = raises, True, 0

    def send(self, command, frame):
        if not self.broken:
            super().send(command, frame)
        elif self.raises:
            raise OSError("no route")
        else:
            self.send_errors += 1


@pytest.mark.parametrize("raises", [True, False])
def test_a_stop_that_could_not_be_sent_is_sent_when_the_network_is_back(raises):
    session, _, now = guarded()
    session.start("p")
    session.step()
    session.urgent_sink = sink = BrokenUrgent(raises)
    session.stop("stop button")
    assert not session.control.running and session.control.reason == "stop button"
    for i in range(200):  # the network is away for 5 s of these 10 s
        sink.broken = i < 100
        now[0] += 0.05
        session.guard()
    assert 10 <= sink.sent.count(STOP) <= 45


def test_quit_closes_the_dashboard_even_if_the_stop_cannot_be_sent(api):
    api.session.urgent_sink = BrokenUrgent(raises=True)
    api.shutdown = lambda: None  # it does not serve in this test
    api.api({"id": "p", "seq": 1, "action": "quit"})
    assert api.session.quit


def test_the_stop_button_is_repeated_also_when_nothing_was_running():
    session, _, now = guarded()
    server = DashboardServer(session, port=0)
    server.api({"id": "p", "seq": 1, "action": "stop"})
    server.server_close()
    for _ in range(100):
        now[0] += 0.05
        session.guard()
    assert 10 <= session.urgent_sink.sent.count(STOP) <= 45


def test_only_the_driver_changes_the_speed_during_a_drive(api):
    control = api.session.control
    api.api({"id": "p", "seq": 1, "action": "speed", "speed": 25})  # stopped: any page
    api.api({"id": "p", "seq": 2, "action": "start"})
    api.api({"id": "q", "seq": 1, "action": "speed", "speed": 90})
    assert control.manual_speed == 25
    api.api({"id": "p", "seq": 3, "action": "speed", "speed": 30})
    assert control.manual_speed == 30
    api.api({"id": "q", "seq": 2, "action": "stop"})
    api.api({"id": "q", "seq": 3, "action": "speed", "speed": 10})
    assert control.manual_speed == 10


def test_a_closed_page_prints_nothing(server, capsys):
    server, _ = server
    original, asked, gone = server.api, threading.Event(), threading.Event()

    def answer_after_the_page_is_gone(message):
        asked.set()
        gone.wait(2)
        return {"text": "x" * 10**7}

    server.api = answer_after_the_page_is_gone
    host = f"127.0.0.1:{server.server_address[1]}"
    with socket.create_connection(server.server_address, timeout=2) as sock:
        sock.sendall(f"POST /api HTTP/1.1\r\nHost: {host}\r\nContent-Type: application/json\r\n"
                     f"Content-Length: 2\r\n\r\n{{}}".encode())
        assert asked.wait(2)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))  # close with a reset
    gone.set()
    time.sleep(0.3)
    server.api = original
    assert capsys.readouterr().err == ""


@pytest.mark.parametrize("error, printed", [
    (ConnectionAbortedError, False), (ConnectionResetError, False), (BrokenPipeError, False),
    (CameraError("no_video"), True), (KeyError("bug"), True)])
def test_only_a_lost_page_is_silent(api, capsys, error, printed):
    try:
        raise error
    except Exception:
        api.handle_error(None, ("127.0.0.1", 1))
    assert bool(capsys.readouterr().err) == printed
