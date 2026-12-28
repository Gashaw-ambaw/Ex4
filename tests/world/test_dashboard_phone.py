"""`run.py dashboard --phone`: who gets in, what a phone may do, and that its silence stops the car."""

import http.client
import json
import threading
import time

import pytest

import run
from src.common import STOP
from src.world.dashboard import phone as phone_module
from src.world.dashboard.drive import DriveControl
from src.world.dashboard.phone import BLOCK_S, MAX_WRONG, PhoneAccess, TooManyAttempts, network_addresses
from src.world.dashboard.server import DashboardServer, Handler
from src.world.dashboard.session import DashboardSession


def serve(phone, **limits):
    """A running dashboard on the simulator, on a free port."""
    pilot, source, sinks, _, sim = run.open_drive(run.parse_args(["dashboard", "--source", "sim"]))
    session = DashboardSession(lambda: source, pilot, sinks, DriveControl(**{"auto_speed": 15, **limits}), pace_s=0.02)
    server = DashboardServer(session, port=0, phone=phone)
    threads = [threading.Thread(target=server.serve_forever, args=(0.05,)), threading.Thread(target=session.run)]
    for thread in threads:
        thread.start()
    end = time.monotonic() + 5
    while session.link != "live" and time.monotonic() < end:
        time.sleep(0.02)
    return server, sim, threads


def finish(server, threads):
    server.session.close()
    server.shutdown()
    for thread in threads:
        thread.join(5)
    server.server_close()


@pytest.fixture
def server(monkeypatch):
    """Every request counts as one from a phone: the tests cannot send from a second device."""
    monkeypatch.setattr(Handler, "_from_phone", lambda self: True)
    server, sim, threads = serve(PhoneAccess())
    server.sim = sim
    yield server
    finish(server, threads)


def ask(server, message=None, path="/api", cookie="", host=None, address="127.0.0.1", headers=None):
    """(status, body, headers) of one request."""
    port = server.server_address[1]
    connection = http.client.HTTPConnection(address, port, timeout=5)
    headers = {"Host": host or f"{address}:{port}", "Cookie": cookie, "Content-Type": "application/json", **(headers or {})}
    connection.request("GET" if message is None else "POST", path, None if message is None else json.dumps(message), headers)
    reply = connection.getresponse()
    body = reply.read()
    connection.close()
    return reply.status, body, reply.headers


def enter(server, **options):
    """Type the right code. Returns the cookie."""
    status, _, headers = ask(server, {"code": server.phone.code}, "/login", **options)
    assert status == 200
    return headers["Set-Cookie"].partition(";")[0]


# ---- the code ----
def test_without_the_code_a_phone_sees_only_the_code_page(server):
    status, body, _ = ask(server, path="/")
    assert status == 200 and "קוד כניסה".encode() in body and b"/frame" not in body
    assert ask(server, path="/frame?after=0")[0] == 401
    assert ask(server, {"id": "p", "seq": 1, "action": "start"})[0] == 401
    assert ask(server, {"id": "p", "seq": 1}, cookie="dashboard_session=guess")[0] == 401
    assert not server.session.control.running


def test_a_wrong_code_gives_no_session(server):
    status, _, headers = ask(server, {"code": "wrong"}, "/login")
    assert status == 401 and "Set-Cookie" not in headers


def test_the_right_code_opens_the_phone_page_and_the_picture(server):
    _, _, headers = ask(server, {"code": server.phone.code}, "/login")
    assert "HttpOnly" in headers["Set-Cookie"] and "SameSite=Strict" in headers["Set-Cookie"]
    cookie = headers["Set-Cookie"].partition(";")[0]
    page = ask(server, path="/", cookie=cookie)[1].decode()
    assert 'id="stop"' in page and "KeyW" not in page and server.phone.code not in page
    assert ask(server, path="/frame?after=0", cookie=cookie)[1][:2] == b"\xff\xd8"


def test_too_many_wrong_codes_block_also_the_right_one_and_headers_do_not_help(server):
    for _ in range(MAX_WRONG):
        assert ask(server, {"code": "0"}, "/login")[0] == 401
    assert ask(server, {"code": server.phone.code}, "/login", headers={"X-Forwarded-For": "10.0.0.9"})[0] == 429


def test_the_block_is_for_one_address_and_ends():
    now = [0.0]
    access = PhoneAccess(clock=lambda: now[0])
    for _ in range(MAX_WRONG):
        assert access.login("é", "10.0.0.5") is None  # not ASCII: wrong, not a crash
    with pytest.raises(TooManyAttempts):
        access.login(access.code, "10.0.0.5")
    assert access.allows(f"a=b; dashboard_session={access.login(access.code, '10.0.0.6')}")
    now[0] += BLOCK_S + 1
    assert access.login(access.code, "10.0.0.5")


def test_every_run_has_its_own_code():
    assert len({PhoneAccess().code for _ in range(5)}) > 1


# ---- what a phone may do ----
@pytest.mark.parametrize("message", [{"keys": ["KeyA"]}, {"action": "mode", "mode": "manual"}, {"action": "quit"},
                                     {"action": "speed", "speed": 20}, {"action": "start", "keys": ["KeyW"]}])
def test_a_phone_never_steers_or_quits(server, message):
    cookie = enter(server)
    assert ask(server, {"id": "p", "seq": 1, **message}, cookie=cookie)[0] == 403
    control = server.session.control
    assert control.mode == "auto" and not control.running and not control.keys and not server.session.quit


def test_a_phone_starts_in_auto_and_any_phone_stops(server):
    first, second = enter(server), enter(server)
    server.session.control.set_mode("manual")  # left so by the computer
    state = json.loads(ask(server, {"id": "p", "seq": 1, "action": "start"}, cookie=first)[1])
    assert state["running"] and state["driver"] and state["mode"] == "auto"
    state = json.loads(ask(server, {"id": "q", "seq": 1, "action": "stop", "keys": ["KeyW"]}, cookie=second)[1])
    assert not state["running"] and state["speed"] == 0


def test_a_phone_cannot_speak_for_the_page_on_the_computer(server):
    cookie = enter(server)
    control = server.session.control
    control.set_mode("manual")
    server.session.start("p")
    control.heartbeat("p", ["KeyW"], server.session.clock())
    assert not json.loads(ask(server, {"id": "p", "seq": 1}, cookie=cookie)[1])["driver"]
    assert control.keys == {"KeyW"}


def test_a_silent_phone_stops_the_car(server):
    cookie = enter(server)
    ask(server, {"id": "p", "seq": 1, "action": "start"}, cookie=cookie)
    time.sleep(1)
    assert server.session.control.running
    time.sleep(1)
    assert server.session.control.reason == "the page stopped answering" and server.sim.sent[-1] == STOP


# ---- maximum speed ----
def test_the_maximum_speed_stays_between_the_limits_and_reaches_the_pilot(server):
    cookie, control = enter(server), server.session.control
    control.auto_min = 5
    for seq, (asked, given) in enumerate(((99, 15), (10, 10), (-3, 5))):
        state = json.loads(ask(server, {"id": "p", "seq": seq, "action": "max_speed", "speed": asked}, cookie=cookie)[1])
        assert state["auto_speed"] == given
    time.sleep(0.2)
    assert server.session.pilot.max_speed == 5


def test_only_the_driver_changes_the_maximum_speed_during_a_drive(server):
    cookie = enter(server)
    ask(server, {"id": "p", "seq": 1, "action": "start"}, cookie=cookie)
    assert json.loads(ask(server, {"id": "q", "seq": 1, "action": "max_speed", "speed": 5}, cookie=cookie)[1])["auto_speed"] == 15
    assert json.loads(ask(server, {"id": "p", "seq": 2, "action": "max_speed", "speed": 5}, cookie=cookie)[1])["auto_speed"] == 5


@pytest.mark.parametrize("pilot", ["trial", "real"])
def test_the_lowest_speed_of_the_phone_is_the_lowest_that_run_py_accepts(pilot):
    def parse(speed):
        return run.parse_args(["dashboard", "--phone", "--source", "car", "--pilot", pilot, "--throttle-max", "0xA0", "--speed", str(speed)])

    lowest = run.min_auto_speed(parse(100))
    assert parse(lowest).speed == lowest
    with pytest.raises(SystemExit):
        parse(lowest - 1)


# ---- the network ----
def test_without_the_flag_the_server_is_only_on_this_computer():
    assert run.parse_args(["dashboard", "--source", "sim"]).phone is False
    server, _, threads = serve(None)
    try:
        assert server.server_address[0] == "127.0.0.1"
        for address in network_addresses("172.16.11.1"):
            with pytest.raises(OSError):
                ask(server, path="/", address=address)
    finally:
        finish(server, threads)


def test_a_wrong_host_name_is_refused_also_with_the_code(server):
    cookie = enter(server)
    port = server.server_address[1]
    for host in ("evil.example", f"evil.example:{port}", f"10.9.8.7:{port}"):
        assert ask(server, path="/", cookie=cookie, host=host)[0] == 403
        assert ask(server, {"id": "p", "seq": 1, "action": "start"}, cookie=cookie, host=host)[0] == 403


def test_over_the_real_network_address_the_code_is_asked_and_this_computer_needs_none():
    addresses = network_addresses("172.16.11.1")
    if not addresses:
        pytest.skip("this computer has no network address")
    server, _, threads = serve(PhoneAccess())
    try:
        assert ask(server, {"id": "p", "seq": 1}, address=addresses[0])[0] == 401
        cookie = enter(server, address=addresses[0])
        assert ask(server, {"id": "p", "seq": 1}, address=addresses[0], cookie=cookie)[0] == 200
        assert ask(server, path="/", address=addresses[0], cookie=cookie, host=f"127.0.0.1:{server.server_address[1]}")[0] == 403
        assert ask(server, {"id": "p", "seq": 1, "action": "mode", "mode": "manual"})[0] == 200  # 127.0.0.1: as always
    finally:
        finish(server, threads)


def test_a_busy_port_is_an_error_even_when_the_other_program_is_on_one_address_only():
    first, _, threads = serve(None)
    try:
        for phone in (None, PhoneAccess()):
            with pytest.raises(OSError):
                DashboardServer(first.session, first.server_address[1], phone=phone)
    finally:
        finish(first, threads)


def test_no_network_is_a_clear_error(monkeypatch, capsys):
    monkeypatch.setattr(phone_module, "network_addresses", lambda car_ip: [])
    with pytest.raises(SystemExit) as error:
        run.main(["dashboard", "--source", "sim", "--phone", "--no-browser", "--no-record"])
    assert error.value.code == 2 and "no network address" in capsys.readouterr().err
