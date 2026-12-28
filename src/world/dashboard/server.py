"""The local web server of the dashboard (standard library only): the page, the camera video and one JSON call
that the page repeats 10 times a second (its keys go in, the car's state comes back)."""

from __future__ import annotations

import json
import os
import socket
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

from .phone import BLOCK_S, COOKIE, PhoneAccess, TooManyAttempts

PAGE = Path(__file__).with_name("page.html")
PHONE_PAGE, CODE_PAGE = PAGE.with_name("phone.html"), PAGE.with_name("phone_code.html")
PHONE_ACTIONS = (None, "start", "stop", "max_speed")  # None = only looking. A phone never steers (D5)
TITLE = "דאשבורד המכונית"  # the page title; also how an older dashboard is recognised
VIDEO_WIDTH = 960  # px
PHONE_WIDTH = 640  # px (ESTIMATE: enough for a phone; the pictures share the WiFi with the car's camera)
REQUEST_TIMEOUT_S = 10.0  # ESTIMATE: a device that connects and sends nothing must not keep a thread for ever
FRAME_WAIT_S = 0.5  # a picture request waits this long for a new frame, then answers "nothing new"
CLOSE_WAIT_S = 8.0  # an older dashboard sends STOP and closes its videos first
MAX_BODY = 4096  # bytes
YELLOW, RED = (0, 255, 255), (40, 40, 255)  # BGR, the colours of the pilot's overlay


def jpeg(frame, out, width: int = VIDEO_WIDTH) -> bytes:
    """The camera image with the middle line (yellow) and the road edges (red). The numbers are on the page itself."""
    h, w = frame.image.shape[:2]
    scale = min(1.0, width / w)
    size = (round(w * scale), round(h * scale))
    image = cv2.resize(frame.image, size, interpolation=cv2.INTER_AREA) if scale < 1 else frame.image.copy()
    lines = [(edge, RED, 3) for edge in getattr(out, "edges", ())]
    if out.line_found:
        lines.append((out.path, YELLOW, 6))
    for points, colour, thick in lines:
        if len(points) >= 2:
            points = np.round(np.array(points, float) * scale).astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(image, [points], False, colour, max(2, round(thick * size[0] / VIDEO_WIDTH)), cv2.LINE_AA)
    return cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()


def _port_free(port: int) -> bool:
    """Asked the way DashboardServer opens it. An HTTP request cannot tell: a dashboard that is closing holds the port
    but no longer answers. Both addresses are tried: the system may allow one program on 127.0.0.1 and another one on
    all addresses, with the same port, and then the browser reaches only one of them."""
    for host in ("127.0.0.1", "0.0.0.0"):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            if DashboardServer.allow_reuse_address:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind((host, port))
            except OSError:
                return False
    return True


def close_older(port: int) -> bool:
    """Close a dashboard that still runs on this port: it holds the camera and sends its own commands to the car.
    False = there was none. Raises ConnectionError when there is one and it does not close in time."""
    url = f"http://127.0.0.1:{port}/"
    try:
        with urllib.request.urlopen(url, timeout=2) as reply:
            if TITLE.encode() not in reply.read(20000):
                return False  # some other program: leave it alone
    except (OSError, ValueError):
        return False
    body = json.dumps({"id": "new dashboard", "action": "quit"}).encode()
    try:
        urllib.request.urlopen(urllib.request.Request(url + "api", body, {"Content-Type": "application/json"}), timeout=2).close()
    except OSError:
        pass  # it may have closed before it answered: the port tells
    end = time.monotonic() + CLOSE_WAIT_S
    while time.monotonic() < end:
        if _port_free(port):
            return True
        time.sleep(0.3)
    raise ConnectionError(f"the older dashboard on port {port} is still open (it may be saving its videos). "
                          "Wait until it ends, or close its terminal, and try again")


class DashboardServer(ThreadingHTTPServer):
    daemon_threads = True
    # On Windows "reuse" lets two programs open the same port, and the browser may reach the old one.
    allow_reuse_address = os.name != "nt"

    def __init__(self, session, port: int = 8000, info: dict | None = None, phone: PhoneAccess | None = None) -> None:
        # 127.0.0.1 only: nobody else on the car's WiFi can drive the car. With `phone`, other devices reach the server
        # too, and the Handler asks each of them for the code.
        if port and not _port_free(port):
            raise OSError("the port is busy")
        super().__init__(("127.0.0.1" if phone is None else "0.0.0.0", port), Handler)
        self.session, self.phone = session, phone
        self.info = info or {}  # fixed facts for the page (source, pilot)
        self.sequence: dict[str, int] = {}  # newest message number per page: a late, older message must not restore a key

    def handle_error(self, request, client_address) -> None:
        # The page was closed or reloaded while we answered it. Not ConnectionError: that would also hide our own errors.
        if not isinstance(sys.exception(), (ConnectionAbortedError, ConnectionResetError, BrokenPipeError)):
            super().handle_error(request, client_address)

    def api(self, message: dict, from_phone: bool = False) -> dict:
        session, control = self.session, self.session.control
        page = str(message.get("id", ""))
        action = message.get("action")
        if from_phone:
            # The rule is here and not only in the phone's page: anyone can send his own request.
            if action not in PHONE_ACTIONS or (message.get("keys") and action != "stop"):
                raise PermissionError("a phone can only watch, start, stop and set the maximum speed")
            page = "phone " + page  # never the name of a page on this computer, which may steer
        # Requests come in parallel threads. The number is checked and the action done under one lock, so an older
        # message (W held, or start) can never be applied after a newer one (W released, or stop). It is the lock that
        # every action takes anyway, so there is no second lock to wait for; nothing slow may be done under it.
        with control.lock:
            number = int(message.get("seq", 0))
            fresh = number > self.sequence.get(page, -1)
            if fresh:
                self.sequence[page] = number
            if action == "stop":  # always obeyed, from any page, even a late one
                session.stop("stop button", by_hand=True)
            elif action == "quit":
                session.stop("dashboard closed")
                session.close()
                threading.Thread(target=self.shutdown, daemon=True).start()
            elif fresh:
                if action == "start":
                    if from_phone:
                        control.set_mode("auto")  # refused during a drive, like the start itself
                    session.start(page)
                elif action == "max_speed" and (control.driver == page or not control.running):
                    control.set_auto_speed(float(message.get("speed", 0)))
                elif action == "mode":
                    control.set_mode(str(message.get("mode")))
                elif action == "speed" and (control.driver == page or not control.running):
                    control.set_manual_speed(float(message.get("speed", 0)))
                keys = message.get("keys")
                control.heartbeat(page, [k for k in keys if isinstance(k, str)] if isinstance(keys, list) else [], session.clock())
        return {**self.info, **session.data, "auto_speed": control.auto_speed, "auto_min": control.auto_min,
                "auto_max": control.auto_max, "mode": control.mode, "running": control.running, "reason": control.reason,
                "driver": control.driver == page, "manual_speed": control.manual_speed, "link": session.link, "link_error": session.link_error, "shown": session.shown,
                "recording": session.recording_name}


class Handler(BaseHTTPRequestHandler):
    server: DashboardServer
    timeout = REQUEST_TIMEOUT_S

    def log_message(self, *args) -> None:  # 10 requests a second would fill the terminal
        pass

    def _from_phone(self) -> bool:
        """The request comes from another device. The address of the connection, never a header: a header can lie."""
        return not self.client_address[0].startswith("127.")

    def _own_name(self) -> bool:
        # A web site in the same browser must not reach the car through a name that points to this computer. So the page
        # must be opened by the very address where this connection arrived, which is always one of our own.
        port = self.server.server_address[1]
        address = self.connection.getsockname()[0]
        names = ("127.0.0.1", "localhost") if address.startswith("127.") else (address,)
        if self.headers.get("Host") in [f"{name}:{port}" for name in names]:
            return True
        self.send_error(403)
        return False

    def _allowed(self) -> bool:
        """This computer, or a phone that typed the code."""
        phone = self.server.phone
        return not self._from_phone() or (phone is not None and phone.allows(self.headers.get("Cookie", "")))

    def _send(self, body: bytes, kind: str, headers: dict | None = None) -> None:
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for name, value in (headers or {}).items():
            self.send_header(name, value)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        if not self._own_name():
            return
        if self.path == "/":
            page = CODE_PAGE if not self._allowed() else PHONE_PAGE if self._from_phone() else PAGE
            self._send(page.read_bytes(), "text/html; charset=utf-8")
        elif not self._allowed():
            self.send_error(401)
        elif self.path.startswith("/frame"):
            self._frame()
        else:
            self.send_error(404)

    def _frame(self) -> None:
        """/frame?after=N: the newest picture once there is one newer than N, else 204. One picture per request, so a
        slow browser gets fewer pictures and never old ones."""
        session = self.server.session
        try:
            after = int(self.path.partition("after=")[2] or 0)
        except ValueError:
            after = 0
        end = time.monotonic() + FRAME_WAIT_S
        # != and not >: after a restart of the dashboard the page still asks with a high number.
        while (session.latest is None or session.shown == after) and time.monotonic() < end and not session.quit:
            time.sleep(0.01)
        if session.latest is None or session.shown == after:
            self.send_response(204)
            self.end_headers()
            return
        number = session.shown
        body = jpeg(*session.latest, width=PHONE_WIDTH if self._from_phone() else VIDEO_WIDTH)
        self._send(body, "image/jpeg", {"X-Frame": str(number)})

    def _login(self, message: dict) -> None:
        try:
            token = self.server.phone.login(str(message.get("code", "")), self.client_address[0])
        except TooManyAttempts:
            self.send_error(429, f"too many wrong codes, wait {BLOCK_S:g} s")
            return
        if token is None:
            self.send_error(401)
            return
        # HttpOnly: no script can read it. Strict: the browser does not send it with a request made by another site.
        self._send(b"{}", "application/json", {"Set-Cookie": f"{COOKIE}={token}; HttpOnly; SameSite=Strict; Path=/"})

    def do_POST(self) -> None:
        # The body is read before any refusal: Windows resets a connection that closes with unread data,
        # and then the browser sees a network error in place of the 403 or 400.
        try:
            length = int(self.headers.get("Content-Length", 0))
        except ValueError:
            length = 0
        body = self.rfile.read(length) if 0 < length <= MAX_BODY else b""
        if not self._own_name():
            return
        login = self.path == "/login" and self._from_phone() and self.server.phone is not None
        if not login and not self._allowed():
            self.send_error(401)
            return
        # JSON only: a form on another web site cannot send this type without the browser asking us first.
        if not (login or self.path == "/api") or self.headers.get("Content-Type") != "application/json":
            self.send_error(400)
            return
        try:
            if not body:
                raise ValueError("bad length")
            message = json.loads(body)
            if not isinstance(message, dict):
                raise ValueError("not an object")
            if login:
                self._login(message)
                return
            # The phone flag is given only for a phone, so a call from this computer is the same as without --phone.
            reply = self.server.api(message, from_phone=True) if self._from_phone() else self.server.api(message)
        except PermissionError as error:
            self.send_error(403, str(error))
            return
        except (ValueError, TypeError, OverflowError, RecursionError):  # not JSON, or JSON made to break the reader
            self.send_error(400)
            return
        self._send(json.dumps(reply).encode(), "application/json")
