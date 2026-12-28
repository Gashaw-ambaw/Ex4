"""Who may use the dashboard from a phone (`run.py dashboard --phone`): one code per run, then a cookie.
What a phone may do is in server.py."""

from __future__ import annotations

import hmac
import secrets
import socket
import threading
import time

CODE_DIGITS = 8  # digits only: quick to type on a phone, and with the limit below too many to guess
MAX_WRONG = 5  # wrong codes from one address before it has to wait
BLOCK_S = 60.0
COOKIE = "dashboard_session"


class TooManyAttempts(Exception):
    """This address typed too many wrong codes and must wait."""


class PhoneAccess:
    """The code of this run and the phones that typed it. Only in memory: a restart asks for a new code."""

    def __init__(self, clock=time.monotonic) -> None:
        self.code = f"{secrets.randbelow(10 ** CODE_DIGITS):0{CODE_DIGITS}d}"
        self._clock = clock
        self._lock = threading.Lock()  # each request has its own thread: parallel guesses must all be counted
        self._tokens: list[str] = []
        self._wrong: dict[str, tuple[int, float]] = {}  # address -> (wrong codes, time of the last one)

    def login(self, code: str, address: str) -> str | None:
        """A new session token for the right code, None for a wrong one. Raises TooManyAttempts."""
        with self._lock:
            wrong, last = self._wrong.get(address, (0, 0.0))
            if wrong >= MAX_WRONG:
                if self._clock() - last < BLOCK_S:
                    raise TooManyAttempts  # also for the right code, or the block would tell a guesser that it is right
                wrong = 0
            if not hmac.compare_digest(code.encode(), self.code.encode()):  # takes the same time for every wrong code
                self._wrong[address] = (wrong + 1, self._clock())
                return None
            self._wrong.pop(address, None)
            token = secrets.token_urlsafe(32)
            self._tokens.append(token)
            return token

    def allows(self, cookies: str) -> bool:
        """True when the Cookie header holds a token that login() gave."""
        for part in cookies.split(";"):
            name, _, value = part.strip().partition("=")
            if name == COOKIE:
                with self._lock:
                    return any(hmac.compare_digest(value.encode(), token.encode()) for token in self._tokens)
        return False


def network_addresses(car_ip: str) -> list[str]:
    """The IPv4 addresses of this computer that a phone on the same network can open, the likeliest first."""
    found = []
    for target in (car_ip, "192.0.2.1"):  # the car's network, then the default route (an address reserved for examples)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            try:
                probe.connect((target, 9))  # UDP: nothing is sent, the system only chooses the network card
                found.append(probe.getsockname()[0])
            except OSError:
                pass  # no route that way
    try:
        found += [info[4][0] for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)]
    except OSError:
        pass  # the computer's name is not known on this network
    # 127.* is only this computer; 169.254.* means the network gave no address.
    return [a for a in dict.fromkeys(found) if not a.startswith(("127.", "169.254.", "0."))]
