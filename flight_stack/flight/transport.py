"""Byte transports for MAVLink: in-process (tests) and UDP on localhost only.

The real link and the fake vehicle both speak through this interface, so the
same code runs in deterministic tests and over a real socket. The serial
transport for the real flight controller is `flight.hw.serial_transport` (hardware
code lives in flight/hw/, CONTEXT.md rule 2).
"""

from __future__ import annotations

import collections
import ipaddress
import socket
from typing import Deque, Optional, Protocol, Tuple


class Transport(Protocol):
    def write(self, data: bytes) -> None: ...

    def read(self) -> bytes:
        """Every byte available right now (b'' if none). Never blocks."""
        ...

    def close(self) -> None: ...


class InProcessTransport:
    """One end of an in-memory byte pipe. Make two connected ends with `pair()`.

    `cut()` simulates an unplugged cable: bytes written in either direction are lost.
    """

    def __init__(self, inbox: Deque[bytes], outbox: Deque[bytes], wire: dict) -> None:
        self._in, self._out, self._wire = inbox, outbox, wire

    @staticmethod
    def pair() -> Tuple["InProcessTransport", "InProcessTransport"]:
        a_to_b: Deque[bytes] = collections.deque()
        b_to_a: Deque[bytes] = collections.deque()
        wire = {"connected": True}
        return InProcessTransport(b_to_a, a_to_b, wire), InProcessTransport(a_to_b, b_to_a, wire)

    def write(self, data: bytes) -> None:
        if self._wire["connected"]:
            self._out.append(bytes(data))

    def read(self) -> bytes:
        chunks = []
        while self._in:
            chunks.append(self._in.popleft())
        return b"".join(chunks)

    def cut(self) -> None:
        self._wire["connected"] = False
        self._in.clear()
        self._out.clear()

    def reconnect(self) -> None:
        self._wire["connected"] = True

    def close(self) -> None:
        self.cut()


def require_loopback(host: str) -> str:
    """Resolve host and refuse anything that isn't a loopback address (hard rule 1)."""
    addr = socket.gethostbyname(host) if host == "localhost" else host
    if not ipaddress.ip_address(addr).is_loopback:
        raise ValueError(f"refusing non-loopback address {host!r}: this stack only talks to localhost")
    return addr


class UdpTransport:
    """UDP on 127.0.0.1. Binds `local_port`; sends to `remote` (or to whoever wrote last)."""

    def __init__(self, local_port: int = 0, remote: Optional[Tuple[str, int]] = None) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", local_port))
        self.sock.setblocking(False)
        self.remote = (require_loopback(remote[0]), remote[1]) if remote else None

    @property
    def port(self) -> int:
        return self.sock.getsockname()[1]

    def write(self, data: bytes) -> None:
        if self.remote is None:
            return  # nobody to talk to yet
        try:
            self.sock.sendto(data, self.remote)
        except OSError:
            pass  # the peer isn't there (e.g. Windows ICMP reset); MAVLink tolerates loss

    def read(self) -> bytes:
        chunks = []
        while True:
            try:
                data, addr = self.sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:  # ConnectionResetError on Windows after an ICMP unreachable
                break
            if not ipaddress.ip_address(addr[0]).is_loopback:
                continue  # can't happen when bound to 127.0.0.1, but never accept it
            if self.remote is None:
                self.remote = addr
            chunks.append(data)
        return b"".join(chunks)

    def close(self) -> None:
        self.sock.close()
