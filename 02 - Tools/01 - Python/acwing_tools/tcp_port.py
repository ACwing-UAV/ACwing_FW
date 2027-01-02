"""A TCP connection with the face of a serial port: the simulator and ``acwing-tools phone`` are reached like this (``tcp:127.0.0.1:5770``)."""
from __future__ import annotations

import select
import socket
import time

PREFIX = "tcp:"


def address(name: str) -> tuple[str, int]:
    """``tcp:127.0.0.1:5770`` to host and port."""
    host, _, port = name[len(PREFIX):].rpartition(":")
    if not host or not port.isdigit():
        raise ValueError(f"{name}: write it as tcp:127.0.0.1:5770")
    return host, int(port)


class TcpPort:
    """What the tools use of ``serial.Serial``: ``in_waiting``, ``read``, ``write``, ``reset_input_buffer``, ``close``."""

    def __init__(self, name: str, timeout: float = 0.05):
        self._timeout, self._in = timeout, bytearray()
        try:
            self._s = socket.create_connection(address(name), timeout=3.0)
        except OSError as e:
            raise OSError(f"{name}: {e.strerror or e}. Start the simulator, or: acwing-tools phone") from None
        self._s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def _take(self, wait_s: float):
        if select.select([self._s], [], [], wait_s)[0]:
            data = self._s.recv(65536)
            if not data:
                raise OSError("the other side closed the connection")
            self._in += data

    @property
    def in_waiting(self) -> int:
        self._take(0.0)
        return len(self._in)

    def read(self, n: int = 1) -> bytes:
        end = time.monotonic() + self._timeout
        while len(self._in) < n:
            left = end - time.monotonic()
            if left <= 0:
                break
            self._take(left)
        out = bytes(self._in[:n])
        del self._in[:n]
        return out

    def write(self, data: bytes) -> int:
        self._s.sendall(data)
        return len(data)

    def reset_input_buffer(self):
        while self.in_waiting:
            self._in.clear()

    def close(self):
        self._s.close()
