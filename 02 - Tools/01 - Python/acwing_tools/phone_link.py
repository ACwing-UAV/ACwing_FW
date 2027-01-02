"""The conversation between the PC and the app (ADR 0035): records on a TCP connection, each one signed.

Who knows the code on the screen of the PC can talk, and nobody can change, repeat or invent a record. Nothing is secret:
the telemetry can be read by who listens on the network. The same in the app: ``src/pc/channel.ts``.

::

    both sides, once      "ACWING1\\n"  16 random bytes
    then records          length u16 (of kind + body)  kind u8  body  tag 16 bytes

The tag is HMAC-SHA256 of the number of the record and of the record, with a key for each direction and for each connection.
"""
from __future__ import annotations

import base64
import hashlib
import hmac
import os
import struct

MAGIC = b"ACWING1\n"
OPENING = len(MAGIC) + 16
TAG = 16
LONGEST = 4096
HELLO, FRAMES, PING, PONG, PROGRAMS = range(5)      # name; frames of the drone or orders; time; the same time; how many


class Broken(ValueError):
    """Not our app, or not our code."""


def new_code() -> str:
    """80 random bits, as 16 letters and digits."""
    return base64.b32encode(os.urandom(10)).decode()


def link_text(host: str, port: int, code: str) -> str:
    """What the app reads from the QR code. Only characters that make it small."""
    return f"ACWING:{host}:{port}:{code}"


def _mac(key: bytes, data: bytes) -> bytes:
    return hmac.new(key, data, hashlib.sha256).digest()


class Channel:
    """One side of one connection. ``opening`` goes out first; then ``seal`` what leaves, ``open`` what arrives."""

    def __init__(self, code: str, side: str = "pc", nonce: bytes | None = None):
        self._secret, self._side = base64.b32decode(code), side
        self._nonce = nonce or os.urandom(16)
        self.opening = MAGIC + self._nonce
        self._in = bytearray()
        self._out_key = self._in_key = None
        self._sent = self._seen = 0

    @property
    def ready(self) -> bool:
        return self._out_key is not None

    def seal(self, kind: int, body: bytes = b"") -> bytes:
        head = struct.pack("<HB", len(body) + 1, kind) + body
        tag = _mac(self._out_key, struct.pack("<I", self._sent) + head)[:TAG]
        self._sent += 1
        return head + tag

    def open(self, data: bytes) -> list[tuple[int, bytes]]:
        """The whole records up to now. Raises ``Broken``: then the connection has to be closed."""
        self._in += data
        out = []
        if not self.ready:
            if not MAGIC.startswith(bytes(self._in[:len(MAGIC)])):
                raise Broken("not the app")
            if len(self._in) < OPENING:
                return out
            other = bytes(self._in[len(MAGIC):OPENING])
            del self._in[:OPENING]
            both = self._nonce + other if self._side == "pc" else other + self._nonce
            pc, phone = _mac(self._secret, b"pc" + both), _mac(self._secret, b"phone" + both)
            self._out_key, self._in_key = (pc, phone) if self._side == "pc" else (phone, pc)
        while len(self._in) >= 2:
            n = self._in[0] | self._in[1] << 8
            if not 1 <= n <= LONGEST:
                raise Broken("wrong code")
            if len(self._in) < 2 + n + TAG:
                break
            head, tag = bytes(self._in[:2 + n]), bytes(self._in[2 + n:2 + n + TAG])
            if not hmac.compare_digest(tag, _mac(self._in_key, struct.pack("<I", self._seen) + head)[:TAG]):
                raise Broken("wrong code")
            self._seen += 1
            del self._in[:2 + n + TAG]
            out.append((head[2], head[3:]))
        return out
