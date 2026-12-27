"""Firmware update of the STM32H743 from the PC, over USB or BLE: ``acwing-tools fw`` (ADR 0024).

* ``info``  what runs on the drone, and whether it is confirmed;
* ``flash`` sends a signed image (``*.signed.bin``), starts it and waits until the new firmware is confirmed.

The drone takes the bytes in order and says how far it is (FW frame): the sender never goes beyond ``next + room`` and
goes back to ``next`` when it stops moving. Interrupted, the same file goes on from there.
"""
from __future__ import annotations

import struct
import time
from typing import Callable, Optional

from .common import Struct

FT_FW = 0x12
INFO, BEGIN, DATA, APPLY, ABORT = 0x60, 0x61, 0x62, 0x63, 0x64
IDLE, ERASING, RECEIVING, CHECKING, READY, RESTARTING, FAILED = range(7)
PHASES = ("idle", "erasing", "receiving", "checking", "ready", "restarting", "failed")
ERRORS = {0: "", 1: "the flash does not take it", 2: "image damaged, signed with another key or for another board",
          3: "no data for 2 minutes"}
_FW = struct.Struct("<5BHIII4s8s8s")
STALL_S = 0.5


class UpdateError(RuntimeError):
    pass


class WrongFirmware(UpdateError):
    """After the restart another image runs: waiting does not help."""


def parse_image(data: bytes) -> Struct:
    """Header and TLVs of an MCUboot image: size, version, id (start of the SHA-256) and board (start of the class id)."""
    if len(data) < 32 or struct.unpack_from("<I", data)[0] != 0x96F3B83D:
        raise UpdateError("not a signed firmware (*.signed.bin)")
    hdr, prot, size = struct.unpack_from("<HHI", data, 8)
    major, minor, rev = struct.unpack_from("<BBH", data, 20)
    tlv, end = {}, hdr + size
    for magic in ((0x6908, 0x6907) if prot else (0x6907,)):
        if end + 4 > len(data) or struct.unpack_from("<H", data, end)[0] != magic:
            raise UpdateError("the file is cut or damaged")
        at, end = end + 4, end + struct.unpack_from("<H", data, end + 2)[0]
        if end > len(data):
            raise UpdateError("the file is cut or damaged")
        while at + 4 <= end:
            kind, n = struct.unpack_from("<HH", data, at)
            tlv[kind] = data[at + 4:at + 4 + n]
            at += 4 + n
    if len(tlv.get(0x10, b"")) != 32:
        raise UpdateError("the file has no SHA-256")
    return Struct(data=bytes(data[:end]), size=end, version=f"{major}.{minor}.{rev}", id=tlv[0x10][:8],
                  board=tlv.get(0x75, b"")[:4])


def parse_fw(p: bytes) -> Struct:
    phase, error, flags, progress, chunk, room, nxt, size, top, board, ident, run = _FW.unpack_from(p)
    return Struct(phase=phase, error=error, confirmed=bool(flags & 1), progress=progress, chunk=chunk, room=room,
                  next=nxt, size=size, max=top, board=board, id=ident, run=run)


class Updater:
    """``link`` is a :class:`acwing_tools.cmdtest.CmdLink`."""

    def __init__(self, link, progress: Optional[Callable[[str, float], None]] = None):
        self.link, self.progress = link, progress or (lambda what, part: None)
        self.last: Optional[Struct] = None

    def _take(self, frames) -> bool:
        got = [f for f in frames if f.type == FT_FW and len(f.payload) >= _FW.size]
        if got:
            self.last = parse_fw(got[-1].payload)
        return bool(got)

    def _command(self, op: int, payload: bytes = b"") -> None:
        from .cmdtest import fmt_ack
        r = self.link.send(op, payload)
        self._take(r.frames)
        a = r.acks[0] if r.acks else None
        if a is None:
            raise UpdateError("the drone does not answer")
        if a[0] == 4:
            raise UpdateError("this firmware cannot update itself: use the debugger once")
        if a[0] != 0:
            raise UpdateError(f"refused: {fmt_ack(a)}")

    def info(self) -> Struct:
        self.last = None
        self._command(INFO)
        t_end = time.monotonic() + self.link.wait
        while self.last is None and time.monotonic() < t_end:
            self._take(self.link.frames(0.02))
        if self.last is None:
            raise UpdateError("the drone does not tell the state of its firmware")
        return self.last

    def _until(self, phases, seconds: float, what: str) -> None:
        t_end, asked = time.monotonic() + seconds, time.monotonic()
        while self.last.phase not in phases:
            if self.last.phase == FAILED:
                raise UpdateError(ERRORS.get(self.last.error, f"error {self.last.error}"))
            if time.monotonic() > t_end:
                raise UpdateError(f"{what}: no answer")
            if not self._take(self.link.frames(0.02)) and time.monotonic() - asked > 1.0:
                asked = time.monotonic()
                self.info()
            if self.last.phase == ERASING:
                self.progress("erase", self.last.progress / 100.0)

    def send(self, image: Struct) -> None:
        """Until the drone has the whole image and its signature is good."""
        m = self.info()
        if image.size > m.max:
            raise UpdateError(f"the image is too long: {image.size} B, at most {m.max}")
        if image.board != m.board:
            raise UpdateError("the file is for another board")
        if m.phase in (ERASING, RECEIVING, CHECKING) and m.id != image.id:
            self._command(ABORT)
            t_end = time.monotonic() + 5.0                      # the sector being erased comes to its end
            while self.info().phase != IDLE and time.monotonic() < t_end:
                pass
        self._command(BEGIN, struct.pack("<I", image.size) + image.id)
        self.info()
        self._until((RECEIVING, CHECKING, READY), 60.0, "erase")
        at = seen = self.last.next
        moved = asked = time.monotonic()
        while self.last.phase == RECEIVING:
            m, now = self.last, time.monotonic()
            if m.next != seen:
                seen, moved = m.next, now
            if now - moved > 30.0:
                raise UpdateError("the drone takes no more data")
            if at < m.next or (now - moved > STALL_S and now - asked > STALL_S):
                at, asked = m.next, now
            sent = 0
            while at < min(m.next + m.room, image.size) and sent < 8:
                block = image.data[at:min(at + m.chunk, m.next + m.room, image.size)]
                self.link.write(DATA, struct.pack("<I", at) + block, seq=0)
                at += len(block)
                sent += 1
            if not self._take(self.link.poll()) and not sent:
                time.sleep(0.002)
            self.progress("send", self.last.next / image.size)
        self._until((READY,), 20.0, "check")

    def start(self) -> None:
        self._command(APPLY)


def wait_confirmed(reopen: Callable[[], object], image: Struct, seconds: float = 150.0,
                   progress: Optional[Callable[[str, float], None]] = None) -> None:
    """After the restart: the link comes back, the new image runs, and it confirms itself."""
    t_end, why = time.monotonic() + seconds, "the drone does not come back"
    seen = False
    while time.monotonic() < t_end:
        link = None
        try:
            link = reopen()
            u = Updater(link, progress)
            while time.monotonic() < t_end:
                m = u.info()
                if m.run != image.id:
                    if m.phase == RESTARTING:
                        break
                    raise WrongFirmware("the drone went back to the previous firmware" if seen else
                                        "the bootloader did not start the new firmware")
                seen, why = True, "the new firmware is not confirmed: at the next restart the drone goes back to the previous one"
                if m.confirmed:
                    return
                if progress:
                    progress("confirm", 0.0)
                time.sleep(1.0)
        except WrongFirmware:
            raise
        except Exception:                                       # the port is not there yet, or silent
            pass
        finally:
            if link is not None:
                link.close()
        time.sleep(1.0)
    raise UpdateError(why)
