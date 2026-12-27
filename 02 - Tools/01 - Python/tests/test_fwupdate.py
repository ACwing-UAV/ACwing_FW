"""acwing-tools fw: the parser of the image and the sender, against a drone with the rules of fw_update.c."""
import hashlib
import random
import struct

import pytest

from acwing_tools import cmdtest as ct, fwupdate as fw
from acwing_tools.flightlog import FT_ACK, FT_CMD
from acwing_tools.telemetry import encode_frame, parse_telemetry

BOARD = bytes.fromhex("aa4e9394c0675509")


def image(n=30000, seed=1, board=BOARD, version=(0, 47, 0)):
    body = random.Random(seed).randbytes(n)
    prot = struct.pack("<HHHH", 0x6908, 8 + len(board), 0x75, len(board)) + board if board else b""
    head = struct.pack("<IIHHII", 0x96F3B83D, 0, 1024, len(prot), n, 0) + struct.pack("<BBHI", *version, 0)
    data = head.ljust(1024, b"\0") + body + prot
    sha = hashlib.sha256(data).digest()
    return data + struct.pack("<HHHH", 0x6907, 40, 0x10, 32) + sha


class Drone:
    in_waiting = 4096

    def __init__(self, raw=False, loss=0.0, run=b"\1" * 8):
        self.raw, self.loss, self.rng, self.out, self.rest = raw, loss, random.Random(3), bytearray(), b""
        self.phase, self.error, self.confirmed, self.id, self.run_id = fw.IDLE, 0, 1, bytes(8), run
        self.got, self.size, self.good, self.began, self.too_far, self.taken = bytearray(), 0, True, 0, 0, 1 << 30

    def write(self, b):
        cmds = [bytes(b)]
        if not self.raw:
            frames, self.rest = parse_telemetry(self.rest + bytes(b))
            cmds = [f.payload for f in frames if f.type == FT_CMD]
        for c in cmds:
            self.cmd(c)

    def read(self, n):
        if self.phase == fw.ERASING:
            self.phase = fw.RECEIVING
            self.tell()
        elif self.phase == fw.CHECKING:
            self.phase, self.error = (fw.READY, 0) if self.good else (fw.FAILED, 2)
            self.tell()
        d, self.out = bytes(self.out[:n]), self.out[n:]
        return d

    def close(self):
        pass

    def tell(self):
        room = min(6144, self.size - len(self.got)) if self.phase == fw.RECEIVING else 0
        self.out += encode_frame(fw.FT_FW, fw._FW.pack(self.phase, self.error, self.confirmed, 0, 240 if not self.raw else 14, room,
                                                       len(self.got), self.size, 655360, BOARD[:4], self.id, self.run_id))

    def cmd(self, c):
        op, seq, p = c[0], c[1], c[2:]
        if op == fw.DATA:
            off = struct.unpack_from("<I", p)[0]
            if off + len(p) - 4 > min(self.size, len(self.got) + 6144):
                self.too_far += 1
            if self.phase == fw.RECEIVING and off == len(self.got) and self.rng.random() >= self.loss and len(self.got) < self.taken:
                self.got += p[4:]
                if len(self.got) == self.size:
                    self.phase = fw.CHECKING
            if self.rng.random() < 0.5:
                self.tell()
            return
        res = 0
        if op == fw.BEGIN:
            size, ident = struct.unpack("<I8s", p)
            if self.phase == fw.RECEIVING and ident != self.id:
                res = 2
            elif self.phase not in (fw.RECEIVING, fw.READY):
                self.phase, self.size, self.id, self.got, self.error = fw.ERASING, size, ident, bytearray(), 0
                self.began += 1
        elif op == fw.ABORT:
            self.phase = fw.IDLE
        elif op == fw.APPLY:
            res = 0 if self.phase == fw.READY else 1
            self.phase = fw.RESTARTING if not res else self.phase
        self.tell()
        self.out += encode_frame(FT_ACK, bytes([op, seq, res, 0]))


def updater(**kw):
    d = Drone(**kw)
    return fw.Updater(ct.CmdLink(d, "ble" if d.raw else "usb", d.raw, wait=0.3)), d


def test_parse_image():
    data = image()
    m = fw.parse_image(data + b"\xff" * 100)            # what follows the TLVs is not sent
    assert m.version == "0.47.0" and m.size == len(data) and m.board == BOARD[:4] and m.data == data
    assert m.id == data[-32:-24]
    for bad in (b"", data[:20], data[:-1], b"\0" * 5000, data[:1024 + 30000] + b"\0" * 60, image(board=b"")[:-36]):
        with pytest.raises(fw.UpdateError):
            fw.parse_image(bad)


@pytest.mark.parametrize("raw,loss", [(False, 0.0), (False, 0.02), (True, 0.0)])
def test_send(raw, loss, monkeypatch):
    monkeypatch.setattr(fw, "STALL_S", 0.02)
    u, d = updater(raw=raw, loss=loss)
    im = fw.parse_image(image())
    u.send(im)
    assert bytes(d.got) == im.data and d.phase == fw.READY and d.too_far == 0
    u.start()
    assert d.phase == fw.RESTARTING


def test_goes_on_after_an_interruption():
    u, d = updater()
    im = fw.parse_image(image())
    d.phase, d.size, d.id, d.got = fw.RECEIVING, im.size, im.id, bytearray(im.data[:12345])
    u.send(im)
    assert bytes(d.got) == im.data and d.began == 0


def test_another_file_replaces_the_one_that_was_arriving():
    u, d = updater()
    d.phase, d.size, d.id, d.got = fw.RECEIVING, 5000, b"x" * 8, bytearray(100)
    im = fw.parse_image(image())
    u.send(im)
    assert bytes(d.got) == im.data and d.began == 1


def test_refused_files():
    u, d = updater()
    with pytest.raises(fw.UpdateError, match="another board"):
        u.send(fw.parse_image(image(board=b"\7" * 16)))
    with pytest.raises(fw.UpdateError, match="too long"):
        u.send(fw.parse_image(image(700000)))
    assert d.began == 0
    d.good = False
    with pytest.raises(fw.UpdateError, match="another key"):
        u.send(fw.parse_image(image()))


def test_confirmation():
    im = fw.parse_image(image())
    drones = [Drone(run=im.id)]

    def opener(fails=[2]):
        if fails[0]:
            fails[0] -= 1
            raise OSError("no port")
        return ct.CmdLink(drones[0], "usb", False, wait=0.2)
    fw.time, real = type("T", (), {"monotonic": staticmethod(fw.time.monotonic), "sleep": staticmethod(lambda s: None)}), fw.time
    try:
        fw.wait_confirmed(opener, im, seconds=5)
        drones[0] = Drone(run=b"\2" * 8)
        with pytest.raises(fw.WrongFirmware, match="did not start"):
            fw.wait_confirmed(opener, im, seconds=5)
        drones[0] = Drone(run=im.id)
        drones[0].confirmed = 0
        with pytest.raises(fw.UpdateError, match="not confirmed"):
            fw.wait_confirmed(opener, im, seconds=0.5)
    finally:
        fw.time = real
