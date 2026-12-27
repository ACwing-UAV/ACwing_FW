"""Flight logs: decoder against a log written by the firmware's own code (host
test ``00 - FC_FW/Tests/host/test_log.c`` → data/flightlog_sample.bin), and
the USB download client against an emulated drone."""
import os
import struct

import numpy as np
import pytest

from acwing_tools import flightlog as fl
from acwing_tools.__main__ import main
from acwing_tools.telemetry import crc16ccitt, encode_frame, parse_telemetry

DATA = os.path.join(os.path.dirname(__file__), "data", "flightlog_sample.bin")


def test_crc8():
    assert fl.crc8(b"123456789") == 0xF4            # CRC-8/SMBUS check value


def test_decode_sample():
    L = fl.decode_log(open(DATA, "rb").read())
    assert L.bad == 0 and L.unknown == 0 and L.sectors == 6
    assert L.info.fw == "0.5.0" and L.info.hw_rev == "N" and L.info.format == 1
    assert 345 <= L.att.n <= 360 and L.vert.n == L.att.n
    assert np.all(np.diff(L.att.t) > 0) and np.allclose(np.diff(L.att.t), 0.02)
    assert np.allclose(L.att.q[0], 1.0) and np.allclose(L.att.acc[2], 1.0)
    # the test writes gyro x = (t/20 % 1000) / 1000 rad/s
    expect = (np.round(L.att.t * 1000) / 20 % 1000) / 1000
    assert np.allclose(L.att.gyro[0], expect, atol=1e-3)
    assert np.allclose(L.vert.h, 1.0) and np.allclose(L.vert.baro_pa, 101000) and np.all(np.isnan(L.vert.tof))
    assert L.flight.n >= 68 and L.power.n >= 68 and L.drop.n == 0
    assert np.allclose(L.power.vbat, 3.9) and np.all(L.power.present == 1) and np.all(L.power.cells == 1)
    assert L.event.name == ["ARMED", "DISARMED"]
    # LR_TIME: the test sets 1793000000.250 UTC, tz +60 min, 1 s before arming
    assert L.time.n == 1 and L.time.t[0] == L.info.t0_ms / 1000 and L.wallclock.tz_min == 60
    assert abs(L.wallclock.offset_s - (1793000000.25 - 11.0)) < 0.01
    assert any(x.startswith("started on 2026-10-26") for x in fl.summary(L))
    assert L.flight.armed.max() == 1 and L.flight.armed[-1] == 0


def test_decode_motors(tmp_path):
    """LR_MOTOR, written by logf_motors() of the firmware: hexa, motor 3 stops at 10 s."""
    L = fl.decode_log(open(os.path.join(os.path.dirname(DATA), "motorlog_sample.bin"), "rb").read())
    M = L.motor
    assert L.bad == 0 and L.unknown == 0 and M.n == 400 and np.allclose(np.diff(M.t), 0.05)
    assert np.all(M.motors == 6) and np.all(M.poles == 14)
    assert np.isclose(M.rpm[0, 0], 100000 / 7) and np.isclose(M.rpm[1, 10], 102000 / 7)
    assert np.all(M.rpm[2, 200:210] == 0) and np.all(np.isnan(M.rpm[2, 210:])) and np.all(np.isnan(M.rpm[6:]))
    assert np.all(M.temp[0] == -5) and np.all(M.temp[1] == 31) and np.all(np.isnan(M.temp[7]))
    assert np.all(M.suspect[200:] == 4) and np.all(M.lost[:210] == 0) and np.all(M.lost[210:] == 4)
    assert np.allclose(M.missing[:, -1], [-0.25, 0.123]) and np.all(M.pct[2, 210:] == 0) and M.pct[5, 0] == 45
    assert any(x.startswith("motors: 6, max ") for x in fl.summary(L))
    rows = open([f for f in fl.save_csv(L, str(tmp_path), "m") if f.endswith("m_motor.csv")][0]).read().splitlines()
    assert len(rows) == 401 and rows[0].startswith("t_s,motors,poles,suspect,lost,missing0,missing1,pct0") and rows[0].endswith("temp7")


def test_decode_nav(tmp_path):
    """LR_NAV, written by logf_nav() of the firmware: 2 m/s to the north, receiver lost at 20 s, heading wrong at 25 s."""
    L = fl.decode_log(open(os.path.join(os.path.dirname(DATA), "navlog_sample.bin"), "rb").read())
    N = L.nav
    assert L.bad == 0 and L.unknown == 0 and N.n == 300 and np.allclose(np.diff(N.t), 0.1)
    assert np.allclose(N.origin[:, 0], [41.9000123, -123.456789], atol=1e-9)
    assert np.allclose(np.diff(N.p[0]), 0.2) and np.allclose(N.p[1], -12.34) and np.allclose(N.v[:, 0], [2.0, -0.5])
    assert np.allclose(N.gnss_p[:, 0], [-0.25, -12.0]) and np.allclose(N.gnss_v[:, 0], [1.9, -0.4]) and np.allclose(N.sd, 0.8)
    assert np.allclose(N.decl, 4.01) and N.refused[-1] == 2 and np.all(N.heading_err == 0) and np.all(N.heading_known)
    assert N.accurate.sum() == 200 and N.usable.sum() == 215 and N.heading_wrong.sum() == 50
    rows = open([f for f in fl.save_csv(L, str(tmp_path), "n") if f.endswith("n_nav.csv")][0]).read().splitlines()
    assert len(rows) == 301 and rows[1].startswith("5,41.9000123,-123.456789,0,-12.34,2,-0.5,")


def test_decode_damaged():
    d = bytearray(open(DATA, "rb").read())
    d[fl.SECTOR + 100] ^= 0x55                       # a record in sector 1
    d[3 * fl.SECTOR + 2] ^= 0x01                     # header of sector 3
    L = fl.decode_log(bytes(d))
    L0 = fl.decode_log(open(DATA, "rb").read())
    assert L.bad == 2 and L.sectors == L0.sectors - 1
    assert 0 < L.att.n < L0.att.n and np.all(np.diff(L.att.t) > 0)


# ---------------------------------------------------------------- emulated drone
class FakeFC:
    """Answers LOG_LIST / LOG_READ / LOG_ERASE like log_task.c, through bytes."""

    def __init__(self, logs, armed=False):
        self.logs = dict(logs)
        self.armed = armed
        self.rx = b""
        self.out = bytearray()
        self.reads = 0

    def write(self, b):
        frames, self.rx = parse_telemetry(self.rx + bytes(b))
        for f in frames:
            assert f.type == fl.FT_CMD
            self.cmd(f.payload[0], f.payload[1], f.payload[2:])

    def ack(self, op, seq, res, why=0):
        self.out += encode_frame(fl.FT_ACK, bytes([op, seq, res, why]))

    def cmd(self, op, seq, a):
        if op == fl.OP_LOG_LIST:
            ids = sorted(self.logs)
            for k, i in enumerate(ids):
                n = len(self.logs[i])
                self.out += encode_frame(fl.FT_LOG_ENTRY, struct.pack("<HBBBHII", i, k, len(ids), 0,
                                                                      n // 4096, 1000 * i, n))
            self.ack(op, seq, 0)                          # after the entries, as log_task.c
        elif op == fl.OP_LOG_READ:
            if self.armed:
                return self.ack(op, seq, 1, 8)
            i, off, n = struct.unpack("<HII", a)
            if i not in self.logs:
                return self.ack(op, seq, 3, 14)
            self.reads += 1
            d = self.logs[i][off:off + n]
            for k in range(0, len(d), 240):
                self.out += encode_frame(fl.FT_LOG_DATA, struct.pack("<HI", i, off + k) + d[k:k + 240])
            self.ack(op, seq, 0)
        elif op == fl.OP_SET_TIME:
            self.time = struct.unpack("<IHh", a)
            self.ack(op, seq, 0)
        elif op == fl.OP_LOG_ERASE:
            self.ack(op, seq, 5)
            self.logs.clear()
            self.ack(op, seq, 0)
        else:
            self.ack(op, seq, 4)

    def read(self, n):
        n = min(n, 1000)                              # the USB delivers in pieces
        d, self.out = bytes(self.out[:n]), self.out[n:]
        return d

    def close(self):
        pass


def test_link_list_read_erase(tmp_path):
    sample = open(DATA, "rb").read()
    dev = FakeFC({3: sample, 7: bytes(range(256)) * 32})
    link = fl.FcLink(dev, timeout=0.5)
    assert link.set_time(1793000000.5) and dev.time[0] == 1793000000 and dev.time[1] == 500
    logs = link.list_logs()
    assert [e.id for e in logs] == [3, 7] and logs[0].bytes == len(sample) and logs[1].t0_ms == 7000
    got = link.read_log(3, len(sample), chunk=10000)
    assert got == sample and dev.reads == 3          # 24576 B in 10000-byte commands
    files = fl.download_all(link, str(tmp_path))
    assert [os.path.basename(f) for f in files] == ["acwing_flight_00003.bin", "acwing_flight_00007.bin"]
    assert open(files[1], "rb").read() == bytes(range(256)) * 32
    link.erase()
    assert link.list_logs() == []


class ChattyFC(FakeFC):
    """Firmware >= 0.6.0: the USB port also streams telemetry; this one loses the ACK of LOG_LIST."""

    def cmd(self, op, seq, a):
        if op != fl.OP_LOG_LIST:
            return super().cmd(op, seq, a)

    def read(self, n):
        self.out += encode_frame(0x06, bytes(25))     # FLIGHT, as the ground link sends it
        return super().read(n)


def test_link_timeout_with_telemetry():
    import time as _t
    link = fl.FcLink(ChattyFC({}), timeout=0.3)
    t0 = _t.monotonic()
    with pytest.raises(fl.LinkError, match="no answer"):
        link.list_logs()                              # telemetry keeps coming, the ACK never does
    assert _t.monotonic() - t0 < 2.0


class FakeBle(FakeFC):
    """The drone seen over BLE: raw commands, the last flight only, no erase."""

    def write(self, b):
        b = bytes(b)
        self.cmd(b[0], b[1], b[2:])

    def cmd(self, op, seq, a):
        last = max(self.logs) if self.logs else None
        if op == fl.OP_LOG_LIST:
            if last is not None:
                n = len(self.logs[last])
                self.out += encode_frame(fl.FT_LOG_ENTRY, struct.pack("<HBBBHII", last, 0, 1, 0, n // 4096, 0, n))
            return self.ack(op, seq, 0)
        if op == fl.OP_LOG_READ and struct.unpack_from("<H", a)[0] != last:
            return self.ack(op, seq, 1, 14)
        if op == fl.OP_LOG_ERASE:
            return self.ack(op, seq, 4)
        return super().cmd(op, seq, a)


def test_link_ble_last_flight():
    sample = open(DATA, "rb").read()
    dev = FakeBle({2: b"\xff" * 4096, 5: sample})
    link = fl.FcLink(dev, timeout=0.5, raw=True)
    logs = link.list_logs()
    assert [e.id for e in logs] == [5]
    assert link.read_log(5, len(sample), chunk=32 * 1024) == sample
    with pytest.raises(fl.LinkError, match="not the last flight"):
        link.read_log(2, 4096)
    with pytest.raises(fl.LinkError, match="UNSUPPORTED"):
        link.erase()


def test_link_errors():
    link = fl.FcLink(FakeFC({1: b"\xff" * 4096}, armed=True), timeout=0.3)
    with pytest.raises(fl.LinkError, match="ARMED"):
        link.read_log(1, 4096)
    link = fl.FcLink(FakeFC({}), timeout=0.3)
    with pytest.raises(fl.LinkError, match="OUT_OF_RANGE"):
        link.read_log(9, 4096)

    class Silent:
        def write(self, b): pass
        def read(self, n): return b""
    with pytest.raises(fl.LinkError, match="no answer"):
        fl.FcLink(Silent(), timeout=0.2).list_logs()


def test_cli_decode(tmp_path, capsys):
    assert main(["log", "decode", DATA, "--csv", str(tmp_path), "--mat", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "ARMED" in out and "firmware 0.5.0" in out
    names = sorted(os.listdir(tmp_path))
    assert "flightlog_sample_att.csv" in names and "flightlog_sample.mat" in names
    rows = open(tmp_path / "flightlog_sample_event.csv").read().splitlines()
    assert rows[0].startswith("t_s,level,code,arg") and rows[1].endswith("ARMED")
    import scipy.io as sio
    F = sio.loadmat(tmp_path / "flightlog_sample.mat", squeeze_me=True, struct_as_record=False)["F"]
    assert F.att.q.shape[0] == 4 and F.info.fw == "0.5.0"
    assert main(["log", "list"]) == 2                # no port
    assert main(["log", "erase", "--ble"]) == 2      # erase is USB only


def _ring(first_sector, logs, size=16):
    """ACWING.LOG with these logs (id, sectors), written from first_sector on."""
    sample = open(DATA, "rb").read()
    ring, serial, at = bytearray(b"\xFF" * (size * fl.SECTOR)), 0, first_sector
    for log_id, n in logs:
        for k in range(n):
            s = bytearray(sample[k * fl.SECTOR:(k + 1) * fl.SECTOR])
            serial += 1
            struct.pack_into("<IIHH", s, 0, fl.LOG_MAGIC, serial, log_id, k)
            struct.pack_into("<H", s, 18, crc16ccitt(bytes(s[:18])))
            ring[at * fl.SECTOR:(at + 1) * fl.SECTOR] = s
            at = (at + 1) % size
    return bytes(ring)


def test_split_card(tmp_path, capsys):
    # the second log goes round the end of the file, the third overwrites the start of the first
    ring = _ring(9, [(7, 5), (8, 6), (9, 6)])
    logs = fl.split_ring(ring)
    assert list(logs) == [7, 8, 9]
    assert [len(b) // fl.SECTOR for b in logs.values()] == [4, 6, 6]
    whole, cut = fl.decode_log(logs[8]), fl.decode_log(logs[7])
    ref = fl.decode_log(open(DATA, "rb").read())
    assert whole.bad == 0 and whole.att.n == ref.att.n and np.array_equal(whole.att.t, ref.att.t)
    assert cut.info is None and 0 < cut.att.n < ref.att.n
    card = tmp_path / "ACWING.LOG"
    card.write_bytes(ring)
    assert main(["log", "split", str(card), "--out-dir", str(tmp_path / "out")]) == 0
    assert sorted(os.listdir(tmp_path / "out")) == [f"acwing_flight_{i:05d}.bin" for i in (7, 8, 9)]
    assert main(["log", "decode", str(card)]) == 2 and "log split" in capsys.readouterr().err
    assert main(["log", "decode", str(tmp_path / "out" / "acwing_flight_00008.bin")]) == 0
    assert fl.split_ring(b"\xFF" * 40960) == {} and main(["log", "split"]) == 2
