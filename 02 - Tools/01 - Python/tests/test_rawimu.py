"""Raw record of the IMUs: the reader against a file written by the firmware's own code
(``04 - FC_H7_FW/Tests/raw_log_test FILE`` -> data/raw_sample.bin): two IMUs at 2000 Hz, 1.5 s armed with a
square wave of 200 Hz on the x axis of the sensors, then 1 s of nothing."""
import os
import struct

import numpy as np
import pytest

from acwing_tools import rawimu as ri
from acwing_tools.__main__ import main
from acwing_tools.common import Struct
from acwing_tools.telemetry import crc16ccitt

DATA = os.path.join(os.path.dirname(__file__), "data", "raw_sample.bin")


def test_read_sample():
    (r,) = ri.read(DATA)
    assert r.session == 1 and r.bad == 0 and r.lost == 0 and 2.4 < r.dur < 2.6
    assert r.info.fw == "0.52.0" and r.info.hw_rev == "A" and r.info.odr == 1920
    for k, u in enumerate(r.imu):
        assert abs(u.rate - 2000.0) < 1.0 and u.gyro_lost == u.acc_lost == u.reads_lost == u.gyro_clipped == 0 and u.jitter_us[1] < 1.0
        assert np.all(np.diff(u.t) > 0)
        ax = 1 - k                                   # sensor x is body y on the first IMU, body x on the second
        assert np.abs(u.gyro[:, ax]).max() == pytest.approx(np.radians(0.14 * 300))
        f, p = ri.spectrum(u.gyro, u.gyro_part, u.rate)
        hz, amp = ri.lines(f, p[:, ax])[0]
        assert abs(hz - 200.0) < 1.5
        assert amp == pytest.approx(4 / np.pi * np.radians(0.14 * 300) * np.sqrt(0.6), rel=0.25)


def test_lost_reads_and_blocks(tmp_path):
    """A block that is damaged: its reads are missing, the rest is split there and keeps its rate."""
    d = bytearray(open(DATA, "rb").read())
    d[100 * 512 + 200] ^= 0xFF
    f = tmp_path / "ACWING.RAW"
    f.write_bytes(d)
    (r,) = ri.read(str(f))
    u = r.imu[0]
    assert r.bad == 1 and 5 <= u.reads_lost <= 8 and len(np.unique(u.gyro_part)) == 2 and abs(u.rate - 2000.0) < 1.0


def test_sample_lost_inside():
    """One gyro sample missing in the FIFO: the counter of its tag tells it."""
    info = Struct(cycles_hz=400e6, odr=1920, dps=[0.14, 0.14], g=[1e-3, 1e-3], map=np.array([np.eye(3), np.eye(3)]))
    m, cnt = ri._Imu(), 0
    for i in range(100):
        if i == 50:
            cnt += 1
        m.seq.append(i % 256)
        m.cyc.append(i * 400000)
        m.data.append(struct.pack("<Bhhh", 1 << 3 | (cnt & 3) << 1, i, 0, 0))
        cnt += 1
    u = m.finish(info, 0, (0, 0.0, np.arange(100) / 1000.0))
    assert u.gyro_lost == 1 and u.reads_lost == 0 and len(np.unique(u.gyro_part)) == 2


def test_cycles_run_over():
    info = Struct(cycles_hz=400e6, odr=1000, dps=[0.14, 0.14], g=[1e-3, 1e-3], map=np.array([np.eye(3), np.eye(3)]))
    m = ri._Imu()
    t = np.arange(0, 40.0, 0.001)
    for i, x in enumerate(t):
        m.seq.append(i % 256)
        m.cyc.append(int(round(x * 400e6)) % 2 ** 32)
        m.data.append(struct.pack("<Bhhh", 1 << 3 | (i & 3) << 1, 0, 0, 0))
    u = m.finish(info, 0, (0, 5.0, t + 0.3))
    assert np.allclose(u.t, 5.0 + t, atol=1e-6)


def test_motor_beside():
    log = Struct(motor=Struct(n=3, t=np.array([1.0, 2.0, 3.0]), motors=np.array([4, 4, 4]),
                              rpm=np.vstack([np.full((1, 3), 12000.0), np.full((3, 3), 6000.0)])))
    m = ri.motor_hz(log, Struct(t0=0.0, dur=5.0))
    assert m[1][1] == pytest.approx(200.0)
    assert ri.beside(200.0, m) == "M1 M2x2 M3x2 M4x2" and ri.beside(150.0, m) == ""


def test_cli(tmp_path, capsys):
    assert main(["raw", DATA, "--csv", str(tmp_path), "--plot", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "IMU 2: 2000" in out and "gyro rms" in out and "200 Hz" in out
    assert len(list(tmp_path.glob("*.csv"))) == 4 and len(list(tmp_path.glob("*.png"))) == 1
    bad = tmp_path / "x.raw"
    bad.write_bytes(b"\0" * 1024)
    assert main(["raw", str(bad)]) == 2


def test_crc_is_the_one_of_the_blocks():
    b = bytearray(open(DATA, "rb").read()[512:1024])
    crc = struct.unpack_from("<H", b, 24)[0]
    b[24:26] = b"\0\0"
    assert crc16ccitt(bytes(b)) == crc
