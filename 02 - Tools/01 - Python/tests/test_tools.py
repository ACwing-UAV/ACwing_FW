"""Viewer (headless replay), log I/O, magnetometer calibration, sniffer, CLI."""
import numpy as np
import pytest

from acwing_tools.__main__ import main
from acwing_tools.capture import tlm_sniffer
from acwing_tools.logio import load_log, save_log
from acwing_tools.magcalib import calib_mag_axes, fit_hard_iron, mag_check, signed_permutations
from acwing_tools.serial_io import FileSource
from acwing_tools.simulate import write_stream
from acwing_tools.viewer import LiveViewer


def _replay_log(tmp_path, **kw):
    sim = write_stream(str(tmp_path / "sim.bin"), **kw)
    v = LiveViewer(FileSource(sim, rate=None, chunk=777), log_dir=str(tmp_path),
                   stop_at_eof=True, show=False)
    L = v.run()
    return v, L, sim


def test_viewer_replay_log_and_bin(tmp_path):
    v, L, sim = _replay_log(tmp_path, duration=10.0)
    assert L.seq.size == 2400 and v.n_lost == 0 and L.init is not None
    assert len(L.status) == 101
    assert open(v.bin_file, "rb").read() == open(sim, "rb").read()
    L2 = load_log(v.log_file)
    assert np.allclose(L2.q, L.q) and L2.init.fs == 240 and len(L2.status) == len(L.status)
    assert "Filter" not in v.status_text() and "roll" in v.status_text()


def test_log_roundtrip(tmp_path):
    _, L, _ = _replay_log(tmp_path, duration=2.0)
    L.resetAt = np.array([10.0])
    save_log(str(tmp_path / "x.mat"), L)
    L2 = load_log(str(tmp_path / "x.mat"))
    for k in ("seq", "t_us", "q", "bias", "acc", "gyro", "mag", "flags"):
        assert np.allclose(L2[k], L[k])
    assert L2.resetAt.tolist() == [10.0]


def test_calib_mag_axes_recovers_map_and_offset(tmp_path):
    M = np.array([[0.0, 1, 0], [-1, 0, 0], [0, 0, -1]])          # left-handed, as the real sensor
    _, L, _ = _replay_log(tmp_path, duration=40.0, axis_map=M, hard_iron=(-20.0, 35.0, 8.0))
    out = calib_mag_axes(L, verbose=False)
    assert len(signed_permutations()) == 24
    assert np.array_equal(out.M, M)
    assert np.allclose(out.hardIronBody, [-20, 35, 8], atol=0.2)
    assert out.ratio > 3
    assert abs(out.dip - np.degrees(np.arctan2(40, 20))) < 3


def test_sign_of_the_field(tmp_path):
    """M and -M fit the gyro equally well: gravity and the hemisphere decide (ADR 0029)."""
    M = np.diag([-1.0, 1.0, 1.0])
    _, L, _ = _replay_log(tmp_path, duration=40.0, axis_map=M, hard_iron=(-20.0, 35.0, 8.0))
    with pytest.warns(UserWarning, match="determinant"):           # the wrong hemisphere: the opposite map, and a warning
        out = calib_mag_axes(L, verbose=False, dip=-60)
    assert np.array_equal(out.M, -M) and np.allclose(out.hardIronBody, [20, -35, -8], atol=0.2)
    # a log of firmware 0.49, which had every sign reversed, gives the right absolute values
    raw = L.mag.copy()
    L.mag = -M @ raw - np.array([[20.0], [-35.0], [-8.0]])
    out = calib_mag_axes(L, verbose=False, map_fw=(-M).ravel(), hard_iron_fw=[20, -35, -8])
    assert np.array_equal(out.M, M) and np.allclose(out.hardIronBody, [-20, 35, 8], atol=0.2)
    assert mag_check(L, verbose=False).verdict == "reversed"
    L.mag = M @ raw - np.array([[-20.0], [35.0], [8.0]])
    assert mag_check(L, verbose=False).verdict == "ok"
    # southern hemisphere
    _, L, _ = _replay_log(tmp_path, duration=40.0, axis_map=M, field=(20.0, 0.0, 40.0))
    assert np.array_equal(calib_mag_axes(L, verbose=False, dip=-60).M, M)
    with pytest.raises(ValueError):
        calib_mag_axes(L, verbose=False, dip=0)


def test_fit_hard_iron_on_body_frame_log(tmp_path):
    _, L, _ = _replay_log(tmp_path, duration=40.0, axis_map=np.eye(3), hard_iron=(10.0, -5.0, 3.0))
    offset, radius = fit_hard_iron(L, do_plot=True, show=False, verbose=False)
    assert np.allclose(offset, [10, -5, 3], atol=0.5)
    assert abs(radius - np.hypot(20, 40)) < 0.5


def test_sniffer_and_cli(tmp_path, capsys):
    sim = write_stream(str(tmp_path / "s.bin"), duration=2.0)
    S = tlm_sniffer("file", data=open(sim, "rb").read())
    assert S is not None and S.running == 1
    assert main(["info", sim]) == 0
    assert "STATE 480" in capsys.readouterr().out
    assert main(["sniff", "--file", sim]) == 0
    assert tlm_sniffer("file", data=b"\xA5" * 300) is None          # stuck DMA diagnosis
    assert "distinct byte values" in capsys.readouterr().out


def test_mag_check_detects_stale_hard_iron(tmp_path):
    """Log of a firmware whose MAG_HARD_IRON no longer matches: the residual offset
    must be found and the corrected value must be the absolute one. Same numbers as
    00 - Matlab/MagCalib/magCheck.m on the same log (checked in Octave)."""
    hi_true = np.array([30.0, -12.0, 55.0])
    _, L, _ = _replay_log(tmp_path, duration=40.0, axis_map=np.eye(3), hard_iron=tuple(hi_true))
    fw = np.array([5.0, 0.0, 0.0])                     # stale value in the firmware
    L.mag = L.mag - fw[:, None]                       # what that firmware would log
    out = mag_check(L, hard_iron_fw=fw, verbose=False)
    assert np.allclose(out.residualOffset, hi_true - fw, atol=0.5)
    assert np.allclose(out.newHardIron, hi_true, atol=0.5)
    assert abs(out.B - np.hypot(20, 40)) < 0.5


class _LiveBacklog:
    """A live port with a backlog waiting while the viewer opens its window (#74/16): the backlog has a
    seq gap (driver buffer overflow); discard() drops it, then the stream goes on without gaps."""

    def __init__(self, data: bytes, cut: int):
        self.data, self.cut, self.pos, self.eof, self.discarded = data, cut, 0, False, 0

    def read(self) -> bytes:
        if self.pos >= len(self.data):
            self.eof = True
            return b""
        chunk = self.data[self.pos:self.pos + 777]
        self.pos += len(chunk)
        return chunk

    def close(self):
        pass

    def discard(self):
        self.discarded += 1
        self.pos = self.cut


def test_viewer_drops_the_startup_backlog(tmp_path):
    sim = write_stream(str(tmp_path / "sim.bin"), duration=4.0)
    data = open(sim, "rb").read()
    half = len(data) // 2
    gap = data[:half // 2] + data[half // 2 + 5000:]          # frames lost inside the backlog
    src = _LiveBacklog(gap, cut=half)
    v = LiveViewer(src, log_dir=str(tmp_path), stop_at_eof=True, show=False)
    L = v.run()
    assert src.discarded == 1
    assert v.n_lost == 0 and 0 < L.seq.size < 960
