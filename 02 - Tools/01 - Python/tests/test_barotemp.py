"""baroTempCo from a warm-up: on the log written by the firmware (test_log.c, -0.3 Pa/degC and 0.01 Pa/s of weather) and on noise."""
import os

import numpy as np

from acwing_tools import barotemp
from acwing_tools import flightlog as fl
from acwing_tools.__main__ import main
from acwing_tools.common import Struct

SAMPLE = os.path.join(os.path.dirname(__file__), "data", "templog_sample.bin")


def _log(co, weather=0.0, seconds=1200, span=20.0, noise=0.0, armed_at=None, wave=0.0):
    t = np.arange(seconds, dtype=float)
    c = 25.0 + span * (1 - np.exp(-t / 180.0))
    p = 1e5 + co * (c - 25) + weather * t + wave * np.sin(t / 60.0) + np.random.default_rng(1).normal(0, 1, len(t)) * noise
    if armed_at is not None:
        p[armed_at:] -= 100.0
    fl_t = np.array([0.0, armed_at if armed_at is not None else 1.0])
    return Struct(temp=Struct(t=t, baro=c, raw_pa=p), flight=Struct(t=fl_t, armed=np.array([0, armed_at is not None], float)))


def test_decode_temp(tmp_path):
    L = fl.decode_log(open(SAMPLE, "rb").read())
    T = L.temp
    assert L.bad == 0 and L.unknown == 0 and T.n == 600 and np.allclose(np.diff(T.t), 1.0)
    assert np.allclose(T.imu[0] - T.baro, 4.0, atol=0.011) and np.all(np.isnan(T.imu[1][500:])) and np.all(np.isfinite(T.imu[1][:500]))
    assert np.all(T.corr_pa[:300] == 0) and -0.6 < T.corr_pa[-1] < -0.4 and np.isclose(T.raw_pa[0], 100000.0)
    assert any(f.endswith("x_temp.csv") for f in fl.save_csv(L, str(tmp_path), "x"))


def test_fit_firmware_log(capsys):
    r = barotemp.fit(fl.decode_log(open(SAMPLE, "rb").read()))
    assert r.ok and abs(r.co + 0.3) < 0.01 and abs(r.weather - 0.6) < 0.05
    assert main(["baro-temp", SAMPLE]) == 0 and "baroTempCo = -0.30" in capsys.readouterr().out


def test_fit_both_signs_with_noise():
    for co in (-0.45, 0.0, 0.45):
        r = barotemp.fit(_log(co, weather=0.005, noise=0.4))
        assert r.ok and abs(r.co - co) < 4 * r.sd + 0.01


def test_only_the_ground():
    r = barotemp.fit(_log(0.2, armed_at=900))
    assert r.ok and r.n == 900 and abs(r.co - 0.2) < 0.01


def test_refused():
    assert "cold board" in barotemp.fit(_log(0.3, span=3.0)).why
    assert "cold board" in barotemp.fit(_log(0.3, seconds=100)).why
    assert "doors" in barotemp.fit(_log(0.3, wave=8.0)).why
    old = fl.decode_log(open(os.path.join(os.path.dirname(SAMPLE), "flightlog_sample.bin"), "rb").read())
    assert "0.54" in barotemp.fit(old).why
