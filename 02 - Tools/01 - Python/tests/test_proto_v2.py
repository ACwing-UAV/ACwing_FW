"""Protocol v2 decoders against the packed structs of the firmware, compiled from proto_v2.h."""
import math
import shutil
import subprocess
from pathlib import Path

import pytest

from acwing_tools import proto_v2 as v2

HEADERS = Path(__file__).resolve().parents[3] / "00 - FC_FW" / "App" / "telemetry"
SOURCE = r"""
#include <stdio.h>
#include "proto_v2.h"
static void out(const void *p, size_t n) { const uint8_t *b = p; while (n--) printf("%02x", *b++); printf("\n"); }
int main(void) {
  pv2_caps_t c = { .proto = 2, .fw = { 0, 57, 1 }, .hw_rev = 'A', .model = 1, .sensors = PV2_S_TOF | PV2_S_CURRENT,
                   .n_motors = 4, .frame = 0, .cells = 4, .name = "ACwing #1", .serial = "0123456789ab" };
  pv2_flight_t f = { .arm = 1, .mode = 3, .autom = 4, .failsafe = 2, .flags = PV2_FF_IN_AIR, .input = 1,
                     .flight_time_s = 61, .alt_rel_cm = -123, .vz_cms = -45, .ground_speed_cms = 250,
                     .heading_cdeg = 9000, .home_dist_m = 0xFFFF, .home_bearing_cdeg = 7, .rth_eta_s = 8 };
  pv2_power_t p = { .vbat_mv = 15120, .current_ca = 812, .used_mah = 90, .cells = 4, .cell_mv = 3780, .pct = 71,
                    .remain_s = 0xFFFF, .warn = 1 };
  pv2_nav_t n = { .fix = 3, .sats = 17, .hdop_x100 = 92, .lat_e7 = 408512345, .lon_e7 = -142681234,
                  .alt_msl_cm = 4210, .vel_ned_cms = { 100, -200, 30 }, .tof_mm = 1234, .flow_q = 0xFF,
                  .baro_pa = 101325, .wind_cms = 5 };
  struct __attribute__((packed)) { uint8_t n; pv2_motor_t m[2]; } m =
      { 2, { { .rpm = 21000, .temp_c = -5, .out_pct = 40 }, { .rpm = 0xFFFF, .temp_c = -128, .out_pct = 0 } } };
  pv2_system_t s = { .lq = 0xFF, .cpu_pct = 31, .loop_hz = 960, .log_pct = 12, .imu_temp_cc = -250,
                     .vibration_mg = 40, .acc_clip = 3, .att_unc_cdeg = 50, .est_flags = 9 };
  struct __attribute__((packed)) { pv2_event_hdr_t h; char t[5]; } e =
      { { .level = 1, .code = 300, .arg = -7, .len = 5 }, { 'h', 'e', 'l', 'l', 'o' } };
  out(&c, sizeof c); out(&f, sizeof f); out(&p, sizeof p); out(&n, sizeof n); out(&m, sizeof m); out(&s, sizeof s);
  out(&e, sizeof e);
  return 0;
}
"""


@pytest.fixture(scope="module")
def frames(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        pytest.skip("no C compiler")
    d = tmp_path_factory.mktemp("v2")
    (d / "x.c").write_text(SOURCE)
    subprocess.run([cc, "-I", str(HEADERS), str(d / "x.c"), "-o", str(d / "x")], check=True)
    rows = subprocess.run([str(d / "x")], check=True, capture_output=True, text=True).stdout.split()
    types = (v2.CAPS, v2.FLIGHT, v2.POWER, v2.NAV, v2.MOTORS, v2.SYSTEM, v2.EVENT)
    return {t: v2.DECODERS[t](bytes.fromhex(r)) for t, r in zip(types, rows)}


def test_caps(frames):
    c = frames[v2.CAPS]
    assert (c.fw, c.hw_rev, c.outdoor, c.n_motors, c.cells) == ((0, 57, 1), "A", True, 4, 4)
    assert c.sensors == v2.S_TOF | v2.S_CURRENT
    assert (c.name, c.serial) == ("ACwing #1", "0123456789ab")


def test_flight(frames):
    f = frames[v2.FLIGHT]
    assert (f.armed, f.mode, f.auto, f.failsafes, f.flags, f.input) == (True, 3, 4, 2, v2.FF_IN_AIR, 1)
    assert (f.flight_time, f.alt, f.vz, f.speed) == (61, -1.23, -0.45, 2.5)
    assert f.heading == pytest.approx(math.pi / 2) and math.isnan(f.home_dist)


def test_power(frames):
    p = frames[v2.POWER]
    assert (p.volt, p.amp, p.used_ah, p.cells, p.cell_volt, p.level, p.warn) == (15.12, 8.12, 0.09, 4, 3.78, 0.71, 1)
    assert math.isnan(p.remain)


def test_nav(frames):
    n = frames[v2.NAV]
    assert (n.fix, n.sats, n.dop, n.alt_msl, n.vel_ned, n.baro) == (3, 17, 0.92, 42.1, (1.0, -2.0, 0.3), 101325)
    assert (n.lat, n.lon, n.tof) == pytest.approx((40.8512345, -14.2681234, 1.234)) and math.isnan(n.flow_q)


def test_motors(frames):
    m = frames[v2.MOTORS]
    assert (m.rpm[0], m.temp[0], m.out) == (21000, -5, [0.4, 0.0])
    assert math.isnan(m.rpm[1]) and math.isnan(m.temp[1])


def test_system_and_event(frames):
    s, e = frames[v2.SYSTEM], frames[v2.EVENT]
    assert math.isnan(s.radio_lq) and (s.cpu, s.loop_hz, s.log_used, s.imu_temp, s.acc_clip) == (31, 960, 12, -2.5, 3)
    assert s.att_sigma == pytest.approx(math.radians(0.5)) and s.ekf_ok and s.mag_interference
    assert (e.level, e.code, e.arg, e.text) == (1, 300, -7, "hello")
