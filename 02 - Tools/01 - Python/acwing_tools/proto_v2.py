"""Frames 0x05..0x0B and the ACK of protocol v2, drone -> PC: the flight data that the app shows.

Layouts: the packed structs of ``App/telemetry/proto_v2.h``, in SI units.
``NaN`` where the drone says "not available".
"""
from __future__ import annotations

import math
import struct

from .common import Struct

CAPS, FLIGHT, POWER, NAV, MOTORS, SYSTEM, EVENT = 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B
ACK, CMD = 0x0E, 0x20                      # the answer to a command, and the command of a PC

#: struct formats, little-endian, as in proto_v2.h
CAPS_FMT = "<B3BBBHBBB16s12s"
FLIGHT_FMT = "<4BHBHihHHHHH"
POWER_FMT = "<HhHBHBHB"
NAV_FMT = "<BBHiii3hHBIH"
MOTOR_FMT = "<HbB"
SYSTEM_FMT = "<BbbHHBHHBhHHHBB"           # the 23 bytes of every firmware
EVENT_FMT = "<BHiB"

#: bits of CAPS ``sensors``
S_MAG_FC, S_MAG_GPS, S_GNSS, S_FLOW, S_TOF, S_ESC_TLM, S_CURRENT = 4, 8, 16, 32, 64, 128, 256
#: bits of FLIGHT ``flags``
FF_IN_AIR, FF_LANDED, FF_HOME_SET, FF_ARM_BLOCKED = 1, 2, 4, 32
NO_GNSS = 0xFF


def _na(value, none, scale=1.0) -> float:
    return math.nan if value == none else value * scale


def _text(raw: bytes) -> str:
    return raw.split(b"\0")[0].decode("utf-8", "replace")


def decode_caps(p: bytes) -> Struct:
    v = struct.unpack_from(CAPS_FMT, p)
    return Struct(proto=v[0], fw=v[1:4], hw_rev=chr(v[4]), outdoor=v[5] == 1, sensors=v[6], n_motors=v[7],
                  frame=v[8], cells=v[9], name=_text(v[10]), serial=_text(v[11]))


def decode_flight(p: bytes) -> Struct:
    v = struct.unpack_from(FLIGHT_FMT, p)
    return Struct(armed=v[0] == 1, mode=v[1], auto=v[2], failsafes=v[3], flags=v[4], input=v[5],
                  flight_time=float(v[6]), alt=v[7] / 100, vz=v[8] / 100, speed=v[9] / 100,
                  heading=math.radians(v[10] / 100), home_dist=_na(v[11], 0xFFFF))


def decode_power(p: bytes) -> Struct:
    v = struct.unpack_from(POWER_FMT, p)
    return Struct(volt=v[0] / 1000, amp=v[1] / 100, used_ah=v[2] / 1000, cells=v[3], cell_volt=v[4] / 1000,
                  level=v[5] / 100, remain=_na(v[6], 0xFFFF), warn=v[7])


def decode_nav(p: bytes) -> Struct:
    v = struct.unpack_from(NAV_FMT, p)
    return Struct(fix=v[0], sats=v[1], dop=v[2] / 100, lat=v[3] * 1e-7, lon=v[4] * 1e-7, alt_msl=v[5] / 100,
                  vel_ned=tuple(x / 100 for x in v[6:9]), tof=_na(v[9], 0xFFFF, 1e-3), flow_q=_na(v[10], 0xFF),
                  baro=float(v[11]))


def decode_motors(p: bytes) -> Struct:
    m = [struct.unpack_from(MOTOR_FMT, p, 1 + 4 * i) for i in range(p[0])]
    return Struct(rpm=[_na(x[0], 0xFFFF) for x in m], temp=[_na(x[1], -128) for x in m],
                  out=[x[2] / 100 for x in m])


def decode_system(p: bytes) -> Struct:
    v = struct.unpack_from(SYSTEM_FMT, p)
    return Struct(radio_lq=_na(v[0], 0xFF), cpu=v[5], loop_hz=v[6], log_used=v[8], imu_temp=v[9] / 100,
                  vibration=v[10] / 1000, acc_clip=v[11], att_sigma=math.radians(v[12] / 100),
                  ekf_ok=bool(v[13] & 1), mag_interference=bool(v[13] & 8))


def decode_event(p: bytes) -> Struct:
    level, code, arg, n = struct.unpack_from(EVENT_FMT, p)
    return Struct(level=level, code=code, arg=arg, text=p[8:8 + n].decode("ascii", "replace"))


def decode_ack(p: bytes) -> Struct:
    return Struct(op=p[0], seq=p[1], result=p[2], reason=p[3])


DECODERS = {CAPS: decode_caps, FLIGHT: decode_flight, POWER: decode_power, NAV: decode_nav,
            MOTORS: decode_motors, SYSTEM: decode_system, EVENT: decode_event, ACK: decode_ack}
