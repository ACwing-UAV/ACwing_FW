"""A made-up stream for trying the ROS side without a drone: a slow turn, a battery that empties, no physics."""
import math
import struct
import tempfile

from acwing_tools import proto_v2 as v2
from acwing_tools.simulate import FS, pack_state, pack_status
from acwing_tools.telemetry import TYPE_STATE, TYPE_STATUS, encode_frame


def _quat(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (f(a / 2) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def stream(seconds=60.0):
    out = bytearray(encode_frame(v2.CAPS, struct.pack(
        v2.CAPS_FMT, 2, 0, 57, 0, ord("N"), 0, v2.S_TOF | v2.S_CURRENT, 4, 0, 4, b"Demo", b"demo")))
    for k in range(int(seconds * FS)):
        t = k / FS
        w = 2 * math.pi / 20                                    # every signal repeats after 20 s: the loop has no step
        roll, pitch, yaw = 0.25 * math.sin(3 * w * t), 0.2 * math.sin(2 * w * t), (w * t) % (2 * math.pi)
        height = 1.0 + 0.3 * math.sin(w * t)
        acc = [-math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)]
        gyro = [0.75 * w * math.cos(3 * w * t), 0.4 * w * math.cos(2 * w * t), w]
        out += encode_frame(TYPE_STATE, pack_state(k, t * 1e6, _quat(roll, pitch, yaw), [0, 0, 0], acc, gyro,
                                                   [20, 0, -40], 1))
        if k % 24 == 0:
            heading = int(36000 - math.degrees(yaw) * 100) % 36000
            out += encode_frame(TYPE_STATUS, pack_status(t * 1000, k))
            out += encode_frame(v2.FLIGHT, struct.pack(
                v2.FLIGHT_FMT, 1, 2, 0, 0, v2.FF_IN_AIR, 1, int(t), int(height * 100),
                int(30 * w * math.cos(w * t)), 0, heading, 0xFFFF, 0, 0xFFFF))
        if k % 48 == 0:
            cell = int(4100 - 300 * t / seconds)
            out += encode_frame(v2.POWER, struct.pack(
                v2.POWER_FMT, 4 * cell, 650, int(1.8 * t), 4, cell, int(95 - 40 * t / seconds), 0xFFFF, 0))
            out += encode_frame(v2.NAV, struct.pack(
                v2.NAV_FMT, v2.NO_GNSS, 0, 0, 0, 0, 0, 0, 0, 0, int(height * 1000), 80, 101325, 0xFFFF))
            out += encode_frame(v2.MOTORS, bytes([4]) + struct.pack(v2.MOTOR_FMT, 16000, 35, 42) * 4)
    return bytes(out)


def write_file():
    with tempfile.NamedTemporaryFile(prefix="acwing_demo_", suffix=".bin", delete=False) as f:
        f.write(stream())
    return f.name
