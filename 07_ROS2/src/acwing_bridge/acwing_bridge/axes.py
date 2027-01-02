"""From the world of the firmware (x north, y west, z up) to the one of ROS (x east, y north, z up, REP 103).

The body axes are the same: x forward, y left, z up.
"""
from math import sqrt

_H = sqrt(0.5)


def quat_enu(q):
    """Attitude body -> NWU ``[w x y z]`` to body -> ENU ``[x y z w]``, the order of ROS: a turn of +90 deg about z."""
    w, x, y, z = (float(c) for c in q)
    return [_H * (x - y), _H * (y + x), _H * (z + w), _H * (w - z)]


def vec_enu_from_ned(v):
    north, east, down = v
    return [east, north, -down]
