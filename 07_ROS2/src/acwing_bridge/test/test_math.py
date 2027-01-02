"""Axes and clock: no ROS."""
from math import cos, pi, sin

import pytest

from acwing_bridge.axes import quat_enu, vec_enu_from_ned
from acwing_bridge.clock import WRAP_US, DroneClock


def turn(q, v):
    """Vector of the body in the world, q = [x y z w]."""
    x, y, z, w = q
    a = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])]
    return [v[0] + w * a[0] + y * a[2] - z * a[1], v[1] + w * a[1] + z * a[0] - x * a[2],
            v[2] + w * a[2] + x * a[1] - y * a[0]]


@pytest.mark.parametrize("yaw_nwu, nose", [(0, [0, 1, 0]), (pi / 2, [-1, 0, 0]), (-pi / 2, [1, 0, 0])])
def test_nose_to_the_north_west_and_east(yaw_nwu, nose):
    q = quat_enu([cos(yaw_nwu / 2), 0, 0, sin(yaw_nwu / 2)])
    assert turn(q, [1, 0, 0]) == pytest.approx(nose, abs=1e-12)


def test_nose_up_and_left_side_up_stay_so():
    a = 0.3
    assert turn(quat_enu([cos(a / 2), 0, -sin(a / 2), 0]), [1, 0, 0])[2] == pytest.approx(sin(a))
    assert turn(quat_enu([cos(a / 2), sin(a / 2), 0, 0]), [0, 1, 0])[2] == pytest.approx(sin(a))


def test_ned_to_enu():
    assert vec_enu_from_ned((1, 2, 3)) == [2, 1, -3]


def test_clock_removes_the_jitter_and_is_never_in_the_future():
    c, out = DroneClock(), []
    for k in range(2000):
        late = 0.002 + (0.02 if k % 7 else 0.0)
        out.append(c.stamp(k * 4000, 100 + k * 0.004 + late))
        assert out[-1] <= 100 + k * 0.004 + late + 1e-9
    steps = [b - a for a, b in zip(out[1000:], out[1001:])]
    assert max(abs(s - 0.004) for s in steps) < 1e-4


def test_clock_follows_a_drone_that_runs_slow():
    c = DroneClock()
    for k in range(20000):
        at = c.stamp(int(k * 4000 * (1 - 50e-6)), 10 + k * 0.004)
    assert at == pytest.approx(10 + 19999 * 0.004, abs=1e-3)


def test_clock_wraps_after_71_minutes_and_sees_a_restart():
    c = DroneClock()
    c.stamp(WRAP_US - 2000, 50.0)
    assert c.stamp(2000, 50.004) == pytest.approx(50.004, abs=1e-5)
    c.stamp(3_000_000_000, 60.0)
    assert c.stamp(1000, 63.0) == 63.0                # restarted, not wrapped
