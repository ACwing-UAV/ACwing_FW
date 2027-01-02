"""The node on a virtual serial port: what it publishes, a lost cable, and that it writes nothing by itself. Orders: test_flights.py of acwing_ros."""
import os
import select
import signal
import struct
import subprocess
import sys
import time
import tty

import pytest
import rclpy
from acwing_msgs.msg import Event, FlightState
from acwing_tools import proto_v2 as v2
from acwing_tools.simulate import pack_state
from acwing_tools.telemetry import TYPE_STATE, encode_frame
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState, Imu, NavSatFix, Range

from acwing_bridge import demo
from acwing_bridge.link import file_frames
from acwing_bridge.node import KEEP, SENSOR, Bridge


class Bench:
    """A pseudo terminal as the drone, and a node that listens."""

    def __init__(self, tmp_path):
        self.path = str(tmp_path / "drone")
        self.plug()
        self.bridge = Bridge(parameter_overrides=[Parameter("port", value=self.path)])
        self.ear = rclpy.create_node("ear")
        self.run = SingleThreadedExecutor()
        self.run.add_node(self.ear)

    def plug(self):
        self.drone, self.slave = os.openpty()
        tty.setraw(self.slave)
        if os.path.islink(self.path):
            os.unlink(self.path)
        os.symlink(os.ttyname(self.slave), self.path)

    def unplug(self):
        os.close(self.drone)
        os.close(self.slave)

    def hear(self, kind, topic, frame, qos=SENSOR, seconds=15.0):
        """Sends the frame until its message arrives."""
        got = []
        sub = self.ear.create_subscription(kind, topic, got.append, qos)
        end = time.monotonic() + seconds
        while not got and time.monotonic() < end:
            os.write(self.drone, frame)
            self.run.spin_once(timeout_sec=0.05)
        self.ear.destroy_subscription(sub)
        assert got, f"nothing on {topic}"
        return got[-1]

    def close(self):
        self.bridge.close()
        self.ear.destroy_node()


@pytest.fixture
def bench(tmp_path):
    rclpy.init()
    b = Bench(tmp_path)
    yield b
    b.close()
    rclpy.shutdown()


STATE = encode_frame(TYPE_STATE, pack_state(1, 5000, [1, 0, 0, 0], [0.1, 0, 0], [0, 0, 1], [0.3, 0, 0], [20, 0, -40], 3))


def test_imu_in_the_units_and_axes_of_ros(bench):
    m = bench.hear(Imu, "imu/data", STATE)
    assert m.header.frame_id == "base_link" and abs(time.time() - m.header.stamp.sec) < 5
    assert m.linear_acceleration.z == pytest.approx(9.80665)
    assert m.angular_velocity.x == pytest.approx(0.2, abs=1e-6)        # without the bias
    assert (m.orientation.z, m.orientation.w) == pytest.approx((0.70711, 0.70711), abs=1e-4)   # nose to the north


def test_flight_battery_and_events(bench):
    f = struct.pack(v2.FLIGHT_FMT, 1, 2, 8, 1, 1, 1, 9, 150, -20, 0, 9000, 0xFFFF, 0, 0xFFFF)
    m = bench.hear(FlightState, "flight_state", encode_frame(v2.FLIGHT, f), 10)
    assert m.armed and m.in_air and m.mode == m.MODE_ALT_HOLD and m.automatic == m.AUTO_STAND
    assert m.failsafes == m.FAILSAFE_APP_LINK and (m.altitude, m.climb_rate) == pytest.approx((1.5, -0.2))
    p = encode_frame(v2.POWER, struct.pack(v2.POWER_FMT, 15000, 500, 10, 4, 3750, 60, 0xFFFF, 0))
    b = bench.hear(BatteryState, "battery", p, 10)
    assert b.voltage == pytest.approx(15) and b.current != b.current   # no CAPS yet: no sensor of the current
    caps = struct.pack(v2.CAPS_FMT, 2, 0, 57, 0, 65, 0, v2.S_CURRENT, 4, 0, 4, b"x", b"y")
    b = bench.hear(BatteryState, "battery", encode_frame(v2.CAPS, caps) + p, 10)
    assert b.current == pytest.approx(-5)                              # it gives power
    e = encode_frame(v2.EVENT, struct.pack(v2.EVENT_FMT, 2, 45, 3, 4) + b"lost")
    m = bench.hear(Event, "drone_events", e, KEEP)
    assert (m.level, m.code, m.arg, m.text) == (m.ERROR, 45, 3, "lost")


def test_position_and_height(bench):
    nav = struct.pack(v2.NAV_FMT, 3, 12, 90, 408512345, 142681234, 4200, 0, 0, 0, 1500, 50, 101325, 0xFFFF)
    m = bench.hear(NavSatFix, "gnss/fix", encode_frame(v2.NAV, nav))
    assert (m.latitude, m.longitude) == pytest.approx((40.8512345, 14.2681234)) and m.altitude != m.altitude
    assert bench.hear(Range, "range/down", encode_frame(v2.NAV, nav)).range == pytest.approx(1.5)


def test_the_cable_comes_back_and_nothing_is_ever_sent_to_the_drone(bench):
    bench.hear(Imu, "imu/data", STATE)
    assert not select.select([bench.drone], [], [], 0.3)[0], "the bridge wrote to the drone"
    bench.unplug()
    time.sleep(0.3)
    bench.plug()
    bench.hear(Imu, "imu/data", STATE)
    assert not select.select([bench.drone], [], [], 0.3)[0], "the bridge wrote to the drone"


def test_one_source_is_needed():
    rclpy.init()
    try:
        with pytest.raises(ValueError, match="port"):
            Bridge()
    finally:
        rclpy.shutdown()


def test_a_file_keeps_the_time_of_the_drone_and_has_every_kind_of_frame(tmp_path):
    path = tmp_path / "demo.bin"
    path.write_bytes(demo.stream(2.0))
    for speed in (1.0, 4.0):
        start = time.monotonic()
        kinds = {k for k, _ in file_frames(str(path), speed, False, lambda: False)}
        assert time.monotonic() - start == pytest.approx(2.0 / speed, abs=0.15)
        assert {TYPE_STATE, v2.CAPS, v2.FLIGHT, v2.POWER, v2.NAV, v2.MOTORS} <= kinds


def test_ctrl_c_ends_the_program(tmp_path):
    path = tmp_path / "demo.bin"
    path.write_bytes(demo.stream(30.0))
    p = subprocess.Popen([sys.executable, "-c", "from acwing_bridge.node import main; main()",
                          "--ros-args", "-p", f"file:={path}"], stderr=subprocess.PIPE, text=True,
                         preexec_fn=lambda: signal.signal(signal.SIGINT, signal.default_int_handler))
    time.sleep(3.0)
    p.send_signal(signal.SIGINT)
    _, err = p.communicate(timeout=5.0)
    assert p.returncode == 0 and "Traceback" not in err, err
