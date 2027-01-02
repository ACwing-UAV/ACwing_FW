"""The node: one thread reads the drone and publishes. With a port it also takes the orders of programs (orders.py)."""
import threading
import time

import rclpy
from acwing_msgs.msg import Event, FlightState, Motors
from acwing_tools import proto_v2 as v2
from acwing_tools.telemetry import TYPE_STATE, TYPE_STATUS, status_diagnosis
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, FluidPressure, Imu, MagneticField, NavSatFix, Range
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster

from . import convert, demo, link
from .clock import DroneClock
from .orders import OrderServer

SENSOR = qos_profile_sensor_data
KEEP = QoSProfile(depth=20, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)   # late subscribers see the last events
TOPICS = {
    "imu/data": (Imu, SENSOR), "imu/mag": (MagneticField, SENSOR), "pressure": (FluidPressure, SENSOR),
    "range/down": (Range, SENSOR), "gnss/fix": (NavSatFix, SENSOR), "gnss/velocity": (TwistStamped, SENSOR),
    "gnss/altitude_msl": (Float64, SENSOR), "battery": (BatteryState, 10), "flight_state": (FlightState, 10),
    "motors": (Motors, 10), "drone_events": (Event, KEEP), "/diagnostics": (DiagnosticArray, 10),
}


class Bridge(Node):
    def __init__(self, **kwargs):
        super().__init__("acwing_bridge", **kwargs)
        self.pubs = {name: self.create_publisher(kind, name, qos) for name, (kind, qos) in TOPICS.items()}
        self.tf = TransformBroadcaster(self)
        self.drone_clock = DroneClock()
        self.sensors, self.att_sigma = 0, 0.0
        self.handlers = {
            TYPE_STATE: self.on_state, TYPE_STATUS: self.on_status, v2.CAPS: self.on_caps, v2.FLIGHT: self.on_flight,
            v2.POWER: self.on_power, v2.NAV: self.on_nav, v2.MOTORS: self.on_motors, v2.SYSTEM: self.on_system,
            v2.EVENT: self.on_event,
        }
        self.orders = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._read, args=(self._source(),), daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        self._thread.join(timeout=3.0)
        self.destroy_node()

    def _source(self):
        port = self.declare_parameter("port", "").value
        path = self.declare_parameter("file", "").value
        speed = self.declare_parameter("speed", 1.0).value                     # of a file
        loop = self.declare_parameter("loop", False).value
        if self.declare_parameter("demo", False).value:
            path, loop = demo.write_file(), True
            self.get_logger().warning("demo: made-up data, no drone")
        if speed <= 0.0:
            raise ValueError("the parameter 'speed' must be above 0")
        if bool(port) == bool(path):
            raise ValueError("give the parameter 'port' (a drone on USB) or 'file' (a capture), one of the two")
        if path:
            return link.file_frames(path, speed, loop, self._stop.is_set)
        self.orders = OrderServer(self)
        return link.serial_frames(port, self._stop.is_set, self.get_logger().info, self.orders.port)

    def _read(self, source):
        for kind, data in source:
            if not rclpy.ok(context=self.context):
                return
            if self.orders:
                self.orders.link.feed(kind, data)
            if kind in self.handlers:
                try:
                    self.handlers[kind](data)
                except Exception:
                    if rclpy.ok(context=self.context):
                        raise
                    return                     # Ctrl+C came between the check and the message
        if not self._stop.is_set():
            self.get_logger().info("end of the file")

    def _publish(self, name, message, stamp=None):
        if hasattr(message, "header"):
            message.header.stamp = stamp or self.get_clock().now().to_msg()
        self.pubs[name].publish(message)

    def _diagnostic(self, *args, **values):
        self._publish("/diagnostics", DiagnosticArray(status=[convert.diagnostic(*args, **values)]))

    def on_state(self, s):
        at = self.drone_clock.stamp(s.t_us, time.time())
        stamp = Time(nanoseconds=int(at * 1e9)).to_msg()
        self._publish("imu/data", convert.imu(s, self.att_sigma), stamp)
        if int(s.flags) & 2:                                                   # a new sample of the compass
            self._publish("imu/mag", convert.magnetic_field(s), stamp)
        tf = convert.attitude_tf(s)
        tf.header.stamp = stamp
        self.tf.sendTransform(tf)

    def on_status(self, s):
        self._diagnostic("estimator", bool(s.running), status_diagnosis(s), uptime_s=s.uptime_s,
                         bus_errors=int(s.bus_err), fifo_overruns=int(s.fifo_ovr), frames_lost=int(s.tlm_drop))

    def on_caps(self, c):
        self.sensors = c.sensors
        self._diagnostic("drone", True, c.name, firmware=".".join(map(str, c.fw)), board=c.hw_rev,
                         motors=c.n_motors, cells=c.cells, serial=c.serial)

    def on_flight(self, f):
        self._publish("flight_state", convert.flight_state(f))

    def on_power(self, p):
        self._publish("battery", convert.battery(p, bool(self.sensors & v2.S_CURRENT)))
        self._diagnostic("battery", p.warn == 0, ("good", "low", "critical", "emergency")[min(p.warn, 3)],
                         cell_V=p.cell_volt, used_Ah=p.used_ah)

    def on_nav(self, n):
        for name, message in convert.gnss(n).items():
            self._publish(name, message)
        height = convert.height_range(n)
        if height:
            self._publish("range/down", height)
        self._publish("pressure", convert.pressure(n))

    def on_motors(self, m):
        self._publish("motors", convert.motors(m))

    def on_system(self, s):
        self.att_sigma = s.att_sigma
        self._diagnostic("system", s.ekf_ok and not s.mag_interference,
                         "magnetic interference" if s.mag_interference else "attitude good" if s.ekf_ok
                         else "attitude not good", cpu_pct=s.cpu, loop_Hz=s.loop_hz, imu_degC=s.imu_temp,
                         vibration_g=s.vibration, attitude_sigma_rad=round(s.att_sigma, 5))

    def on_event(self, e):
        self._publish("drone_events", convert.event(e))


def main():
    rclpy.init()
    bridge = Bridge()
    try:
        run = MultiThreadedExecutor(num_threads=4)     # an order lasts for seconds, a cancel must not wait for its end
        run.add_node(bridge)
        run.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        bridge.close()
        rclpy.try_shutdown()
