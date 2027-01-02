"""The way to the drone through the topics, the actions and the service of ``acwing_bridge``."""
import threading
import time
from math import radians

import rclpy
from acwing import Drone, Ended, LinkLost, NotAllowed, Refused, State
from acwing_msgs.action import Land, Move
from acwing_msgs.msg import Event, FlightState
from geometry_msgs.msg import TwistStamped
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger

SILENCE_S = 3.0
GUIDED_ENDED = 63


class RosLink:
    """``node``: the one of the program, which then spins it; without it this makes a node and a thread of its own."""

    def __init__(self, node=None):
        self._own = node is None
        if self._own:
            self._context = rclpy.Context()
            rclpy.init(context=self._context)
            node = rclpy.create_node("acwing_program", context=self._context)
        self._node = node
        self._news = threading.Condition()
        self._flight, self._heard, self._battery, self._ended = None, None, None, 0
        self._moves = ActionClient(node, Move, "move")
        self._lands = ActionClient(node, Land, "land")
        self._holds = node.create_client(Trigger, "hold")
        self._speeds = node.create_publisher(TwistStamped, "cmd_vel", 1)
        node.create_subscription(FlightState, "flight_state", self._on_flight, 10)
        node.create_subscription(BatteryState, "battery", self._on_battery, 10)
        node.create_subscription(Event, "drone_events", self._on_event, 20)
        if self._own:
            self._run = SingleThreadedExecutor(context=self._context)
            self._run.add_node(node)
            self._thread = threading.Thread(target=self._run.spin, daemon=True)
            self._thread.start()

    @staticmethod
    def _allows(f):
        return f is not None and f.armed and f.automatic == FlightState.AUTO_GUIDED

    def _on_flight(self, m):
        with self._news:
            if self._allows(m) and not self._allows(self._flight):
                self._ended = 0
            self._flight, self._heard = m, time.monotonic()
            self._news.notify_all()

    def _on_battery(self, m):
        with self._news:
            self._battery = round(m.percentage * 100)
            self._news.notify_all()

    def _on_event(self, m):
        if m.code == GUIDED_ENDED:
            self._ended = m.arg >> 8

    def state(self):
        with self._news:
            known = lambda: self._heard is not None and self._battery is not None       # noqa: E731
            if not known():                # the battery too: a program may decide on it at once
                self._news.wait_for(known, 2 * SILENCE_S)                               # ROS has to find the bridge
            if not known() or time.monotonic() - self._heard > SILENCE_S:
                raise LinkLost("the drone says nothing: is acwing_bridge running?")
            f = self._flight
            return State(armed=f.armed, in_air=f.armed and f.in_air, allowed=self._allows(f) and not self._ended,
                         landing=f.automatic in (f.AUTO_LAND, f.AUTO_FAILSAFE), height=f.altitude,
                         battery=self._battery, ended=self._ended)

    def _wait(self, future):
        """The result of a future. The thread that spins the node is another one."""
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        while not done.wait(0.5):
            self.state()                       # a bridge that is no more gives no answer
        return future.result()

    def _act(self, client, goal):
        if not client.wait_for_server(timeout_sec=5.0):
            raise LinkLost("acwing_bridge takes no orders: it needs the parameter 'port'")
        handle = self._wait(client.send_goal_async(goal))
        r = self._wait(handle.get_result_async()).result
        if r.outcome == Move.Result.REFUSED:
            raise Refused(r.reason, "" if r.reason else r.message)
        if r.outcome == Move.Result.ENDED:
            raise Ended(r.reason)
        if r.outcome == Move.Result.NOT_ALLOWED:
            raise NotAllowed()
        if r.outcome == Move.Result.LINK_LOST:
            raise LinkLost(r.message)

    def fly(self, order):
        self._act(self._moves, Move.Goal(forward=float(order.forward), left=float(order.left), up=float(order.up),
                                         turn=radians(order.turn), speed=float(order.speed)))

    def velocity(self, v):
        self.state().need_permission()
        m = TwistStamped()
        m.header.stamp, m.header.frame_id = self._node.get_clock().now().to_msg(), "base_link"
        m.twist.linear.x, m.twist.linear.y, m.twist.linear.z = float(v.forward), float(v.left), float(v.up)
        m.twist.angular.z = radians(v.turn)
        self._speeds.publish(m)

    def land(self):
        self._act(self._lands, Land.Goal())

    def hold(self):
        if self._allows(self._flight) and self._holds.wait_for_service(timeout_sec=1.0):
            self._wait(self._holds.call_async(Trigger.Request()))

    def close(self):
        try:
            self.hold()
        except LinkLost:
            pass
        if self._own:
            self._own = False
            self._run.shutdown()
            self._thread.join(timeout=2.0)
            self._node.destroy_node()
            rclpy.try_shutdown(context=self._context)


def connect(node=None):
    return Drone(link=RosLink(node))
