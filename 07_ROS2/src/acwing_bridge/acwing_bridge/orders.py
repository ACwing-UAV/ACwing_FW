"""The moves of a program: actions ``move`` and ``land``, service ``hold``, speeds on ``cmd_vel``. Nothing else ever goes to the drone.

The conversation with the drone is that of the library (``acwing.link``). The pilot must have allowed the program.
"""
import time
from math import degrees

from acwing import DroneError, Ended, LinkLost, NotAllowed, Order, Refused, Velocity
from acwing.link import Orders
from acwing_msgs.action import Land, Move
from geometry_msgs.msg import TwistStamped
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from std_srvs.srv import Trigger

OUTCOME = {Refused: Move.Result.REFUSED, Ended: Move.Result.ENDED, NotAllowed: Move.Result.NOT_ALLOWED,
           LinkLost: Move.Result.LINK_LOST}
SPEED_S = 0.1              # a planner may publish faster, the way to the drone does not need it


class OrderServer:
    def __init__(self, node):
        self._port, self._log = None, node.get_logger()
        self._speed = None     # the last message of cmd_vel and when it came, until it is sent
        self.link = Orders(self._write)
        group = ReentrantCallbackGroup()
        cancel = lambda _: CancelResponse.ACCEPT                                # noqa: E731
        self._servers = [
            ActionServer(node, Move, "move", self._move, callback_group=group, cancel_callback=cancel),
            ActionServer(node, Land, "land", self._land, callback_group=group),
            node.create_service(Trigger, "hold", self._hold, callback_group=group),
            node.create_subscription(TwistStamped, "cmd_vel", self._on_speed, 1, callback_group=group),
            node.create_timer(SPEED_S, self._send_speed, callback_group=MutuallyExclusiveCallbackGroup())]

    def port(self, source):
        """The open serial port, None without."""
        self._port = source

    def _write(self, data):
        port = self._port
        if port is not None:
            port.ser.write(data)               # without a port the drone is silent, and the order ends for that

    def _on_speed(self, m):
        self._speed = (m, time.monotonic())

    def _send_speed(self):
        """Without a new message nothing is sent, and the drone stops by itself after half a second."""
        last, self._speed = self._speed, None
        if last is None or time.monotonic() - last[1] > 2 * SPEED_S:
            return
        m = last[0]
        try:
            if m.header.frame_id not in ("", "base_link"):
                raise ValueError(f"frame '{m.header.frame_id}', not base_link")
            v = m.twist.linear
            self.link.velocity(Velocity(v.x, v.y, v.z, degrees(m.twist.angular.z)))
        except (DroneError, ValueError) as e:
            self._log.warning(f"cmd_vel: {e}", throttle_duration_sec=2.0)

    def _run(self, goal, result, work):
        try:
            work()
            goal.succeed()
            return result
        except ValueError as e:
            result.outcome, result.message = Move.Result.REFUSED, str(e)
        except tuple(OUTCOME) as e:
            result.outcome, result.reason, result.message = OUTCOME[type(e)], e.reason, str(e)
        if goal.is_cancel_requested:
            goal.canceled()
        else:
            goal.abort()
        return result

    def _move(self, goal):
        g = goal.request
        return self._run(goal, Move.Result(), lambda: self.link.fly(
            Order(g.forward, g.left, g.up, degrees(g.turn), g.speed), lambda: goal.is_cancel_requested))

    def _land(self, goal):
        return self._run(goal, Land.Result(), self.link.land)

    def _hold(self, _, answer):
        self.link.hold()
        answer.success = True
        return answer
