"""The moves of a program: actions ``move`` and ``land``, service ``hold``. Nothing else ever goes to the drone.

The conversation with the drone is that of the library (``acwing.link``). The pilot must have allowed the program.
"""
from math import degrees

from acwing import Ended, LinkLost, NotAllowed, Order, Refused
from acwing.link import Orders
from acwing_msgs.action import Land, Move
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import Trigger

OUTCOME = {Refused: Move.Result.REFUSED, Ended: Move.Result.ENDED, NotAllowed: Move.Result.NOT_ALLOWED,
           LinkLost: Move.Result.LINK_LOST}


class OrderServer:
    def __init__(self, node):
        self._port = None
        self.link = Orders(self._write)
        group = ReentrantCallbackGroup()
        cancel = lambda _: CancelResponse.ACCEPT                                # noqa: E731
        self._servers = [
            ActionServer(node, Move, "move", self._move, callback_group=group, cancel_callback=cancel),
            ActionServer(node, Land, "land", self._land, callback_group=group),
            node.create_service(Trigger, "hold", self._hold, callback_group=group)]

    def port(self, source):
        """The open serial port, None without."""
        self._port = source

    def _write(self, data):
        port = self._port
        if port is not None:
            port.ser.write(data)               # without a port the drone is silent, and the order ends for that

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
