"""The drone as a program sees it: one function for each block of the app."""
import atexit
import os
import time

from .link import SerialLink
from .orders import Ended, NotAllowed, Order, Velocity

SIMULATOR = "tcp:127.0.0.1:5770"
#: m: closer than this the drone is already at the height of a take-off
SAME_HEIGHT = 0.12


class Drone:
    """``port``: serial port, by default ``ACWING_PORT`` or the simulator. ``link``: another way to the drone, as
    ``acwing_ros.RosLink``: anything with ``state``, ``fly``, ``velocity``, ``land``, ``hold`` and ``close``."""

    def __init__(self, port=None, link=None):
        #: m/s, of the moves that follow
        self.speed = 0.5
        self.link = link or SerialLink(port or os.environ.get("ACWING_PORT", SIMULATOR))
        atexit.register(self.close)

    def close(self):
        """Without a landing the drone hovers and waits for the pilot. It also happens at the end of the program."""
        atexit.unregister(self.close)
        self.link.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    # ------------------------------------------------ the pilot
    def wait_for_pilot(self, timeout=None):
        """Until the pilot has armed, taken off and allowed the program. ``timeout``: s, then ``NotAllowed``."""
        end = None if timeout is None else time.monotonic() + timeout
        told = False
        while not self.link.state().allowed:
            if end is not None and time.monotonic() > end:
                raise NotAllowed()
            if not told:
                print("Waiting for the pilot: arm, take off, allow the program.", flush=True)
                told = True
            time.sleep(0.05)

    # ------------------------------------------------ orders: each one returns when it is done
    def move(self, forward=0.0, left=0.0, up=0.0, turn=0.0):
        """Several things in one move: m, and degrees to the left."""
        self.link.fly(Order(forward, left, up, turn, self.speed))

    def takeoff(self, height=1.0):
        """To this height. The pilot has taken off already."""
        up = height - self.height
        if abs(up) > SAME_HEIGHT:
            self.move(up=up)

    def land(self):
        self.link.land()

    def forward(self, m):
        self.move(forward=m)

    def back(self, m):
        self.move(forward=-m)

    def left(self, m):
        self.move(left=m)

    def right(self, m):
        self.move(left=-m)

    def up(self, m):
        self.move(up=m)

    def down(self, m):
        self.move(up=-m)

    def turn_left(self, degrees):
        self.move(turn=degrees)

    def turn_right(self, degrees):
        self.move(turn=-degrees)

    def velocity(self, forward=0.0, left=0.0, up=0.0, turn=0.0):
        """A speed, m/s and degrees per second to the left. Returns at once: call it again within half a second, or the drone
        stops. For programs that look and correct; to go somewhere, ``move`` is more precise."""
        self.link.velocity(Velocity(forward, left, up, turn))

    def hover(self, seconds):
        self.link.state().need_permission()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            s = self.link.state()
            if not s.allowed:
                raise Ended(s.ended)
            time.sleep(min(0.05, max(0.0, end - time.monotonic())))

    # ------------------------------------------------ what it measures
    @property
    def height(self):
        """m above the take-off point."""
        return self.link.state().height

    @property
    def battery(self):
        """%"""
        return self.link.state().battery
