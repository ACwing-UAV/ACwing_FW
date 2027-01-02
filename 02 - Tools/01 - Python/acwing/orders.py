"""What can be asked of the drone, and what can go wrong. No port and no threads here."""
import math
import struct
from dataclasses import dataclass

#: reasons of GUIDED_ENDED (PV2_GUIDED_* in proto_v2.h)
ENDED = {1: "the program was stopped", 2: "the pilot took the drone back", 3: "another command or a safety rule of the drone",
         4: "the drone lost its position", 5: "the drone does not get closer to the goal: an obstacle, or too much wind"}
OTHER = 3
#: reasons of a refused order (PV2_R_*), those that an order can get
REFUSED = {5: "the battery is low", 7: "the radio has control", 14: "outside the circle that the pilot allowed, too low or too high",
           16: "a sensor does not measure", 18: "the drone takes no orders through the cable",
           19: "a program cannot ask for this", 28: "a firmware update is running"}


class DroneError(Exception):
    """Every reason why a program cannot go on. ``reason``: number of the drone, 0 = none."""

    def __init__(self, message, reason=0):
        super().__init__(message)
        self.reason = reason


class NotAllowed(DroneError):
    """The pilot has not allowed the program."""

    def __init__(self):
        super().__init__("the pilot has not allowed the program: call wait_for_pilot() first")


class Refused(DroneError):
    """The drone does not fly this order. It hovers, and the next order can be a different one."""

    def __init__(self, reason=0, message=""):
        super().__init__(f"order refused: {message or REFUSED.get(reason, f'reason {reason}')}", reason)


class Ended(DroneError):
    """The program is over, the drone is not. Only the pilot can allow it again."""

    def __init__(self, reason=OTHER):
        super().__init__(f"the program is over: {ENDED.get(reason, ENDED[OTHER])}", reason)


class LinkLost(DroneError):
    """Nothing arrives from the drone. It ends the order that it has, then hovers."""


def _within(name, value, limit):
    if not (math.isfinite(value) and abs(value) <= limit):
        raise ValueError(f"{name}: {value} is not between -{limit} and {limit}")


@dataclass(frozen=True)
class Order:
    """One move from the goal of the move before. Metres, degrees to the left, m/s."""

    forward: float = 0.0
    left: float = 0.0
    up: float = 0.0
    turn: float = 0.0
    speed: float = 0.5

    def __post_init__(self):
        for name, limit in (("forward", 100), ("left", 100), ("up", 100), ("turn", 720)):
            _within(name, getattr(self, name), limit)
        if not 0.1 <= self.speed <= 10:
            raise ValueError(f"speed: {self.speed} is not between 0.1 and 10 m/s")

    def pack(self, number: int) -> bytes:
        """The bytes of MOVE after the command and its number."""
        return struct.pack("<BhhhhH", number, *(round(x * 100) for x in (self.forward, self.left, self.up)),
                           round(self.turn * 10), round(self.speed * 100))


@dataclass(frozen=True)
class Velocity:
    """A speed, for half a second: m/s, and degrees per second to the left."""

    forward: float = 0.0
    left: float = 0.0
    up: float = 0.0
    turn: float = 0.0

    def __post_init__(self):
        for name, limit in (("forward", 10), ("left", 10), ("up", 10), ("turn", 360)):
            _within(name, getattr(self, name), limit)

    def pack(self) -> bytes:
        """The bytes of VELOCITY after the command and its number."""
        return struct.pack("<hhhh", *(round(x * 100) for x in (self.forward, self.left, self.up)), round(self.turn * 10))


@dataclass(frozen=True)
class State:
    armed: bool = False
    in_air: bool = False
    allowed: bool = False     # the pilot lets the program fly
    landing: bool = False     # by an order or by a safety rule
    height: float = 0.0       # m above the take-off point
    battery: int = 0          # %
    ended: int = 0            # why the last program ended, 0 = it did not

    def need_permission(self):
        if not self.allowed:
            raise Ended(self.ended) if self.ended else NotAllowed()
