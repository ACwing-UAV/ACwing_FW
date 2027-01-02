"""The library against a made-up drone that loses messages: what the simulator cannot be told to do."""
import struct
import threading
import time

import pytest

from acwing import Drone, Ended, LinkLost, NotAllowed, Order, Refused, orders
from acwing.link import HOLD, LAND, MOVE, VELOCITY, Orders
from acwing_tools import proto_v2 as v2
from acwing_tools.telemetry import parse_telemetry


class FakeDrone(Orders):
    """Answers in the same call, as a very fast drone. ``answers``: what to do with each MOVE, the last one for ever."""

    def __init__(self, answers=("fly",), allowed=True):
        super().__init__(self._receive)
        self.answers, self.asked, self.flown, self.speeds, self.closed = list(answers), [], [], [], False
        self.flight(allowed)
        self.feed(v2.POWER, v2.decode_power(struct.pack(v2.POWER_FMT, 15000, 0, 0, 4, 3750, 64, 0xFFFF, 0)))

    def flight(self, allowed, alt=100, flags=v2.FF_IN_AIR, auto=None):
        auto = auto if auto is not None else 9 if allowed else 4
        self.feed(v2.FLIGHT, v2.decode_flight(struct.pack(v2.FLIGHT_FMT, 1, 3, auto, 0, flags, 1, 9, alt, 0, 0, 0, 0, 0, 0)))

    def event(self, code, arg):
        self.feed(v2.EVENT, v2.decode_event(struct.pack(v2.EVENT_FMT, 0, code, arg, 0)))

    def _receive(self, frame):
        (f,), _ = parse_telemetry(frame)
        assert f.type == v2.CMD
        op, seq, args = f.payload[0], f.payload[1], f.payload[2:]
        self.asked.append(op)
        answer = lambda result, reason=0: self.feed(v2.ACK, v2.decode_ack(bytes([op, seq, result, reason])))   # noqa: E731
        if op == HOLD:
            answer(0)
            self.event(63, 3 << 8)
            self.flight(False)
        elif op == LAND:
            answer(0)
            self.event(63, 3 << 8)
            self.flight(False, auto=2)
            threading.Timer(0.2, lambda: self.flight(False, alt=0, flags=v2.FF_LANDED, auto=0)).start()
        elif op == VELOCITY:
            self.speeds.append(struct.unpack("<hhhh", args))
            answer(*(self.answers[0] if isinstance(self.answers[0], tuple) else (0, 0)))
        else:
            self._move(args, answer)

    def _move(self, args, answer):
        what = self.answers[0] if len(self.answers) == 1 else self.answers.pop(0)
        if what == "deaf":
            return
        if isinstance(what, tuple):
            answer(*what)
            return
        answer(0)
        if not self.flown or self.flown[-1] != args:
            self.flown.append(args)
        if what == "fly":
            self.event(62, args[0])

    def close(self):
        self.closed = True


def flown(d):
    return [struct.unpack("<BhhhhH", m)[1:] for m in d.flown if any(struct.unpack("<BhhhhH", m)[1:5])]


def test_every_word_becomes_the_right_move():
    d = FakeDrone()
    drone = Drone(link=d)
    drone.wait_for_pilot(0.1)
    assert drone.battery == 64
    for word in ("forward", "back", "left", "right", "up", "down", "turn_left", "turn_right"):
        getattr(drone, word)(0.5)
    drone.speed = 0.8
    drone.move(1, 2, 0.3, -90)
    drone.takeoff(1.05)                       # it is there already
    drone.takeoff(1.5)
    assert flown(d) == [(50, 0, 0, 0, 50), (-50, 0, 0, 0, 50), (0, 50, 0, 0, 50), (0, -50, 0, 0, 50), (0, 0, 50, 0, 50),
                        (0, 0, -50, 0, 50), (0, 0, 0, 5, 50), (0, 0, 0, -5, 50), (100, 200, 30, -900, 80), (0, 0, 50, 0, 80)]
    assert len({m[0] for m in d.flown}) == len(d.flown)            # a number of its own for each
    drone.close()
    assert d.closed


@pytest.mark.parametrize("answers", [("deaf", "deaf", "fly"), ("lose the end", "fly"), ((2, 0), (2, 0), "fly")])
def test_lost_messages_do_not_repeat_a_move(answers):
    d = FakeDrone(("fly",) + answers)                              # the first one only learns the number
    d.fly(Order(forward=1))
    assert len(flown(d)) == 1 and d.asked.count(MOVE) == 1 + len(answers)


def test_speeds():
    d = FakeDrone()
    drone = Drone(link=d)
    drone.velocity(0.5, -0.2, 0.1, 30)
    drone.velocity()
    assert d.speeds == [(50, -20, 10, 300), (0, 0, 0, 0)]
    for wrong in (float("nan"), 11):
        with pytest.raises(ValueError, match="forward"):
            drone.velocity(wrong)
    with pytest.raises(NotAllowed):
        Drone(link=FakeDrone(allowed=False)).velocity(1)
    with pytest.raises(Refused, match="does not know"):             # a firmware before 0.60
        Drone(link=FakeDrone([(4, 0)])).velocity(1)
    d._flying.acquire()
    with pytest.raises(Refused, match="another order"):
        drone.velocity(1)


def test_why_an_order_does_not_fly():
    with pytest.raises(NotAllowed):
        FakeDrone(allowed=False).fly(Order())
    with pytest.raises(Refused, match="circle"):
        FakeDrone([(1, 14)]).fly(Order(forward=9))
    with pytest.raises(Refused, match="does not know"):
        FakeDrone([(4, 0)]).fly(Order())


def test_the_pilot_takes_the_drone_back():
    d = FakeDrone(["lose the end"])
    threading.Timer(0.1, lambda: d.event(63, 2 << 8 | 1)).start()
    with pytest.raises(Ended, match="pilot") as e:
        d.fly(Order(forward=1))
    assert e.value.reason == 2
    with pytest.raises(Ended):                                     # and it stays so
        Drone(link=d).hover(0.1)
    d.flight(False)
    d.flight(True)                                                 # until the pilot allows it again
    Drone(link=d).hover(0.1)


def test_the_mode_is_over_and_nobody_says_why():
    d = FakeDrone(["lose the end"])
    threading.Timer(0.1, lambda: d.flight(False)).start()
    with pytest.raises(Ended, match="another command"):
        d.fly(Order(forward=1))


def test_land_then_nothing_more():
    d = FakeDrone()
    drone = Drone(link=d)
    drone.land()
    assert d.asked == [LAND] and not d.state().in_air
    with pytest.raises(Ended):
        drone.forward(1)


def test_a_silent_drone(monkeypatch):
    monkeypatch.setattr("acwing.link.SILENCE_S", 0.3)
    d = FakeDrone(["lose the end"])
    start = time.monotonic()
    with pytest.raises(LinkLost):
        d.fly(Order(forward=1))
    assert time.monotonic() - start < 2


def test_no_decision_on_a_battery_that_nobody_has_measured_yet(monkeypatch):
    monkeypatch.setattr("acwing.link.SILENCE_S", 2.0)
    d = FakeDrone()
    power, d._power = d._power, None
    threading.Timer(0.2, lambda: d.feed(v2.POWER, power)).start()
    assert Drone(link=d).battery == 64


def test_orders_that_are_not_numbers():
    for wrong in (dict(forward=float("nan")), dict(left=101), dict(turn=721), dict(speed=0), dict(speed=float("inf"))):
        with pytest.raises(ValueError):
            Order(**wrong)


def test_the_reasons_are_those_of_the_firmware():
    import os
    import re
    path = os.path.join(os.path.dirname(__file__), "..", "..", "..", "00 - FC_FW", "App", "telemetry", "proto_v2.h")
    header = open(path, encoding="utf-8").read()
    assert {int(n) for n in re.findall(r"PV2_GUIDED_\w+\s*= (\d+)", header)} == set(orders.ENDED)
    assert set(orders.REFUSED) < {int(n) for n in re.findall(r"PV2_R_\w+ = (\d+)", header)}
