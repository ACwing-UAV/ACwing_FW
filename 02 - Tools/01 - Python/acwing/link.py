"""One order at a time to the drone, until the drone says how it ended.

``Orders`` is the conversation, without a port: whoever reads the drone gives it the decoded frames. ``SerialLink`` adds the
port and a thread that reads it. Lost messages: an order is sent again with its number; the drone does not fly a number twice,
and says again that it is done.
"""
import random
import struct
import threading
import time

from acwing_tools import proto_v2 as v2
from acwing_tools.telemetry import encode_frame, parse_telemetry

from .orders import Ended, LinkLost, Order, OTHER, Refused, State, Velocity

LAND, HOLD, MOVE, VELOCITY = 0x15, 0x17, 0x1F, 0x28
OK, BUSY = 0, 2
LANDING, FAILSAFE, GUIDED = 2, 5, 9          # automatic actions
DONE_EVENT, ENDED_EVENT = 62, 63
SILENCE_S = 3.0


class Orders:
    def __init__(self, write):
        self._write = write
        self._news = threading.Condition()
        self._flying = threading.Lock()
        self._flight = self._power = self._heard = None
        self._answers, self._seq = {}, 0
        self._id, self._known = random.randint(1, 255), False
        self._done = self._broken = None
        self._ended = 0

    # ------------------------------------------------ what arrives
    def feed(self, kind, data):
        """One decoded frame of the drone."""
        if kind not in (v2.FLIGHT, v2.POWER, v2.EVENT, v2.ACK):
            return
        with self._news:
            if kind == v2.FLIGHT:
                if self._allows(data) and not self._allows(self._flight):
                    self._ended = 0
                self._flight, self._heard = data, time.monotonic()
            elif kind == v2.POWER:
                self._power = data
            elif kind == v2.ACK:
                self._answers[data.seq] = data
            elif data.code == DONE_EVENT:
                self._done = data.arg
            elif data.code == ENDED_EVENT:
                self._ended = data.arg >> 8
            self._news.notify_all()

    def broken(self, why):
        """The port is gone."""
        with self._news:
            self._broken = str(why)
            self._news.notify_all()

    @staticmethod
    def _allows(flight):
        return flight is not None and flight.armed and flight.auto == GUIDED

    def state(self) -> State:
        """The last thing that the drone said."""
        with self._news:
            self._listen()
            f = self._flight
            return State(armed=f.armed, in_air=f.armed and bool(f.flags & v2.FF_IN_AIR),
                         allowed=self._allows(f) and not self._ended, ended=self._ended, landing=f.auto in (LANDING, FAILSAFE), height=f.alt,
                         battery=round(self._power.level * 100))

    def _listen(self):
        """Waits for the first state; then the drone must not be silent."""
        if self._heard is None or self._power is None:         # the battery too: a program may decide on it at once
            self._news.wait_for(lambda: self._heard is not None and self._power is not None or self._broken, SILENCE_S)
        if self._broken:
            raise LinkLost(f"the drone is not connected any more: {self._broken}")
        if self._heard is None or self._power is None or time.monotonic() - self._heard > SILENCE_S:
            raise LinkLost("the drone says nothing")

    # ------------------------------------------------ orders
    def fly(self, order: Order, stop=lambda: False):
        """Returns when the drone is at the goal and at rest. ``stop``: true ends the program, the drone hovers."""
        self._take_turn()
        try:
            self.state().need_permission()
            if not self._known:             # the number could be the last one of a program before this: then nothing would move
                self._fly(Order(), stop)
                self._known = True
            self._fly(order, stop)
        finally:
            self._flying.release()

    def velocity(self, v: Velocity):
        """Asks for a speed and returns at once. The drone holds it for half a second, then stops."""
        self._take_turn()
        try:
            self.state().need_permission()
            self._refusal(self._ask(VELOCITY, v.pack(), 0.2))
        finally:
            self._flying.release()

    def _take_turn(self):
        if not self._flying.acquire(timeout=0.5):              # a speed of another thread is soon over, a move is not
            raise Refused(message="another order is flying")

    @staticmethod
    def _refusal(answer):
        """BUSY, no answer and "not allowed" are not errors here: the order is asked again, or the state says why."""
        if answer and answer.result not in (OK, BUSY) and (answer.reason or answer.result > BUSY):
            raise Refused(answer.reason, "" if answer.reason else "the firmware does not know it")

    def _fly(self, order, stop):
        self._id = self._id % 255 + 1
        self._done, again, lost = None, 0.0, None
        while self._done != self._id:
            now, s = time.monotonic(), self.state()
            if stop():
                self.hold()
                raise Ended(1)
            if not s.allowed:               # the event says why; it may come a moment later
                lost = lost or now
                if s.ended or now - lost > 0.5:
                    raise Ended(s.ended or OTHER)
            elif now >= again:
                a = self._ask(MOVE, order.pack(self._id))
                self._refusal(a)
                again = time.monotonic() + (0.3 if not a or a.result else 2.0)
            with self._news:
                if self._done != self._id:
                    self._news.wait(0.05)

    def land(self):
        """Returns when the drone is on the floor."""
        self.state().need_permission()
        again = 0.0
        while True:
            s = self.state()
            if not s.in_air:
                return
            if not s.landing and not self._allows(self._flight):
                raise Ended(OTHER)          # somebody stopped the landing
            if not s.landing and time.monotonic() >= again:
                self._ask(LAND)
                again = time.monotonic() + 1.0
            with self._news:
                self._news.wait(0.1)

    def hold(self):
        """Ends the program: the drone hovers, and waits for the pilot."""
        for _ in range(5):
            if not self._allows(self._flight) or self._ended or self._broken:
                return
            self._ask(HOLD)
            with self._news:
                self._news.wait_for(lambda: self._ended, 0.5)

    def _ask(self, op, args=b"", wait_s=0.5):
        """The answer of the drone, or None."""
        with self._news:
            self._seq = self._seq % 255 + 1
            self._answers.clear()
            seq = self._seq
        try:
            self._write(encode_frame(v2.CMD, struct.pack("<BB", op, seq) + args))
        except OSError as e:
            self.broken(e)
            return None
        with self._news:
            self._news.wait_for(lambda: seq in self._answers or self._broken, wait_s)
            return self._answers.get(seq)


class SerialLink(Orders):
    def __init__(self, port):
        from acwing_tools.serial_io import SerialSource
        self._source = SerialSource(port)
        super().__init__(self._source.ser.write)
        self._open = True
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def _read(self):
        rest = b""
        try:
            while self._open:
                frames, rest = parse_telemetry(rest + self._source.read())
                for f in frames:
                    if f.type in v2.DECODERS:
                        self.feed(f.type, v2.DECODERS[f.type](f.payload))
        except OSError as e:
            if self._open:
                self.broken(e)

    def close(self):
        """A program that does not land leaves the drone hovering, and the pilot has to allow the next one."""
        if not self._open:
            return
        try:
            self.hold()
        finally:
            self._open = False
            self._thread.join(timeout=1.0)
            self._source.close()
