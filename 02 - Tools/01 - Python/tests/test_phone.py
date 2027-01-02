"""The PC side of the control from a PC, against a phone made here. The real app against it: src/pc/pc.test.ts of the app."""
import asyncio
import struct

import pytest

from acwing_tools import proto_v2 as v2
from acwing_tools.phone import Helper, HOLD
from acwing_tools.phone_link import FRAMES, HELLO, PING, PONG, PROGRAMS, Broken, Channel, new_code
from acwing_tools.telemetry import encode_frame, parse_telemetry

MOVE = encode_frame(v2.CMD, bytes([0x1F, 7]) + bytes(11))


def test_the_channel_as_in_the_app():
    """The same numbers are in src/pc/channel.test.ts."""
    pc, phone = Channel("ABCDEFGHIJKLMNOP", "pc", bytes(16)), Channel("ABCDEFGHIJKLMNOP", "phone", bytes(range(16)))
    assert pc.open(phone.opening) == phone.open(pc.opening) == []
    first, second = pc.seal(HELLO, b"LAB-07"), pc.seal(PONG, b"1234")
    assert first.hex() == VECTOR
    assert phone.open(first + second[:5]) == [(HELLO, b"LAB-07")] and phone.open(second[5:]) == [(PONG, b"1234")]
    assert pc.open(phone.seal(PING)) == [(PING, b"")]


VECTOR = "0700004c41422d3037de77c33b226169f21f3be53dc247a56d"


@pytest.mark.parametrize("spoil", [
    lambda a, b: (b + a),                            # another order
    lambda a, b: (a + a),                            # twice
    lambda a, b: (a[:3] + b"X" + a[4:]),             # changed
    lambda a, b: (b"\xff\xff" + a),                  # a length that is not one
])
def test_a_record_that_is_not_the_next_one(spoil):
    code = new_code()
    pc, phone = Channel(code), Channel(code, "phone")
    pc.open(phone.opening), phone.open(pc.opening)
    with pytest.raises(Broken):
        phone.open(spoil(pc.seal(HELLO, b"one"), pc.seal(HELLO, b"two")))


def test_codes():
    assert len(new_code()) == 16 and new_code() != new_code()
    with pytest.raises(Broken, match="not the app"):
        Channel(new_code()).open(b"GET / HTTP/1.1\r\n")


class Phone:
    def __init__(self, port, code):
        self.port, self.channel, self.got = port, Channel(code, "phone"), []

    async def __aenter__(self):
        self.reader, self.writer = await asyncio.open_connection("127.0.0.1", self.port)
        self.writer.write(self.channel.opening)
        while not self.channel.ready:
            self.got += self.channel.open(await asyncio.wait_for(self.reader.read(999), 2))
        self.say(HELLO, b"phone")
        return self

    async def __aexit__(self, *_):
        self.writer.close()

    def say(self, kind, body=b""):
        self.writer.write(self.channel.seal(kind, body))

    async def hear(self, kind):
        """The next record of this kind."""
        while True:
            for i, (k, body) in enumerate(self.got):
                if k == kind:
                    del self.got[:i + 1]
                    return body
            data = await asyncio.wait_for(self.reader.read(999), 2)
            assert data, "closed"
            self.got += self.channel.open(data)


async def hears(reader, kind):
    rest = b""
    while True:
        frames, rest = parse_telemetry(rest + await asyncio.wait_for(reader.read(999), 2))
        for f in frames:
            if f.type == kind:
                return f.payload


def scene(run):
    async def go():
        said = []
        h = Helper(say=said.append)
        programs, phones = await h.open(0, 0, "127.0.0.1")
        try:
            await run(h, programs, phones, said)
        finally:
            await h.close()
    asyncio.run(go())


def test_orders_go_and_answers_come():
    async def run(h, programs, phones, said):
        async with Phone(phones, h.code) as p:
            assert await p.hear(HELLO) and await p.hear(PROGRAMS) == b"\0"
            p.say(PING, b"time")
            assert await p.hear(PONG) == b"time"
            r, w = await asyncio.open_connection("127.0.0.1", programs)
            r2, w2 = await asyncio.open_connection("127.0.0.1", programs)
            assert await p.hear(PROGRAMS) == b"\1" and await p.hear(PROGRAMS) == b"\2"
            w.write(MOVE)
            assert await p.hear(FRAMES) == MOVE
            w2.write(MOVE)                                                       # only one gives orders
            assert await hears(r2, v2.ACK) == bytes([0x1F, 7, 1, 19])
            p.say(FRAMES, encode_frame(v2.ACK, bytes([0x1F, 7, 0, 0])) + encode_frame(v2.NAV, bytes(40)))
            assert await hears(r, v2.ACK) == bytes([0x1F, 7, 0, 0])
            assert await hears(r2, v2.NAV) == bytes(40)                          # the second one may look
            w.close()                                                            # killed: no HOLD of its own
            assert await p.hear(FRAMES) == encode_frame(v2.CMD, bytes([HOLD, 0]))
            w2.write(MOVE)
            assert await p.hear(FRAMES) == MOVE
            w2.close()
    scene(run)


def test_who_is_refused():
    async def run(h, programs, phones, said):
        with pytest.raises((AssertionError, Broken, ConnectionError)):
            async with Phone(phones, new_code()) as p:
                await p.hear(HELLO)
                await p.hear(PROGRAMS)
        await asyncio.sleep(0.1)
        assert h._phone is None and any("wrong code" in s for s in said)
        r, w = await asyncio.open_connection("127.0.0.1", programs)              # a web page tries
        w.write(b"POST / HTTP/1.1\r\n\r\n" + MOVE)
        assert await asyncio.wait_for(r.read(), 2) == b""
        w.close()
    scene(run)


def test_the_phone_that_comes_back_takes_the_place():
    async def run(h, programs, phones, said):
        async with Phone(phones, h.code) as old, Phone(phones, h.code) as new:
            await old.hear(HELLO)
            await new.hear(HELLO)
            new.say(PING, struct.pack("<I", 5))
            assert await new.hear(PONG) == struct.pack("<I", 5)
            with pytest.raises((AssertionError, ConnectionError)):
                await old.hear(PONG)
    scene(run)
