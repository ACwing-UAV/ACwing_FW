"""``acwing-tools phone``: programs on this PC give their orders to the drone through the app (ADR 0035).

The programs connect to the port of the simulator, on this PC only: the same program flies first there, then the drone. The
phone comes from the network, with the code shown here. What a program may do is decided by the app, not here.
"""
from __future__ import annotations

import asyncio
import socket
import struct
import time

from . import proto_v2 as v2
from .phone_link import FRAMES, HELLO, PING, PONG, PROGRAMS, Broken, Channel, link_text, new_code
from .telemetry import encode_frame, parse_telemetry

PROGRAM_PORT, PHONE_PORT = 5770, 5771
HOLD, REJECTED, OTHER_LINK = 0x17, 1, 19
SILENCE_S = 3.0
OPENING_S = 5.0
BEHIND = 64 * 1024                            # a program that does not read loses what is over this


def own_address() -> str:
    """The address of this PC on the network it uses. Sends nothing."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return s.getsockname()[0]
        except OSError:
            return "127.0.0.1"


class Helper:
    def __init__(self, code: str | None = None, say=print):
        self.code, self.say = code or new_code(), say
        self._phone = None                    # (channel, writer) of the phone that knows the code
        self._programs = set()
        self._pilot = None                    # the program that gives the orders, until it leaves

    async def open(self, programs: int = PROGRAM_PORT, phones: int = PHONE_PORT, host: str = "0.0.0.0"):
        self._servers = [await asyncio.start_server(self._program, "127.0.0.1", programs),
                         await asyncio.start_server(self._visitor, host, phones)]
        return [s.sockets[0].getsockname()[1] for s in self._servers]

    async def close(self):
        for s in self._servers:
            s.close()
        for w in [*self._programs, *([self._phone[1]] if self._phone else [])]:
            w.close()

    # ------------------------------------------------ the phone
    def _tell(self, kind, body=b""):
        if self._phone:
            self._phone[1].write(self._phone[0].seal(kind, body))

    async def _visitor(self, reader, writer):
        writer.get_extra_info("socket").setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        channel, me, until = Channel(self.code), None, time.monotonic() + OPENING_S
        writer.write(channel.opening)
        rest = b""
        try:
            while True:
                data = await asyncio.wait_for(reader.read(65536), SILENCE_S if me else max(0.0, until - time.monotonic()))
                if not data:
                    break
                for kind, body in channel.open(data):
                    if me is None:
                        if kind != HELLO:
                            raise Broken("no name")
                        me = self._welcome(channel, writer, body)
                    elif self._phone is not me:
                        return                # another phone with the code, or the same one again
                    elif kind == PING:
                        self._tell(PONG, body)
                    elif kind == FRAMES:
                        frames, rest = parse_telemetry(rest + body)
                        for f in frames:
                            self._from_drone(f)
        except Broken as e:
            self.say(f"refused {writer.get_extra_info('peername')[0]}: {e}")
        except (OSError, asyncio.TimeoutError):
            pass
        finally:
            writer.close()
            if me and self._phone is me:
                self._phone = None
                self.say("the phone is gone")

    def _welcome(self, channel, writer, name):
        if self._phone:
            self._phone[1].close()
        self._phone = me = (channel, writer)
        self._tell(HELLO, socket.gethostname()[:32].encode())
        self._tell(PROGRAMS, bytes([len(self._programs)]))
        self.say(f"connected: {name.decode(errors='replace')[:32]}. The pilot arms, takes off and gives control")
        return me

    def _from_drone(self, frame):
        raw = encode_frame(frame.type, frame.payload)
        to = [self._pilot] if frame.type == v2.ACK else self._programs
        for w in to:
            if w and w.transport.get_write_buffer_size() < BEHIND:
                w.write(raw)

    # ------------------------------------------------ the programs
    async def _program(self, reader, writer):
        rest, first = b"", True
        self._programs.add(writer)
        self._tell(PROGRAMS, bytes([len(self._programs)]))
        if not self._phone:
            self.say("a program is waiting, but no phone is connected")
        try:
            while data := await reader.read(4096):
                if first and data[0] != 0xA5:
                    break                     # a web page that tries this port
                first = False
                frames, rest = parse_telemetry(rest + data)
                for f in frames:
                    if f.type == v2.CMD and len(f.payload) >= 2:
                        self._order(writer, f.payload)
        except OSError:
            pass
        finally:
            self._programs.discard(writer)
            writer.close()
            if self._pilot is writer:         # killed, or it has crashed: the drone hovers, the pilot decides
                self._pilot = None
                self._tell(FRAMES, encode_frame(v2.CMD, bytes([HOLD, 0])))
            self._tell(PROGRAMS, bytes([len(self._programs)]))

    def _order(self, writer, payload):
        self._pilot = self._pilot or writer
        if self._pilot is not writer:
            writer.write(encode_frame(v2.ACK, struct.pack("<BBBB", payload[0], payload[1], REJECTED, OTHER_LINK)))
            return
        self._tell(FRAMES, encode_frame(v2.CMD, payload))


def show(text: str):
    """The QR code, in the terminal. Without its package (ROS 2) the code can be written by hand."""
    try:
        import segno
    except ImportError:
        return
    segno.make(text, error="m", micro=False).terminal(compact=True, border=2)


async def _serve(address, programs, phones):
    h = Helper()
    await h.open(programs, phones)
    show(link_text(address, phones, h.code))
    code = " ".join(h.code[i:i + 4] for i in range(0, 16, 4))
    print(f"In the app: Programs, Control from the PC. Scan the code, or write\n  address  {address}:{phones}\n  code     {code}\n"
          f"Programs of this PC connect by themselves (tcp:127.0.0.1:{programs}). Ctrl+C ends.", flush=True)
    await asyncio.Event().wait()


def serve(address: str | None, programs: int, phones: int) -> int:
    try:
        asyncio.run(_serve(address or own_address(), programs, phones))
    except KeyboardInterrupt:
        return 0
    except OSError as e:
        print(f"ERROR: {e.strerror or e}. Is the simulator running, or another acwing-tools phone? Only one can hold the port.")
        return 2
    return 0
