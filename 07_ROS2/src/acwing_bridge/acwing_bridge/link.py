"""Bytes of the drone to decoded frames: serial port with reconnection, or a recorded file."""
import time

from acwing_tools import proto_v2 as v2
from acwing_tools.serial_io import FileSource, SerialSource
from acwing_tools.telemetry import TYPE_REPLAY, TYPE_STATE, TYPE_STATUS, decode_state, decode_status, parse_telemetry

DECODERS = {TYPE_STATE: decode_state, TYPE_STATUS: decode_status, **v2.DECODERS}


def serial_frames(port, stopped, log, opened=lambda source: None, retry_s=1.0):
    """Frames of the port. When the cable goes, it waits for it. ``opened``: called with the open port, and with None."""
    quiet = False
    while not stopped():
        try:
            source = SerialSource(port)
        except OSError as e:                   # SerialException is an OSError
            if not quiet:
                log(f"{e}. Waiting for it")
            quiet = True
            time.sleep(retry_s)
            continue
        log(f"{port} open")
        quiet = False
        opened(source)
        try:
            yield from frames(source, stopped)
        except OSError as e:
            log(f"{port} lost: {e}")
            time.sleep(retry_s)
        finally:
            opened(None)
            source.close()


def file_frames(path, speed, loop, stopped):
    """Frames of a capture (``acwing-tools capture``), at the pace of the drone's own clock times ``speed``."""
    while not stopped():
        last = None
        due = time.monotonic()
        for kind, data in frames(FileSource(path, rate=None), stopped):
            if kind == TYPE_STATE:
                step = 0.0 if last is None else (data.t_us - last) * 1e-6
                last = data.t_us
                if 0.0 < step < 1.0:           # not across a restart of the drone
                    due += step / speed
                    time.sleep(max(0.0, due - time.monotonic()))
            yield kind, data
        if not loop:
            return


def frames(source, stopped):
    rest = b""
    while not stopped() and not source.eof:
        found, rest = parse_telemetry(rest + source.read(), skip_types=(TYPE_REPLAY,))
        for f in found:
            if f.type in DECODERS:
                try:
                    yield f.type, DECODERS[f.type](f.payload)
                except (ValueError, IndexError, v2.struct.error):
                    continue                   # a good CRC and a length this version does not know
