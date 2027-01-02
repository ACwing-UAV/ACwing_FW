"""The TCP port behaves as the serial port that it replaces."""
import socket
import time

import pytest

from acwing_tools.serial_io import SerialSource
from acwing_tools.tcp_port import address


@pytest.fixture
def pair():
    door = socket.create_server(("127.0.0.1", 0))
    port = SerialSource(f"tcp:127.0.0.1:{door.getsockname()[1]}")
    other, _ = door.accept()
    yield port, other
    port.close()
    other.close()
    door.close()


def test_read_write_and_drop(pair):
    port, other = pair
    other.sendall(b"abc")
    time.sleep(0.05)
    assert port.read() == b"abc"
    start = time.monotonic()
    assert port.read() == b"" and time.monotonic() - start < 0.5      # silence is not an error
    port.ser.write(b"xy")
    assert other.recv(9) == b"xy"
    other.sendall(b"old")
    time.sleep(0.05)
    port.discard()
    assert port.read() == b""


def test_the_other_side_goes(pair):
    port, other = pair
    other.close()
    with pytest.raises(OSError, match="closed"):
        port.read()


def test_names():
    assert address("tcp:192.168.1.7:5770") == ("192.168.1.7", 5770)
    for wrong in ("tcp:5770", "tcp:host:", "tcp::5770"):
        with pytest.raises(ValueError, match="write it as"):
            address(wrong)
    with pytest.raises(OSError, match="simulator"):
        SerialSource("tcp:127.0.0.1:1")
