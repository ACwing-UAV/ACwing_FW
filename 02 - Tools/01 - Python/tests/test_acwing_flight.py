"""Programs on the simulator with the real firmware: 00 - FC_FW/Tests/sitl. Linux, and Windows with gcc and make of MinGW."""
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import time

import pytest

from acwing import Drone, Ended, LinkLost, Refused
from acwing.link import SerialLink
from acwing_tools import proto_v2 as v2
from acwing_tools.serial_io import SerialSource
from acwing_tools.telemetry import encode_frame, parse_telemetry

SITL = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "00 - FC_FW", "Tests", "sitl"))
LINUX = sys.platform == "linux"
pytestmark = pytest.mark.skipif(sys.platform == "darwin" or not shutil.which("make"), reason="the simulator needs Linux, or MinGW")
linux_only = pytest.mark.skipif(not LINUX, reason="signals and the C++ library: Linux")


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Sim:
    """The simulated drone, four times faster than a real one. ``say``: a command of the pilot."""

    def __init__(self, folder, *args):
        number = free_port()
        self.port, self.out = f"tcp:127.0.0.1:{number}", folder / "out.txt"
        with open(self.out, "w") as out:
            self.run = subprocess.Popen([SITL + "/sitl", "--port", str(number), "--speed", "4", *args],
                                        stdin=subprocess.PIPE, stdout=out, text=True)
        while "tcp:" not in self.out.read_text():
            time.sleep(0.02)

    def say(self, line):
        self.run.stdin.write(line + "\n")
        self.run.stdin.flush()

    def where(self):
        """North, west, up: the true position, at most one simulated second old."""
        time.sleep(0.5)
        return [float(x) for x in re.findall(r"north (\S+) west (\S+) up (\S+) m", self.out.read_text())[-1]]

    def close(self):
        self.run.kill()
        self.run.wait()


@pytest.fixture(scope="session", autouse=True)
def program():
    subprocess.run(["make", "-s", "-j4", "-C", SITL, "sitl"], check=True)


@pytest.fixture
def sim(tmp_path):
    s = Sim(tmp_path, "--pilot", "3")
    yield s
    s.close()


@pytest.fixture
def drone(sim):
    d = Drone(sim.port)
    yield d
    d.close()


def test_a_square_as_the_blocks_write_it(sim, drone):
    drone.wait_for_pilot(30)
    drone.takeoff(1.5)
    assert drone.height == pytest.approx(1.5, abs=0.1) and 50 < drone.battery <= 100
    drone.speed = 0.8
    for side in range(4):
        drone.forward(1)
        if side == 1:
            assert sim.where() == pytest.approx([1, 1, 1.5], abs=0.2)
        drone.turn_left(90)
    assert sim.where() == pytest.approx([0, 0, 1.5], abs=0.2)
    drone.land()
    assert "landing" not in sim.out.read_text()[-200:] and not drone.link.state().in_air


def test_what_the_drone_refuses_can_be_followed_by_something_else(sim, drone):
    drone.wait_for_pilot(30)
    with pytest.raises(Refused, match="circle"):
        drone.forward(5)
    drone.right(0.5)
    assert sim.where()[1] == pytest.approx(-0.5, abs=0.2)


def test_the_pilot_moves_a_stick(sim, drone):
    drone.wait_for_pilot(30)
    sim.say("sticks 0 0 -0.5 0")
    with pytest.raises(Ended, match="pilot"):
        drone.forward(2)
    sim.say("sticks")


def test_a_second_program_in_the_same_flight_has_to_be_allowed_again(sim, drone):
    drone.wait_for_pilot(30)
    drone.up(0.5)
    drone.close()                                          # hovering
    after = Drone(sim.port)
    with pytest.raises(Ended.__mro__[1]):                  # DroneError: not allowed, or ended
        after.up(0.3)
    after.close()


def test_the_simulator_stops(sim, drone):
    drone.wait_for_pilot(30)
    sim.close()
    with pytest.raises(LinkLost):
        drone.forward(1)


def test_a_program_cannot_arm(tmp_path):
    s = Sim(tmp_path)                                      # nobody flies it
    link = SerialLink(s.port)
    time.sleep(1.5)                                        # 6 s: the drone could arm
    for op, args in ((0x12, b"\xA5\x5A"), (0x1E, b"\1\5"), (0x14, b"\x64\0"), (0x21, b"\1\0\0\0\0\0")):
        a = link._ask(op, args)
        assert (a.op, a.result, a.reason) == (op, 1, 19)
    assert link._ask(0x1F, bytes(11)).result == 1          # not in the guided mode
    link._source.ser.write(b"\xA5\xA5\x5A" + encode_frame(v2.CMD, b"\x15\7")[:-1] + b"\0")     # noise
    assert link._ask(0x15).result == 1 and not link.state().armed
    link.close()
    s.close()


def test_a_program_that_looks_and_corrects(sim, drone):
    """A speed again and again, up to a height and a place; silent, the drone stops. Then a move, without waiting."""
    drone.wait_for_pilot(30)
    end = time.monotonic() + 20
    while drone.height < 1.45:
        assert time.monotonic() < end
        drone.velocity(forward=0.3, up=0.8 * (1.6 - drone.height))
        time.sleep(0.03)
    time.sleep(1)
    north, west, up = sim.where()
    assert north > 0.15 and abs(west) < 0.15 and up == pytest.approx(1.5, abs=0.2)
    drone.velocity(left=0.3)
    drone.left(0.5)
    assert sim.where() == pytest.approx([north, west + 0.57, up], abs=0.15)


def interrupt(sim, command):
    """Ctrl+C after the first move. Gives the exit code: by then the drone must be back with the pilot."""
    p = subprocess.Popen(command, env={**os.environ, "ACWING_PORT": sim.port}, stderr=subprocess.DEVNULL,
                         preexec_fn=lambda: signal.signal(signal.SIGINT, signal.default_int_handler))
    while "event 62" not in sim.out.read_text():
        assert p.poll() is None
        time.sleep(0.05)
    time.sleep(0.5)
    p.send_signal(signal.SIGINT)
    code = p.wait(timeout=10)
    time.sleep(0.5)
    assert "event 63" in sim.out.read_text()
    return code


@linux_only
def test_ctrl_c_gives_the_drone_back(sim):
    code = "from acwing import Drone\nd = Drone()\nd.wait_for_pilot()\nd.takeoff(1.5)\nd.forward(2)\nd.land()"
    assert interrupt(sim, [sys.executable, "-c", code]) != 0


@pytest.fixture(scope="session")
def square(tmp_path_factory):
    """07_ROS2/src/acwing_cpp, built without CMake and without ROS."""
    root = os.path.join(SITL, "..", "..", "..")
    cpp = os.path.join(root, "07_ROS2", "src", "acwing_cpp")
    program = str(tmp_path_factory.mktemp("cpp") / "square")
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", cpp + "/include", "-I", root + "/00 - FC_FW/App/telemetry",
                    cpp + "/src/drone.cpp", cpp + "/src/serial.cpp", cpp + "/examples/square.cpp", "-pthread", "-o", program], check=True)
    return program


@linux_only
def test_ctrl_c_in_cpp(sim, square):
    assert interrupt(sim, [square]) == 130


@linux_only
def test_the_same_square_in_cpp(sim, square):
    done = subprocess.run([square], env={**os.environ, "ACWING_PORT": sim.port}, capture_output=True, text=True, timeout=60)
    assert done.returncode == 0, done.stderr
    flight = sim.out.read_text()
    far = [float(x) for x in re.findall(r"north (\S+) west", flight)]
    assert max(far) == pytest.approx(1, abs=0.2) and sim.where()[:2] == pytest.approx([0, 0], abs=0.25)


def test_another_program_may_look(sim, drone):
    """As the viewer does while a program flies. It may also leave."""
    other = SerialSource(sim.port)
    drone.wait_for_pilot(30)
    assert parse_telemetry(other.read() + other.read())[0]
    other.close()
    drone.up(0.3)
    assert drone.height == pytest.approx(1.3, abs=0.1)
