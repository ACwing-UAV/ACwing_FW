"""Programs through ROS 2, on the simulator with the real firmware: program, acwing_ros, acwing_bridge, firmware."""
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time

import acwing_ros
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from acwing import Ended, Refused
from acwing_msgs.action import Move
from rclpy.action import ActionClient

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", ".."))
SITL = os.path.join(ROOT, "00 - FC_FW", "Tests", "sitl")


@pytest.fixture
def sim(tmp_path, monkeypatch):
    """The simulated drone with its pilot, and the bridge."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(os.getpid() % 100 + 1))
    out = tmp_path / "out.txt"
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        number = s.getsockname()[1]
    with open(out, "w") as f:
        drone = subprocess.Popen([SITL + "/sitl", "--port", str(number), "--speed", "4", "--pilot", "3"], stdin=subprocess.PIPE, stdout=f, text=True)
    bridge = subprocess.Popen([sys.executable, "-c", "from acwing_bridge.node import main; main()", "--ros-args", "-p", f"port:=tcp:127.0.0.1:{number}"])
    drone.flown = lambda: [[float(x) for x in p] for p in re.findall(r"north (\S+) west (\S+) up (\S+) m", out.read_text())]
    drone.out = out
    yield drone
    bridge.send_signal(signal.SIGINT)
    drone.kill()
    assert bridge.wait(timeout=10) == 0


def square(flown):
    for axis in (0, 1):
        assert max(p[axis] for p in flown) == pytest.approx(1, abs=0.2) and min(p[axis] for p in flown) > -0.3
    assert flown[-1][:2] == pytest.approx([0, 0], abs=0.25) and max(p[2] for p in flown) == pytest.approx(1.5, abs=0.2)


def path(program):
    return os.path.join(get_package_prefix("acwing_ros"), "lib", "acwing_ros", program)


@pytest.mark.parametrize("program", ["square.py", "square"])
def test_a_square(sim, program):
    subprocess.run([path(program)], check=True, timeout=50)
    square(sim.flown())


@pytest.mark.parametrize("program", ["square.py", "square"])
def test_ctrl_c_gives_the_drone_back(sim, program):
    p = subprocess.Popen([path(program)], stderr=subprocess.PIPE, text=True, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.default_int_handler))
    while "event 62" not in sim.out.read_text():
        assert p.poll() is None
        time.sleep(0.05)
    time.sleep(0.5)
    p.send_signal(signal.SIGINT)
    _, err = p.communicate(timeout=10)
    time.sleep(0.5)
    assert "event 63" in sim.out.read_text() and p.returncode == (130 if program == "square" else -signal.SIGINT), err


def test_speeds(sim):
    """cmd_vel as a planner sends it, then in silence; the same through the library."""
    drone = acwing_ros.connect()
    drone.wait_for_pilot(30)
    for _ in range(25):                                             # 50 Hz, more than the bridge passes on
        drone.velocity(forward=0.5)
        time.sleep(0.02)
    time.sleep(1.5)
    far = sim.flown()[-1]
    assert 0.5 < far[0] < 2 and abs(far[1]) < 0.15
    time.sleep(1)
    assert sim.flown()[-1][:2] == pytest.approx(far[:2], abs=0.1)   # it has stopped, and the program is still allowed
    drone.turn_left(90)
    drone.forward(0.5)
    assert sim.flown()[-1][1] == pytest.approx(far[1] + 0.5, abs=0.15)
    drone.close()


def test_errors_and_cancel(sim):
    drone = acwing_ros.connect()
    drone.wait_for_pilot(30)
    with pytest.raises(Refused, match="circle"):
        drone.forward(5)
    with pytest.raises(Refused, match="speed"):                     # what the library would not let through
        drone.link._act(drone.link._moves, Move.Goal(forward=1.0, speed=99.0))
    drone.up(0.3)
    assert drone.height == pytest.approx(1.3, abs=0.1) and 50 < drone.battery <= 100
    handle = drone.link._wait(ActionClient(drone.link._node, Move, "move").send_goal_async(Move.Goal(forward=2.5)))
    time.sleep(0.3)
    threading.Thread(target=handle.cancel_goal_async).start()
    r = drone.link._wait(handle.get_result_async()).result
    assert (r.outcome, r.reason) == (Move.Result.ENDED, 1)
    with pytest.raises(Ended):
        drone.forward(1)
    assert max(p[0] for p in sim.flown()) < 1.5
    drone.close()
    assert not rclpy.ok()
