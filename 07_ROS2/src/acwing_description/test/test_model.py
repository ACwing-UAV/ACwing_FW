"""The numbers of the model, against those of the plant of the firmware tests."""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import xacro

HERE = Path(__file__).resolve().parents[1]
PLANT = HERE.parents[2] / "00 - FC_FW" / "Tests" / "host" / "plant6.h"


@pytest.fixture(scope="module")
def robot():
    return ET.fromstring(xacro.process_file(str(HERE / "urdf" / "mech_b1.urdf.xacro")).toxml())


def test_mass_and_inertia_are_those_of_the_plant(robot):
    text = PLANT.read_text(encoding="utf-8")
    b1 = text[text.index("plant_init_b1"):]

    def number(pattern):
        return float(re.search(pattern + r"\s*=?\s*([0-9.e-]+)f", b1).group(1))
    inertial = robot.find("link[@name='body']/inertial")
    assert float(inertial.find("mass").get("value")) == pytest.approx(number(r"PLANT_B1_MASS"))
    assert float(inertial.find("inertia").get("ixx")) == pytest.approx(number(r"pl->J\[1\]"))
    assert float(inertial.find("inertia").get("izz")) == pytest.approx(number(r"pl->J\[2\]"))
    x = float(robot.find("joint[@name='motor_4_mount']/origin").get("xyz").split()[0])
    assert x == pytest.approx(number(r"pl->arm"))


@pytest.mark.parametrize("n, front, left", [(1, -1, -1), (2, 1, -1), (3, -1, 1), (4, 1, 1)])
def test_motors_are_where_the_mixer_puts_them(robot, n, front, left):
    x, y, _ = map(float, robot.find(f"joint[@name='motor_{n}_mount']/origin").get("xyz").split())
    assert (x > 0) == (front > 0) and (y > 0) == (left > 0)
