from glob import glob

from setuptools import setup

NAME = "acwing_bridge"

setup(
    name=NAME,
    version="0.1.0",
    packages=[NAME],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{NAME}"]),
        (f"share/{NAME}", ["package.xml"]),
        (f"share/{NAME}/launch", glob("launch/*.py")),
        (f"share/{NAME}/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="ACwing",
    maintainer_email="noreply@github.com",
    description="Telemetry of the ACwing flight controller as ROS 2 topics",
    license="GPL-3.0-only",
    entry_points={"console_scripts": [f"bridge = {NAME}.node:main"]},
)
