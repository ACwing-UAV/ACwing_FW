"""The programs of the library ``acwing`` through ROS 2: the same words, with the bridge in between.

    import acwing_ros

    with acwing_ros.connect() as drone:
        drone.wait_for_pilot()
        drone.takeoff(1)
        drone.forward(1)
        drone.land()
"""
from .link import RosLink, connect

__all__ = ["RosLink", "connect"]
