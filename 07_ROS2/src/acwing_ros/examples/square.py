#!/usr/bin/env python3
"""A square of 1 m, then the landing. Here the pilot must allow at least 2 m."""
import acwing_ros


def main():
    with acwing_ros.connect() as drone:
        drone.wait_for_pilot()
        drone.takeoff(1.5)
        drone.speed = 0.8
        for _ in range(4):
            drone.forward(1)
            drone.turn_left(90)
        drone.land()


if __name__ == "__main__":
    main()
