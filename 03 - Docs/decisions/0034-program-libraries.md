# 0034. Programs in Python and C++, with and without ROS 2

- **Status:** Accepted. Written and tested on the simulator with the real firmware, never with a drone
- **Date:** 2027-01-02

## Context

The drone flies the orders of a program by itself ([ADR 0033](0033-guided-mode.md)). The blocks of the app ask for them, and show the same program in Python. That Python needs a library. Universities use ROS 2, in Python and in C++.

## Decision

**The same words everywhere.** `Drone` has one function for each block. Under it there is a *link*, and only that changes:

| | Without ROS | With ROS 2 |
|---|---|---|
| Python | `acwing`, `Drone()` | `acwing_ros.connect()` |
| C++17 | `acwing_cpp`, `acwing::open_serial()` | `acwing_ros::open()` |

```python
drone.wait_for_pilot()
drone.takeoff(1.5)
drone.forward(1)
drone.turn_left(90)
drone.land()
```

1. **Each function returns when the drone says that it is done**, or it raises an error that says why: `Refused` (the next order can be different), `Ended` (the program is over), `NotAllowed`, `LinkLost`.
2. **The pilot stays in charge.** A program cannot arm, take off from the floor, or allow itself. `takeoff` only corrects the height, as the block does. After `Ended` the pilot has to allow it again.
3. **A program that stops gives the drone back**: it hovers and waits for the pilot. An error and Ctrl+C do the same; in C++ it is `acwing::run()` that does it. If the program is killed or the PC dies, the drone ends its order and hovers, and the mode stays on until the pilot moves a stick.
4. **The simulator plays the phone.** It takes `MOVE`, `VELOCITY`, `LAND` and `HOLD` from its port, in the guided mode alone, and refuses everything else with `OTHER_LINK`. The phone follows the same rules when it passes on the orders of a PC ([ADR 0035](0035-control-from-the-pc.md)).
5. **In ROS 2 the bridge holds the port**: actions `move` and `land`, service `hold`, and `cmd_vel` (`TwistStamped`, as the navigation of ROS 2 sends it), passed on at most 10 times a second. Angles there are radians, as in ROS; the libraries keep degrees, as the blocks. Without a program the bridge sends nothing.

`velocity` is the exception to the first rule: it returns at once, and the program calls it again within half a second.

### Lost messages

An order has a number. It is asked again until its end arrives, and the drone never flies the same number twice. A program that starts cannot know the last number of the one before it, and with the same one its first move would be skipped in silence: so the first order is a move of 0 m.

## Consequences

- **To the real drone the orders go through the app** ([ADR 0035](0035-control-from-the-pc.md)). Over USB the firmware takes no flight commands, and with the cable in it does not arm ([ADR 0009](0009-usb-ground-link.md)).
- The conversation with the drone exists twice, in Python and in C++. The C++ uses the frames of `proto_v2.h`, and the same square flies with both in the CI.
- `cmd_vel` alone is not navigation: Nav2 also wants the position of the drone (`odom`), and the bridge publishes the attitude only.
- The port of the simulator is a TCP port of the same PC. It was a virtual serial port, which Windows does not have; now the same programs run there, and a CI job flies them on Windows.
- The distance flown in the simulator is that of a calculated drone.

## Alternatives considered

- **One library in C++, with Python on top.** One conversation, but a compiler or a package for each system before the first "take off" of a student.
- **Everything in MATLAB for Windows.** A licence for each student, a further toolbox for ROS, and the simulator must be compiled anyway. MATLAB can be one more language on the same port, later.
- **Only ROS 2.** 2 GB to install, and Linux alone.
- **Functions that return at once.** More freedom, and a second order before the end of the first is the first mistake of everybody. In ROS 2 the actions are there for who needs them.
