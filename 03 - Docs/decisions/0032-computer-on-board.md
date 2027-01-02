# 0032. Computer on board: prepare the link, not the Mech B1

- **Status:** Proposed. A study: nothing is written, nothing was weighed or measured
- **Date:** 2027-01-02

## Context

Vision, mapping or navigation with ROS 2 need a Linux computer on the drone ([ADR 0031](0031-ros2.md), step 4). What the boards and the frame of today offer:

| | Today | For a computer |
|---|---|---|
| Serial port | J6 AUX on the flight board, JST-GH 4 poles: GND, 5 V, RX (PD6), TX (PD5), USART2. Free in the firmware | enough: 921 600 baud carry the telemetry of the phone and the commands |
| DMA | all 16 streams have a use when every port works | USART2 with its FIFO and interrupts. The load must be measured |
| 5 V of J6 | through a protected switch, 0.10 A in the power budget | **not enough**: these computers ask for a 2 to 2.5 A supply |
| 5 V of the board | 1.95 A, about 1.0 A used with everything connected | a peak of the computer could restart the flight controller |
| USB | blocks the arming with a host connected ([ADR 0009](0009-usb-ground-link.md)) | not usable in flight, and it must stay so |
| Place | the optional level between flight board and cover, designed for UWB: +13 mm, about +9 g | it takes that level, **and J6**: computer or UWB, not both |
| Mass | 245 g outdoors, 250 g with the guard, calculated | about 270 to 280 g: see below |

**The mass is the real limit, not the thrust.** The thrust is four times 3.43 N, five times the weight. But:

- From 250 g a drone built privately flies in the EU only in subcategory **A3**, far from people and from built-up areas, and the pilot needs the online training. Under 250 g it may fly in A1 ([EASA](https://www.easa.europa.eu/en/the-agency/faqs/open-category)). Indoors these rules do not apply.
- With 30 g more the power to hover grows by about 18 % (mass to the power of 1.5). With 2 to 3 W of the computer the flight time goes down by about a fifth. Estimate.

Estimated additions: computer 10 to 15 g, converter 3 g, level and screws 9 g, cable 1 g, camera 3 g.

| Computer | Size | RAM | Supply | Judgement |
|---|---|---|---|---|
| Raspberry Pi Zero 2 W | 65 x 30 mm, 10 g | 512 MB | 5 V 2.5 A advised, about 0.6 A at most in use | a link and a few light nodes. Too little memory for vision with ROS 2: users report freezes |
| **Radxa Zero 3W** | 65 x 30 mm, mass not found in the data | up to 8 GB | 5 V 2 A advised | the one to try first: same size, memory for ROS 2 and a camera. To be weighed |
| Jetson and similar | larger | 8 GB and more | 7 W and more | not on this frame |

## Decision (proposed)

1. **No computer on the Mech B1 as standard.** It stays under 250 g. The computer is an extra for the laboratory, indoors, or for a larger frame.
2. **Write the link first, without hardware.** The simulator with the real flight code can test it on a PC: the computer is there a program on a second virtual port.
3. **Same protocol as the phone** (v2), on a third link. No micro-ROS and no MAVLink in the firmware. The bridge of ROS 2 runs on the computer as it runs on the PC, and gets a second part that writes.
4. **Its own converter from the battery**, 5 V 3 A, with its own fuse. From J6 only RX, TX and GND.
5. **The pilot commands, the computer asks:**
    - it never arms, never disarms, never changes parameters, never updates the firmware;
    - it acts only in a **guided mode** that the pilot turns on in the app and that ends with any movement of the sticks, HOLD, LAND or KILL;
    - it sends short orders: go by so many metres, turn, speed for a moment. Without a new one for 0.5 s the drone hovers;
    - height, distance and speed limits, battery, ToF and phone failsafes stay in the flight controller and win;
    - no phone, no guided mode.

The guided mode is not only for a computer: a program written by a student, on the phone or on a PC, needs the same orders.

## Consequences

| Who | What |
|---|---|
| Firmware | guided mode, then the link on USART2, each with its tests in the simulator |
| Hardware | nothing on rev A. For a next revision: a second connector, so that UWB and a computer can live together |
| Mechanics | a version of the extra level with four holes at the distance of these computers (58 x 23 mm), and a place for the converter |
| Before buying | weigh the Radxa with its heat sink, measure its supply current in flight conditions |

## Alternatives considered

- **Computer on the ground, over Wi-Fi.** No mass on the drone, but there is no Wi-Fi on board: a module with its antenna near the Bluetooth of the pilot. Worth a study for a class of students.
- **Supply from J6.** No extra converter, but the switch stops at a fraction of the current, and a fault of the computer reaches the supply of the flight controller.
- **The computer commands the motors or the attitude.** A stopped Linux would be a crash. Attitude, height and position stay in the microcontroller.
- **MAVLink**, to use the programs of PX4 and ArduPilot. A second protocol to write and test in the code that flies, for programs that expect many functions which this drone does not have.
