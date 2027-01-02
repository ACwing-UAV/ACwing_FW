<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/ACwing-UAV/ACwing/main/brand/ACwing_logo_white.png">
    <img alt="ACwing" src="https://raw.githubusercontent.com/ACwing-UAV/ACwing/main/brand/ACwing_logo_black.png" width="260">
  </picture>
</p>

# ACwing firmware

**ACwing** is an open project for small multirotors. Both its hardware and its
software are designed in the project:

- **Hardware.** A modular set of PCBs: a universal flight controller
  (**ACwing FC**), a 4-in-1 ESC, and GNSS and optical-flow expansions.
  They are in the hardware repository,
  [ACwing_HW](https://github.com/ACwing-UAV/ACwing_HW).
- **Software, in this repository:**
  - the firmware of the flight controller, of its Bluetooth module and of the ACwing Flow bridge;
  - the PC tools used to develop, calibrate and validate it;
  - the **ACwing Pilot** app.

![ACwing stack rev A: ESC, flight controller and GPS](assets/images/ACwing_stack_revA.jpg)

*Boards rev A, from below: ESC, flight controller, GPS. Render of the CAD models, not built yet; without cables, and the distance between
flight controller and GPS is only indicative.*

The first target is a **quadcopter with brushless motors on the frame [Mech B1](https://github.com/ACwing-UAV/ACwing_Mechs)**. Its first milestone is
**attitude control**.

| ACwing part | What it is | Where |
|---|---|---|
| ACwing FC | flight controller: STM32H743, two IMUs, barometer, compass, Bluetooth module STM32WB5MMG, microSD card, two 4-in-1 ESC links | [hardware repository](https://github.com/ACwing-UAV/ACwing_HW) |
| ACwing ESC | 4-in-1 brushless ESC, 3S–6S, AM32 firmware, current sensor | hardware repository |
| ACwing GPS, ACwing Flow | expansions: GNSS + compass (outdoor); optical flow + ToF height (indoor) | hardware repository |
| **FC firmware** | attitude IEKF, altitude Kalman filter, flight core (arming, failsafes, TAKEOFF/LAND), battery monitor and failsafes, flight log with USB download, protocol v2 for the app, telemetry over USB and BLE | `00 - FC_FW` (shared code), `04 - FC_H7_FW` (STM32H743) |
| **Bluetooth firmware** | the bridge between the phone and the flight controller, on the STM32WB5MMG | `05 - BRIDGE_FW` |
| **ESC firmware** | AM32 with the target and the settings of the ACwing ESC | `06 - ESC_FW` |
| **Flow firmware** | STM32C011 bridge: PMW3901 optical flow → I²C target for the FC | `01 - FLOW_FW` |
| **PC tools** | live viewer, capture, calibration, validation, in MATLAB and Python | `02 - Tools/00 - Matlab`, `02 - Tools/01 - Python` |
| **ROS 2** | the telemetry as ROS 2 topics, model of the drone, RViz, on a Linux PC; moves of a program as actions, in simulation only | `07_ROS2` |
| **ACwing Pilot** | flight, telemetry, settings and calibration app (web/PWA, iOS, Android) | `02 - Tools/02 - App` |

## The system at a glance

```mermaid
flowchart LR
  subgraph FLOW["ACwing Flow board"]
    PMW["PMW3901<br/>optical flow"] -- SPI --> BR["STM32C011<br/>flow bridge"]
    TOF["VL53L1X<br/>ToF height"]
  end
  subgraph FC["ACwing FC · STM32H743"]
    IMU["two IMUs<br/>gyro + acc"] --> EST["IEKF attitude<br/>+ altitude KF"]
    SENS["compass, barometer"] --> EST
    EST --> CORE["flight core<br/>arming · modes · failsafes"]
    CORE --> APP["AppTask<br/>protocol v2"]
    CORE --> MOT["rate / attitude loops,<br/>DShot outputs"]
  end
  BR -- "I²C 0x3B (Qwiic)" --> FC
  TOF -- "I²C 0x29 (Qwiic)" --> FC
  APP <-- "USART3" --> BLE["STM32WB5MMG<br/>Bluetooth bridge"]
  BLE <-- "Bluetooth" --> PILOT["ACwing Pilot app"]
  FC -- "USB" --> PC["PC tools<br/>MATLAB · Python"]
```

## What makes this repository more than firmware

- **Validation against the reference filter.** The firmware streams the
  *exact* inputs of every filter call. The PC replays them through the MATLAB
  reference and checks that the embedded estimate is the same, up to float32
  vs double. This was done on an earlier prototype for the original equations and for
  every embedded improvement, and is to be repeated on the STM32H743:
  [Validation against the reference](tools/validation.md).
- **Two equivalent toolchains.** Every PC tool exists in MATLAB and in Python.
  The two give the same numbers on the same data, and their logs are
  interchangeable.
- **Host tests for the flight logic.** Failsafe timings, TAKEOFF/LAND against
  a vertical plant, the altitude filter, the drivers and the app protocol run
  on the PC under AddressSanitizer and UBSan. The frames they produce are
  decoded byte for byte by the app's own decoders.

## Status

| What | Status |
|---|---|
| Attitude estimation (IEKF on SO(3)) and PC tools | **validated against the reference filter** on an earlier prototype (≤ 0.003 σ); to be repeated on the STM32H743 |
| Firmware of the STM32H743: drivers, estimators, flight core, control loops, DShot, failsafes, flight log, USB, firmware update | written; tested on the PC and in an emulator, **never run on hardware** |
| Firmware of the Bluetooth module | written, tested on the PC; it needs the flight board |
| ACwing Pilot app | written, tested on its simulator |
| Flight | **nothing has flown yet** |

The development board is the **NUCLEO-H753ZI**: the same chip as the flight board plus a cryptographic unit that the firmware does not
use ([how to wire it](https://github.com/ACwing-UAV/ACwing_FW/blob/main/04%20-%20FC_H7_FW/README.md)). It has no Bluetooth: the PC reads it over
USB. The normal image has no motor outputs (`MOTORS_ENABLE = 0`).

## Where to start

| I want to... | Read |
|---|---|
| find my way in the repository | [Repository structure](overview/repository.md) |
| understand the vehicle and its sensors | [Vehicle model and dynamics](theory/vehicle-model.md) |
| understand the attitude filter | [Attitude IEKF](theory/iekf.md), then [IEKF on the microcontroller](theory/iekf-embedded.md) |
| understand the altitude estimate | [Altitude Kalman filter](theory/altitude-kf.md) |
| see how the firmware is organised | [Architecture](firmware/architecture.md), API reference of the [FC](https://acwing-uav.github.io/ACwing_FW/api/fc/) and [Flow](https://acwing-uav.github.io/ACwing_FW/api/flow/) firmware |
| build and flash | [Building and flashing](firmware/build.md); for the Flow board, [ACwing Flow bridge](firmware/flow-bridge.md) |
| see the attitude live, record logs | [PC tools and live viewer](tools/pc-tools.md) |
| use the drone from ROS 2 | [`07_ROS2`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/07_ROS2/README.md), [ADR 0031](decisions/0031-ros2.md) |
| write a program in Python or C++ | [`acwing`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/02%20-%20Tools/01%20-%20Python/README.md#programs-that-fly-the-drone), [ADR 0034](decisions/0034-program-libraries.md) |
| calibrate the magnetometer | [Magnetometer calibration](tools/mag-calibration.md) |
| validate the embedded filter | [Validation against the reference](tools/validation.md) |
| use BLE | [BLE telemetry](firmware/ble.md) |
| fly from the app, or work on its protocol | [ACwing Pilot protocol v2](firmware/protocol-v2.md) and the [handover](https://github.com/ACwing-UAV/ACwing_FW/blob/main/02%20-%20Tools/02%20-%20App/HANDOVER_FW.md) |
| understand the battery failsafes, calibrate the battery | [Battery and failsafes](firmware/battery.md) |
| download and read a flight log | [Flight log and USB](firmware/logging.md) |
| know why something is the way it is | [Decisions](decisions/index.md) |
| fix a problem | [Troubleshooting](guides/troubleshooting.md) |
| change this documentation | [Writing the documentation](project/documentation.md) |

The theory pages give each equation in the form used by the code, with the
name of the file that implements it.

---

**Author:** Andrea Cirillo, ACwing firmware and PC tools.
