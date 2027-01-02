<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/ACwing-UAV/ACwing/main/brand/ACwing_logo_white.png">
    <img alt="ACwing" src="https://raw.githubusercontent.com/ACwing-UAV/ACwing/main/brand/ACwing_logo_black.png" width="260">
  </picture>
</p>

<h1 align="center">ACwing – firmware</h1>

<p align="center">
  Flight controller on STM32H743 · Bluetooth bridge on STM32WB5MMG<br>
   attitude IEKF and altitude Kalman filter · FreeRTOS<br>
  ACwing Flow bridge on STM32C011 · PC tools in MATLAB and Python · ACwing Pilot app<br>
  by Andrea Cirillo
</p>

---

<p align="center">
  <img alt="ACwing FC rev A: STM32H743 in the middle, the STM32WB5MMG Bluetooth module on the board edge" src="03%20-%20Docs/assets/images/ACwing_FC_revA.jpg" width="720"><br>
  <em>ACwing FC rev A, render of the CAD model: the board has not been built yet.</em>
</p>

**ACwing** is an open project for small multirotors. The hardware (flight
controller, 4-in-1 ESC, GNSS and optical-flow expansions) is in
[ACwing_HW](https://github.com/ACwing-UAV/ACwing_HW), the mechanics in
[ACwing_Mechs](https://github.com/ACwing-UAV/ACwing_Mechs); the
[ACwing](https://github.com/ACwing-UAV/ACwing) system repository pins the
versions that belong together. This repository holds the software:

| Folder | What |
|---|---|
| [`00 - FC_FW`](00%20-%20FC_FW) | shared code of the flight controller, independent of the chip: attitude IEKF on SO(3), altitude Kalman filter, flight core with arming, failsafes and TAKEOFF/LAND, battery monitor and failsafes, flight log with USB download, ACwing Pilot protocol v2, telemetry over USB and BLE |
| [`01 - FLOW_FW`](01%20-%20FLOW_FW) | ACwing Flow bridge firmware (STM32C011): PMW3901 optical flow → I²C target |
| [`02 - Tools`](02%20-%20Tools) | PC tools in MATLAB and Python (live viewer, calibration, validation) and the ACwing Pilot app |
| [`03 - Docs`](03%20-%20Docs) | the documentation: theory, firmware, tools, guides, decisions |
| [`04 - FC_H7_FW`](04%20-%20FC_H7_FW) | **firmware of the flight controller** (STM32H743), for the flight board and the NUCLEO-H753ZI: drivers, tasks, bootloader; compiles the code of `00 - FC_FW` |
| [`05 - BRIDGE_FW`](05%20-%20BRIDGE_FW) | firmware of the Bluetooth module of the flight board (STM32WB5MMG) |
| [`06 - ESC_FW`](06%20-%20ESC_FW) | AM32 for the ACwing ESC (AT32F421): target, settings and build |
| [`07_ROS2`](07_ROS2) | ROS 2 workspace for a Linux PC: the telemetry as topics, model of the drone, RViz, programs in Python and C++ |

## Documentation

The documentation is published at **[acwing-uav.github.io/ACwing_FW](https://acwing-uav.github.io/ACwing_FW/)**,
built from [`03 - Docs`](03%20-%20Docs/index.md); the pages also read directly on
GitHub. The [API reference](https://acwing-uav.github.io/ACwing_FW/api/fc/) (Doxygen) exists only on the published site.

| Start here | |
|---|---|
| [Home](03%20-%20Docs/index.md) | what ACwing is, status, where to start |
| [Repository structure](03%20-%20Docs/overview/repository.md) | every folder and file |
| Theory | [vehicle model](03%20-%20Docs/theory/vehicle-model.md) · [attitude IEKF](03%20-%20Docs/theory/iekf.md) · [IEKF on the microcontroller](03%20-%20Docs/theory/iekf-embedded.md) · [altitude Kalman filter](03%20-%20Docs/theory/altitude-kf.md) |
| Firmware | [architecture](03%20-%20Docs/firmware/architecture.md) · [flight core](03%20-%20Docs/firmware/flight-core.md) · [sensors](03%20-%20Docs/firmware/sensors.md) · [battery](03%20-%20Docs/firmware/battery.md) · [flight log and USB](03%20-%20Docs/firmware/logging.md) · [protocol v2](03%20-%20Docs/firmware/protocol-v2.md) · [BLE](03%20-%20Docs/firmware/ble.md) · [STM32H743 port](03%20-%20Docs/firmware/h7.md) · [Flow bridge](03%20-%20Docs/firmware/flow-bridge.md) · [build](03%20-%20Docs/firmware/build.md) · [testing](03%20-%20Docs/firmware/testing.md) |
| Tools | [PC tools and live viewer](03%20-%20Docs/tools/pc-tools.md) · [magnetometer calibration](03%20-%20Docs/tools/mag-calibration.md) · [validation](03%20-%20Docs/tools/validation.md) |
| Why it is built this way | [decisions (ADR)](03%20-%20Docs/decisions/index.md) |
| API | Doxygen: [FC firmware](https://acwing-uav.github.io/ACwing_FW/api/fc/) · [Flow bridge](https://acwing-uav.github.io/ACwing_FW/api/flow/) · [how it is built](03%20-%20Docs/api/index.md) |

## Quick start

| I want to… | |
|---|---|
| build and flash the FC firmware | `make flash BOARD=nucleo_h743` in `04 - FC_H7_FW`: [Building and flashing](03%20-%20Docs/firmware/build.md) |
| see the attitude live | MATLAB `acwingLiveViewer` or `acwing-tools viewer`: [PC tools](03%20-%20Docs/tools/pc-tools.md) |
| fly the firmware on the PC, with a simulated drone | [`00 - FC_FW/Tests/sitl`](00%20-%20FC_FW/Tests/sitl/README.md) |
| write a program that flies it, in Python or C++ | [`acwing`](02%20-%20Tools/01%20-%20Python/README.md#programs-that-fly-the-drone), [ROS 2](07_ROS2/README.md#programs) |
| run the host tests | `make` in `00 - FC_FW/Tests/host`, `make check` in `04 - FC_H7_FW` and `05 - BRIDGE_FW`, `make test` in `01 - FLOW_FW`: [Testing](03%20-%20Docs/firmware/testing.md) |
| build the documentation | `pip install -r "03 - Docs/requirements.txt"`, `mkdocs serve`: [Writing the documentation](03%20-%20Docs/project/documentation.md) |

## Status

**Nothing of the current boards has been built, and nothing has flown.**

- **Attitude estimation:** validated against the MATLAB reference on an earlier prototype (≤ 0.003 σ). To be repeated on
  the STM32H743.
- **Flight controller on the STM32H743:** written, with the drivers, the control loops, DShot, the failsafes, the log, USB and
  the firmware update. Tested on the PC and in an emulator, never on hardware. Development board: **NUCLEO-H753ZI**.
- **Bluetooth bridge:** written and tested on the PC; it needs the module of the flight board.
- **Motors:** no outputs in the normal image; a bench image (`MOTORS_ENABLE=1`) drives them, propellers off.

Details and next steps: [Roadmap](03%20-%20Docs/project/roadmap.md).
