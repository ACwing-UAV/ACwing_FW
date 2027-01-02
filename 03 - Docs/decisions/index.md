# Decisions (ADR)

Each **Architecture Decision Record** explains one choice that shapes the
code: the context, what was decided, what it costs, and what was rejected.
The records are short and are not rewritten. When a decision changes, a new
record replaces the old one, and the old one is marked *Superseded*.

| ADR | Decision | Status |
|---|---|---|
| [0001](0001-iekf-on-so3.md) | Attitude: invariant EKF on SO(3) | Accepted |
| [0002](0002-multirate-pipeline.md) | Multi-rate estimation pipeline driven by the IMU FIFO | Accepted |
| [0003](0003-flight-core-in-imu-task.md) | The flight core runs in the ImuTask, isolated from BLE | Accepted |
| [0004](0004-linear-altitude-kf.md) | Altitude: a linear Kalman filter in cascade on the attitude | Accepted |
| [0005](0005-drivers-and-bsp.md) | Portable `drivers/` separate from board-specific `bsp/` | Accepted |
| [0006](0006-flow-bridge-mcu.md) | A bridge MCU for the PMW3901, firmware on registers | Accepted |
| [0007](0007-battery-task.md) | Battery monitor in its own task, decisions in the flight core | Accepted |
| [0008](0008-flash-log-and-usb-cdc.md) | Flight log as a sector ring, downloaded over USB CDC | Accepted |
| [0009](0009-usb-ground-link.md) | USB is a ground link: no flight commands, no arming while connected | Accepted |
| [0010](0010-hover-thrust-model.md) | Hover thrust: normalised collective, battery-compensated mixer, online estimate | Accepted |
| [0011](0011-hand-launch.md) | Hand launch: armed with the motors stopped, toss up, motors started away from the hand | Accepted |
| [0012](0012-autonomous-flip.md) | Autonomous flip: a phased manoeuvre gated on the thrust available now | Accepted |
| [0013](0013-control-law-interface.md) | A generic control-law interface: reference in, getters and setters, swappable laws | Accepted |
| [0014](0014-gnss-input.md) | GNSS input: u-blox M10 on the Qwiic bus, UBX only, detected but not a position source yet | Accepted |
| [0015](0015-firmware-and-app-updates.md) | Firmware and app updates: MCUboot on the FC, the FC as gateway for the flow board, a release manifest on GitHub Pages | Accepted |
| [0016](0016-h7-and-ble-bridge.md) | STM32H743 for the flight, STM32WB5MMG as BLE bridge: repository structure and serial link | Proposed |
| [0017](0017-h7-flash-map-and-configuration-journal.md) | STM32H743: flash map (bootloader, two slots, configuration) and append-only configuration journal | Proposed |
| [0018](0018-teseo-gnss-receiver.md) | GPS board rev C: Teseo-LIV4F, configured in its own flash, NMEA with PSTMPVRAW | Accepted |
| [0019](0019-two-compasses.md) | Two compasses: one gives the heading, the other one checks it | Accepted |
| [0020](0020-second-imu.md) | Second IMU: a spare that takes over, never an average | Accepted |
| [0021](0021-h7-bootloader.md) | Bootloaders: MCUboot on the STM32H743, ST's ROM bootloaders for the bridge and the flow board | Proposed |
| [0022](0022-flow-board-update.md) | The flight controller carries the firmware of the flow board and loads it | Proposed |
| [0023](0023-ble-bridge-update.md) | The flight controller carries the firmware of the BLE bridge and loads it | Proposed |
| [0024](0024-firmware-transfer.md) | Firmware transfer to the STM32H743 over USB and Bluetooth | Proposed |
| [0025](0025-release-keys.md) | Two release keys, one in GitHub and one in reserve | Accepted |
| [0026](0026-position-from-the-gnss.md) | Position from the GNSS: a small filter of its own, and a check of the compass | Accepted |
| [0027](0027-return-to-home.md) | Return to home and largest distance | Accepted |
| [0028](0028-app-map.md) | Map in the app | Accepted |
| [0029](0029-left-handed-compass.md) | The axes of the compass are left-handed | Accepted |
| [0030](0030-attitude-autotune.md) | Autotuning of the attitude control | Proposed |
| [0031](0031-ros2.md) | ROS 2 on the PC, reading only | Accepted |
| [0032](0032-computer-on-board.md) | Computer on board: prepare the link, not the Mech B1 | Proposed |
| [0033](0033-guided-mode.md) | Guided mode: the drone flies the orders of a program | Accepted |
| [0034](0034-program-libraries.md) | Programs in Python and C++, with and without ROS 2 | Accepted |
| [0035](0035-control-from-the-pc.md) | Control from the PC: the phone passes on the orders | Accepted |

**New record.** Copy the template below to `NNNN-short-title.md`, add it to
this table and to `nav` in `mkdocs.yml`.

```markdown
# NNNN. Title

- **Status:** Proposed | Accepted | Superseded by NNNN
- **Date:** YYYY-MM-DD

## Context
## Decision
## Consequences
## Alternatives considered
```
