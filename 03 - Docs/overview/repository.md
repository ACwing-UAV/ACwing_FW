# Repository structure

The repository has eight numbered top-level folders: the firmwares
(shared flight code, STM32H743, Bluetooth module, ACwing Flow bridge), the PC tools, the ROS 2 workspace and the documentation. Names follow the ACwing convention of the
hardware repository: `ACwing_<part>_<what>` (firmware `ACwing_FC_H7`,
Python package `acwing_tools`, MATLAB viewer `acwingLiveViewer`, logs
`acwing_log_*`). Names of the filter itself (`iekf.c`, `iekfAttitude.m`, …)
keep the name of the algorithm.

```
ACwing_FW/
├── 00 - FC_FW/                     shared code of the flight controller, independent of the chip: no project of its own
│   ├── App/                        application code, no HAL
│   │   ├── app/                    app_config.h (compile-time parameters),
│   │   │                           flight_loop (the loop of the ImuTask, no HAL and no RTOS; with flow_tof, board_temp, sample_clock),
│   │   │                           est_pipeline (multi-rate attitude estimation), tlm_build (telemetry frames),
│   │   │                           app_task (protocol v2: commands, params, flash, v2 frames), params,
│   │   │                           cfg_store (configuration image), fc_shared (ImuTask <-> AppTask data),
│   │   │                           ext_sens (ExtTask: probe/poll the Qwiic ToF and flow, host-tested),
│   │   │                           batt_task (BattTask: battery monitor, signals the flight core),
│   │   │                           log_task (LogTask: flight log, USB log commands)
│   │   ├── filters/                state estimators (no HAL, no RTOS, host-testable)
│   │   │   ├── iekf/               attitude IEKF on SO(3): so3 (Exp/Log, orthonormalisation), iekf (filter),
│   │   │   │                       accwin (rotation-compensated acc mean), calib (static calibration window)
│   │   │   └── altitude_kf/        altitude Kalman filter (alt_est): height, climb rate, baro and acc bias
│   │   ├── control/                fc_*.c (flight core: arming, modes, TAKEOFF/LAND/HOLD, failsafes), alt_ctrl (height
│   │   │                           loop), calib_mgr (calibrations), checks (pre-flight), battery (estimator:
│   │   │                           cells, level, state of charge, time left), control hooks (weak,
│   │   │                           empty)
│   │   ├── log/                    flight log: log_format.h (on-flash format), log_store (sector ring),
│   │   │                           log_queue (producer rings), log_feed (record builders), log_flash_ram
│   │   ├── drivers/                chip drivers, portable (bus given as function pointers, host-testable):
│   │   │                           sensor_bus.h, imu_lsm6dsv16x (IMU, FIFO parser), iis2mdc (compass),
│   │   │                           vl53l1x (ToF), flow_bridge (ACwing Flow), ublox and teseo (GNSS), rc (radio receivers)
│   │   ├── bsp/usb/                USB CDC device: configuration and descriptors
│   │   ├── telemetry/              frame format and CRC (telemetry.h);
│   │   │                           tlm_ble: BLE queues HI/LO + link state; proto_v2 (app protocol ids and
│   │   │                           layouts), app_link (CMD receive side), app_time (delay of the
│   │   │                           frames of the app), ack_cache, usb_link (USB byte
│   │   │                           stream), bridge_* (link H7 <-> BLE bridge, ADR 0016), spsc
│   │   │                           (all host-testable)
│   │   └── third_party/            ST lsm6dsv16x-pid driver (BSD-3), ST USB device library 2.11.6 (st_usb, SLA0044)
│   ├── Boot/                       MCUboot sources, its chip-independent port, development key, public release keys
│   ├── Drivers/CMSIS, Middlewares/ CMSIS-Core and CMSIS-RTOS2 headers, FreeRTOS 10.6.2
│   ├── Tests/host/                 host tests (make): flight core, failsafes, TAKEOFF/LAND, altitude filter,
│   │                               drivers, AppTask protocol, BLE rings; ExtTask end to end with the Flow
│   │                               bridge logic of 01 - FLOW_FW; battery (power_test); flight log (log_test)
│   └── Tests/target/               CPU load of the flight loop on an emulated Cortex-M7 (perf_fw.py)
├── 01 - FLOW_FW/                   ACwing Flow bridge firmware (STM32C011F4U6): PMW3901 over SPI -> I²C target
│                                   0x3B; Makefile, CMSIS only, host tests; see its README
├── 02 - Tools/                     PC tools (MATLAB and Python, equivalent) and the ACwing Pilot app
│   ├── 00 - Matlab/                MATLAB tools (R2019b+)
│   │   ├── initPath.m              adds every folder below to the path
│   │   ├── Viewer/                 acwingLiveViewer.m (live 3D triad + logging, USB or BLE), quat2rotmLocal.m
│   │   ├── Telemetry/              parseTelemetry, decode*, crc16ccitt, statusDiagnosis
│   │   ├── MagCalib/               calibMagAxes.m (axis map + hard-iron), fitHardIron.m, magCheck.m
│   │   ├── FlightLog/              acwingLogDownload.m (USB, BLE), acwingLogDecode.m (flight log format 1)
│   │   └── FiltersComparison/      tlmCapture, tlmSniffer, compareEmbeddedVsMatlab
│   │       ├── IEKF_originalVersion/   ORIGINAL filter developed in MATLAB: iekfAttitude.m, expSO3, logSO3, skewSym
│   │       └── IEKF_embeddedVersion/   EXTENDED filter: iekfAttitudeEmb.m + iekfCore*.m (MATLAB mirror of the C code)
│   ├── 01 - Python/                Python equivalents of the MATLAB tools (package acwing_tools, CLI acwing-tools)
│   │   ├── acwing_tools/           viewer, capture + sniffer, compare, magcalib, telemetry,
│   │   │                           ble_io (BLE link, bleak), filters/ (original + embedded mirror),
│   │   │                           logio (.mat logs), simulate, flightlog (flight log download + decode)
│   │   ├── tests/                  pytest suite: parity with the MATLAB outputs, recorded captures
│   │   ├── pyproject.toml, requirements.txt
│   │   └── README.md               installation, MATLAB ↔ Python map, commands
│   └── 02 - App/                   ACwing Pilot: flight/telemetry/settings/calibration app (web/PWA, iOS, Android)
│       ├── src/                    React + TypeScript; protocol/ (v2 frames and commands), sim/ (reference drone)
│       ├── HANDOVER_FW.md          drone ↔ app protocol v2: what the firmware must implement
│       ├── HANDOVER_INDOOR.md      indoor flight over Bluetooth only: requirements for app and firmware
│       ├── HANDOVER_FRAMES.md      frames with 6 and 8 motors: requirements for the firmware
│       └── README.md               run, simulator, native builds
├── 03 - Docs/                      documentation site sources (MkDocs Material): theory, firmware,
│   │                               tools, guides, decisions (ADR); renders on GitHub as well
│   ├── api/                        API reference landing page; Doxygen output goes to api/fc, api/flow
│   └── requirements.txt            pinned MkDocs versions
├── 04 - FC_H7_FW/                  firmware of the flight controller (STM32H743) for the flight board and the NUCLEO-H753ZI;
│   │                               Makefile, compiles App/ of 00 - FC_FW; see its README
│   ├── app/, bsp/, board/          tasks; drivers of the peripherals; pins of each board
│   ├── boot/, release/             bootloader; keys and signed releases
│   └── Tests/                      host tests, simulated sensors, emulator scripts (Renode)
├── 05 - BRIDGE_FW/                 firmware of the Bluetooth module (STM32WB5MMG); Makefile; see its README
│   ├── app/, ble/, bsp/            pipe between phone and serial link; GATT service; clocks and serial port
│   └── vendor/                     BLE stack of ST and the files it needs
├── 06 - ESC_FW/                    AM32 for the ACwing ESC (AT32F421): target, settings, build; see its README
├── 07_ROS2/                        ROS 2 workspace (Linux): messages, model of the Mech B1, bridge, RViz, programs in C++ and Python; no spaces in the
│                                   name because ROS 2 does not start with them (ADR 0031); see its README
├── .github/workflows/docs.yml      CI: Doxygen + mkdocs build --strict, publish to GitHub Pages
├── .github/workflows/app-native.yml  CI: Android APK of the app (artifact)
├── .github/workflows/app-ios.yml     CI: iOS simulator build, when the Xcode project or the packages change
├── mkdocs.yml                      site configuration (navigation, math, Mermaid, link checking)
├── Doxyfile.fc, Doxyfile.flow      API reference of the firmwares (Doxygen + Graphviz)
├── .gitignore                      build outputs (site/, api/fc, api/flow) are not versioned
└── README.md                       short entry point: what ACwing is, how to start, links to this site
```

**Paths in this document.** Short paths are relative to the folder they
belong to:

| Paths like | Are relative to |
|---|---|
| `App/…` | `00 - FC_FW/` |
| `app/…`, `bsp/…`, `board/…` | `04 - FC_H7_FW/` |
| `Viewer/…`, `MagCalib/…`, `FiltersComparison/…`, `initPath.m` | `02 - Tools/00 - Matlab/` |
| `acwing_tools/…`, `tests/…` | `02 - Tools/01 - Python/` |

**Three implementations of the same filter**, each with its role:

| Implementation | Role |
|---|---|
| `App/filters/iekf/` (C, float32) | what flies |
| `FiltersComparison/IEKF_originalVersion/` (MATLAB) | the filter as first designed, kept **unchanged** as the reference of the equations |
| `FiltersComparison/IEKF_embeddedVersion/` (MATLAB) | MATLAB mirror of the C code, written line by line after `iekf.c`, with every improvement of [IEKF on the microcontroller](../theory/iekf-embedded.md) |

`acwing_tools/filters/` (Python) ports both MATLAB filters, matching them to
~1e-14.

**Where to start:** see the table on the [home page](../index.md#where-to-start).
