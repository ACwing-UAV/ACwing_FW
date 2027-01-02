# Roadmap

```mermaid
flowchart LR
  A["Software written<br/><b>PC tests and emulator</b>"] --> B["Bench on the<br/><b>NUCLEO-H753ZI</b>"]
  B --> C["Flight board rev A:<br/>Bluetooth, ESCs,<br/>propellers off"]
  C --> F["First flights"]
```

## Open work

Each line is one issue with its steps. Nothing of the current firmware has run on hardware, and nothing has flown.

| Scope | Issues |
|---|---|
| Bench, propellers off, in this order | [#186](https://github.com/ACwing-UAV/ACwing_FW/issues/186) settings, arming, outputs, CPU and memory<br>[#187](https://github.com/ACwing-UAV/ACwing_FW/issues/187) failsafes, landing, crash stop, faults<br>[#189](https://github.com/ACwing-UAV/ACwing_FW/issues/189) attitude filter, gyro scale, compass<br>[#188](https://github.com/ACwing-UAV/ACwing_FW/issues/188) hand launch and flip |
| App on real phones | [#184](https://github.com/ACwing-UAV/ACwing_FW/issues/184) flying with the native app<br>[#185](https://github.com/ACwing-UAV/ACwing_FW/issues/185) themes, texts, throttle inputs, reconnection |
| Other boards | [#190](https://github.com/ACwing-UAV/ACwing_FW/issues/190) NUCLEO-H753ZI<br>[#191](https://github.com/ACwing-UAV/ACwing_FW/issues/191) ACwing Flow and GPS<br>[#192](https://github.com/ACwing-UAV/ACwing_FW/issues/192) radio receiver |
| ROS 2 | [#260](https://github.com/ACwing-UAV/ACwing_FW/issues/260) checks on a Linux PC, simulation with the flight code, flight logs |
| PC tools | [#31](https://github.com/ACwing-UAV/ACwing_FW/issues/31) MATLAB tools with real MATLAB |
| Flights, propellers on | [#193](https://github.com/ACwing-UAV/ACwing_FW/issues/193) thrust stand, tethered hover, tuning, position hold<br>[#194](https://github.com/ACwing-UAV/ACwing_FW/issues/194) hand launch and flip<br>[#195](https://github.com/ACwing-UAV/ACwing_FW/issues/195) estimators on the flight logs |
| To write | [#196](https://github.com/ACwing-UAV/ACwing_FW/issues/196) drivers and Bluetooth of the flight board<br>[#197](https://github.com/ACwing-UAV/ACwing_FW/issues/197) firmware updates of the two MCUs<br>[#198](https://github.com/ACwing-UAV/ACwing_FW/issues/198) navigation with GPS<br>[#42](https://github.com/ACwing-UAV/ACwing_FW/issues/42) autotuning, [proposal](../decisions/0030-attitude-autotune.md)<br>[#199](https://github.com/ACwing-UAV/ACwing_FW/issues/199) app on the USB cable<br>[#201](https://github.com/ACwing-UAV/ACwing_FW/issues/201) firmware clean-up |
| To decide | [#200](https://github.com/ACwing-UAV/ACwing_FW/issues/200) height limit and KILL hold outdoors, long falls |

## Firmware features

- **Indoor flight over Bluetooth only** (no radio receiver): app life cycle,
  kill path, silence timers, bridge supervision, crash detection. Requirements
  and tests in
  [`HANDOVER_INDOOR.md`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/02%20-%20Tools/02%20-%20App/HANDOVER_INDOOR.md):
  tests 1 to 11 must pass before the first free indoor flight. Done: the indoor rules (0.18.0, `flightArea`): no ACRO,
  hand launch or flip, and no arming without a ToF; crash and grab detection (0.19.0);
  the landing after 1 s of silence that is not given back (0.20.0); no magnetometer while armed indoors (0.21.0);
  every failsafe hover ends with a landing (0.22.0);
  the landing also without a height and with a wrong hover estimate (0.23.0);
  the record of the link for each flight (0.24.0).
- **Vehicle Mech B1** (hover thrust about 0.2 instead of 0.51): the vertical
  thrust constants follow the hover estimate and the altitude validity expires
  (firmware 0.17.0, host-tested on an assumed plant,
  [ADR 0010](../decisions/0010-hover-thrust-model.md#amendments-firmware-0170-thrust-relative-to-the-hover)).
  The frame profile (firmware 0.30.0, [Control](../firmware/control.md#frame-profile)) sets hover thrust,
  thrust curve, motor limit and cells. Next: measure thrust, inertia and motor lag on
  the bench, then the rate-loop gains, the sample rates and the
  flip.
- **Frames with 6 and 8 motors** ([`HANDOVER_FRAMES.md`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/02%20-%20Tools/02%20-%20App/HANDOVER_FRAMES.md)):
  layouts, mixer and output maps done (firmware 0.30.0, [Control](../firmware/control.md#motor-layout), host-tested only).
  The two currents of the ESCs (FR7) are read on the STM32H743. The loss of one ESC (FR6, firmware 0.33.0) is seen from its current on X8 and octo X, and the drone
  [lands at once](../firmware/control.md#loss-of-one-esc): simulation only. Next: the bench, propellers off.
- FLOW_TOF calibration: ToF offset, flow scale, axis-sign check. Then POS_HOLD
  on the flow velocity.
- ACwing Pilot app: flight logs (BLE last flight, USB all logs, viewer,
  export) and the battery items of
  [`HANDOVER_APP.md`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/02%20-%20Tools/02%20-%20App/HANDOVER_APP.md)
  are written and tested on the simulator: run them against the board. Still
  open: USB in the native Android app.
- The app on the USB link (Web Serial): telemetry, Settings, Calibration and
  logs without the flight controls are written and tested on the simulator: run
  them against the board (ADR 0009 and
  [ACwing Pilot protocol v2](../firmware/protocol-v2.md#usb-a-ground-link)).
- GNSS (ACwing GPS board): input done in 0.15 (M10 on Qwiic, NAV, checks; ADR 0014) and 0.37 (Teseo-LIV4F of the rev C; ADR 0018), and 0.38 (its compass gives the heading; ADR 0019); in 0.48 the horizontal estimator
  with home and magnetic declination, and POS_HOLD outdoors (ADR 0026); in 0.49 RTH and the distance geofence (ADR 0027). The app has the map (ADR 0028). Nothing of it has flown yet.

## Estimation

- Gyro scale and misalignment calibration (turntable or known rotations), then
  a lower `IEKF_SIGMA_GYRO`.
- Verify the magnetometer latency $\bar\tau$ on the bench, with a constant-rate
  rotation about the vertical. The internal filter delay of the compass is not
  modelled.
- 1920 Hz sampling of the flight board: confirm on the spectra of both IMUs that no line in 0–90 Hz moves with the speed of the motors.
- The comparison with the reference filter on the STM32H743 ([procedure](../tools/validation.md), `REPLAY=1` and `2`)

## Flight controller and Bluetooth bridge

An **STM32H743** for the flight and an **STM32WB5MMG** for Bluetooth ([ADR 0016](../decisions/0016-h7-and-ble-bridge.md)). The development board
is the **NUCLEO-H753ZI**. It has no Bluetooth, so everything that needs the phone waits for the flight board rev A.

**Written, tested on the PC and in part in an emulator, never on hardware:**

| What | Where |
|---|---|
| Start-up, clocks, tasks, two IMUs, barometer and compass, Qwiic ports, log on the card, USB | [STM32H743](../firmware/h7.md) |
| DShot with the KILL latch, telemetry of the ESCs; bench image only | [DShot](../firmware/dshot.md) |
| Loss of one motor with 6 or 8 motors, loss of one ESC (simulation) | [Control](../firmware/control.md#loss-of-one-esc) |
| Link with the Bluetooth module, its supervision, KILL from the receive interrupt, time of the app | [Link](../firmware/bridge-link.md) |
| Bootloader, flash map, update over USB and Bluetooth, of the module and of the flow board | [ADR 0021](../decisions/0021-h7-bootloader.md) to [0024](../decisions/0024-firmware-transfer.md) |
| Signed releases: the tools are ready, the keys are still to be made | [Guide](../guides/release.md) |

**Next:**

1. NUCLEO-H753ZI: console, IMU, compass and barometer, card, USB, battery, DShot on the oscilloscope ([#190](https://github.com/ACwing-UAV/ACwing_FW/issues/190)).
2. The attitude filter against the reference, on the same board.
3. Flight board rev A: Bluetooth, KILL, ESCs, acceptance tests of the indoor flight ([#196](https://github.com/ACwing-UAV/ACwing_FW/issues/196)).

## ROS 2

Workspace, messages, model of the Mech B1 and bridge are written ([ADR 0031](../decisions/0031-ros2.md)), tested with made-up data and with the flight code on a simulated drone. Programs in Python and C++ fly the simulated drone, with and without ROS 2 ([ADR 0034](../decisions/0034-program-libraries.md)). The app passes on the orders of a PC to the real one ([ADR 0035](../decisions/0035-control-from-the-pc.md)), to be tried. Next: the flight logs as `rosbag2` recordings.

## Control

- **Done in firmware 0.7.0** ([Attitude control and mixer](../firmware/control.md)):
  rate PID at 960 Hz with a filtered (and optionally notched) gyro, tilt loop
  at 240 Hz, quad-X mixer with airmode, thrust curve and battery compensation
  (ADR 0010 §1), stall watchdog, tuning parameters in the app. Host-tested in
  closed loop (`ctrl_test`); to be tuned on the bench and the first flights.
- **Done too:** the hover-thrust estimate of ADR 0010.
- Next: the thrust stand and the first tethered hover.
- **Guided mode** ([ADR 0033](../decisions/0033-guided-mode.md), firmware 0.59.0): moves and turns asked by a program, in simulation only. On it: blocks in the app (written, tried on its simulator), libraries in Python and C++, actions of ROS 2 ([ADR 0034](../decisions/0034-program-libraries.md)), speeds and `cmd_vel` (0.60.0), control from the PC through the app ([ADR 0035](../decisions/0035-control-from-the-pc.md)). Next: the first flights.
- A **thrust model** in the estimators: rejecting sustained accelerations in
  the IEKF acc update, and as an input of the altitude filter.
- On the first flight logs (c4dynamics review, 2026-11), compare for the IEKF
  accelerometer noise: the current $\sigma_{acc}$ (sensor scatter only), a
  model-error term $\sigma_{acc}^2 = \text{scatter}^2 + \sigma_{sf}^2$ with
  $\sigma_{sf}$ ≈ 0.05–0.1, and the thrust model. In the notebook the extra
  error of unmodelled acceleration was mostly heading.
- Check the gyro bias estimate in the flight logs (`LR_EST`, 0.1 mrad/s): it
  must stay within its calibration value during manoeuvres (bias leakage).
- Option: a right-invariant error, if hand launch makes large-error
  convergence a requirement (MATLAB first, against the cold-start test).
