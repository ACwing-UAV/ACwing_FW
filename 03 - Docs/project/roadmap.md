# Roadmap

```mermaid
flowchart LR
  P1["Phase 1<br/>attitude IEKF<br/><b>done, on the board</b>"] --> P2["Phase 2<br/>BLE, app protocol v2,<br/>altitude, Flow bridge,<br/>battery, flight log, USB<br/><b>BLE on the board;<br/>the rest host-tested</b>"]
  P2 --> P3["Phase 3<br/>control loops,<br/>motors, thrust model"]
  P2 --> FC["Port to STM32H743<br/>+ BLE bridge"]
  FC --> P3
```

## Open work

Each line is one issue with its steps. Nothing of the current firmware has flown yet.

| Scope | Issues |
|---|---|
| Bench, propellers off, in this order | [#186](https://github.com/ACwing-UAV/ACwing_FW/issues/186) settings, arming, outputs, CPU and memory<br>[#187](https://github.com/ACwing-UAV/ACwing_FW/issues/187) failsafes, landing, crash stop, faults<br>[#189](https://github.com/ACwing-UAV/ACwing_FW/issues/189) attitude filter, gyro scale, compass<br>[#188](https://github.com/ACwing-UAV/ACwing_FW/issues/188) hand launch and flip |
| App on real phones | [#184](https://github.com/ACwing-UAV/ACwing_FW/issues/184) flying with the native app<br>[#185](https://github.com/ACwing-UAV/ACwing_FW/issues/185) themes, texts, throttle inputs, reconnection |
| Other boards | [#190](https://github.com/ACwing-UAV/ACwing_FW/issues/190) NUCLEO-H753ZI and Bluetooth bridge<br>[#191](https://github.com/ACwing-UAV/ACwing_FW/issues/191) ACwing Flow and GPS<br>[#192](https://github.com/ACwing-UAV/ACwing_FW/issues/192) radio receiver |
| PC tools | [#31](https://github.com/ACwing-UAV/ACwing_FW/issues/31) MATLAB tools with real MATLAB |
| Flights, propellers on | [#193](https://github.com/ACwing-UAV/ACwing_FW/issues/193) thrust stand, tethered hover, tuning, position hold<br>[#194](https://github.com/ACwing-UAV/ACwing_FW/issues/194) hand launch and flip<br>[#195](https://github.com/ACwing-UAV/ACwing_FW/issues/195) estimators on the flight logs |
| To write | [#196](https://github.com/ACwing-UAV/ACwing_FW/issues/196) drivers of the flight board<br>[#197](https://github.com/ACwing-UAV/ACwing_FW/issues/197) firmware updates of the two MCUs<br>[#198](https://github.com/ACwing-UAV/ACwing_FW/issues/198) navigation with GPS<br>[#42](https://github.com/ACwing-UAV/ACwing_FW/issues/42) autotuning<br>[#199](https://github.com/ACwing-UAV/ACwing_FW/issues/199) app on the USB cable<br>[#201](https://github.com/ACwing-UAV/ACwing_FW/issues/201) firmware clean-up |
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
- The app on the USB link (Web Serial): telemetry, Settings and Calibration
  without the flight controls (the firmware side is done, ADR 0009 and
  [ACwing Pilot protocol v2](../firmware/protocol-v2.md#usb-a-ground-link)).
- GNSS (ACwing GPS board): input done in 0.15 (M10 on Qwiic, NAV, checks; ADR 0014) and 0.37 (Teseo-LIV4F of the rev C; ADR 0018), and 0.38 (its compass gives the heading; ADR 0019); in 0.48 the horizontal estimator
  with home and magnetic declination, and POS_HOLD outdoors (ADR 0026); in 0.49 RTH and the distance geofence (ADR 0027). The app has the map (ADR 0028). Nothing of it has flown yet.
- ELRS receiver: input arbitration, radio failsafe, STICKS calibration.
- Firmware and app updates (ADR 0015, proposed): MCUboot on the FC with signed images, update over USB and BLE
  from the app, the FC as gateway for the flow board, version check against a release manifest on GitHub Pages.

## Estimation

- Gyro scale and misalignment calibration (turntable or known rotations), then
  a lower `IEKF_SIGMA_GYRO`.
- Verify the magnetometer latency $\bar\tau$ on the bench, with a constant-rate
  rotation about the vertical. The internal filter delay of the LIS2MDL is not
  modelled.
- I²C Fast-mode Plus and 1920 Hz sampling (check the bus edges on a scope
  first).

## Port to the STM32H743 and the BLE bridge

The rev A board with the STM32WB55 was never built, and its code is gone from the firmware. The target is the new flight board: an
**STM32H743** for the flight and an **STM32WB5MMG** for Bluetooth ([ADR 0016](../decisions/0016-h7-and-ble-bridge.md)).
The WB55 NUCLEO stays as the bench until the H7 flies.

- **Done:** the portable code of the [link between the two MCUs](../firmware/bridge-link.md), host-tested; the
  portable sources of `App/` compiled for the Cortex-M7 in the CI; the
  [flight loop](../firmware/architecture.md#the-flight-loop) without HAL and RTOS; the H7 runs that loop on
  one IMU over SPI, without motors (simulated only, no board yet).
- `05 - BRIDGE_FW`: the bridge firmware is written, with host tests; to be run on a board.
- The H7 end of the link is written, with host tests: USART3, reset and supervision of the bridge, no arming without it,
  KILL from the receive interrupt (F3, F4). To be run on the two NUCLEO boards.
- `04 - FC_H7_FW`: start-up, clocks, RTOS and `bsp/` on a NUCLEO-H743, then on the flight board, with the pin map of
  the hardware repository.
- The files of `App/` that still include the HAL or the RTOS (list in `Tests/target/build_m7.py`).
- DShot to the brushless ESCs is written, with the KILL latch read before every frame ([DShot](../firmware/dshot.md)): in a
  bench image only, tested on the PC. To be seen on an oscilloscope, then with an ESC. Speed and temperature come back on the telemetry
  wire (firmware 0.40.0); a motor that does not turn is told to the pilot.
- Loss of one motor in flight with 6 or 8 motors: the drone flies on with the others (firmware 0.41.0, simulation only).
- The STM32H743 loads the firmware of the flow board over the Qwiic cable (firmware 0.44.0, [ADR 0022](../decisions/0022-flow-board-update.md)): host tests only.
- The second IMU takes over in flight when the first one stops (firmware 0.43.0, [ADR 0020](../decisions/0020-second-imu.md)): host tests and emulator only.
- Barometer and compass of the flight board are read, and the axes of its sensors are turned into the body axes
  ([Barometer and compass](../firmware/h7.md#barometer-and-compass)): host tests and emulator only.
- The two Qwiic ports are written ([Qwiic ports](../firmware/h7.md#qwiic-ports)): ToF, flow and GPS compass on the PC and in the
  emulator. The GPS compass gives the heading ([ADR 0019](../decisions/0019-two-compasses.md)).
- The flight log on the microSD card is written ([microSD card](../firmware/logging.md#microsd-card-stm32h743)): host tests and
  emulator only.
- The flash map and the configuration storage of the H7 are written and host-tested
  ([ADR 0017](../decisions/0017-h7-flash-map-and-configuration-journal.md)); to be run on the NUCLEO-H753ZI.
- The time of the app in RC and HEARTBEAT is done (ADR 0016 §5, firmware 0.26.0): old frames held in the phone or in the
  radio are found. Acceptance test 10 is still to be run on the boards.
- The H7 tells the app why it restarted (EVENT 52), switches off the unused Qwiic ports at low battery on 2S and reads the radio
  receiver (firmware 0.47.0): host tests only, the restart also in the emulator. All the drivers of the flight board are written.
- The H7 loads the firmware of the BLE bridge ([ADR 0023](../decisions/0023-ble-bridge-update.md)): tests on the PC only.
- The bootloader of the H7 is written ([ADR 0021](../decisions/0021-h7-bootloader.md)): host tests and emulator only.
- The firmware arrives over USB or Bluetooth ([ADR 0024](../decisions/0024-firmware-transfer.md), firmware 0.46.0), sent by
  `acwing-tools fw flash`: host tests and emulator only. The app sends it too (`#/firmware`).
- Release keys and signed releases ([ADR 0025](../decisions/0025-release-keys.md), [guide](../guides/release.md)): the tools are ready, the keys are still to be made.
- The app shows the published versions and tells when there is a newer one: tried with invented releases only.

## Phase 3: control

- **Done in firmware 0.7.0** ([Attitude control and mixer](../firmware/control.md)):
  rate PID at 960 Hz with a filtered (and optionally notched) gyro, tilt loop
  at 240 Hz, quad-X mixer with airmode, thrust curve and battery compensation
  (ADR 0010 §1), stall watchdog, tuning parameters in the app. Host-tested in
  closed loop (`ctrl_test`); to be tuned on the bench and the first flights.
- **Done too:** the hover-thrust estimate of ADR 0010, the motor power stage on the bench (`MOTORS_ENABLE`).
- Next: the thrust stand and the first tethered hover. DShot is not needed for the
  brushed 8520 motors of the bench frames; the new flight board needs it.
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
