# Testing

The firmware logic is written so that it can run on a PC: the flight core, the
estimators, the drivers and the protocol have no HAL and no RTOS. These are
the tests that run without a board, and what each one proves.

| Suite | Command | Checks | What it covers |
|---|---|---|---|
| FC host tests | `make` in `00 - FC_FW/Tests/host` | 849 checks | flight core, failsafes, IMU watch (#106), TAKEOFF/LAND, altitude filter, drivers, AppTask protocol, BLE rings |
| ExtTask, end to end | same `make` (`ext_test`) | 12 | Qwiic probing and polling, with the real bridge logic of `01 - FLOW_FW` |
| GNSS input | same `make` (`gnss_test`) | 58 | UBX parser and builders, NAV-PVT, the M10 on a simulated DDC, the IIS2MDC, the ExtTask with the GPS board, NAV and CHECKS items 3–5 (ADR 0014) |
| GNSS receiver Teseo-LIV4F | same `make` (`teseo_test`) | about 32,000 | text, solutions from the sentences in any order or with parts missing, on a model of the module with flash and restart: configuration, refusals, no more than two saves, no restart after the first solution, cable pulled out ([page](sensors.md#teseo-liv4f-gps-board-rev-c)) |
| Battery | same `make` (`power_test`) | 184 | estimator, BattTask signals, battery failsafes, BATTERY calibration, CHECKS items 1, 2, 3, 6 and 13, POWER, configuration image |
| Flight log | same `make` (`log_test`) | 2886 | on a simulated NOR memory: sector ring (wrap, re-mount, power loss), queues, LogTask policy, USB download protocol, BLE last-flight download through the AppTask, SET_TIME and LR_TIME |
| USB ground link | same `make` (`link_test`) | 42 | flight commands refused over USB, ARM / TAKEOFF / MOTOR_TEST refused with a USB host (CHECKS item 12), the first link has control of the settings, ACKs to their own link, three producers on one endpoint without cut frames, calibration aborted when USB closes |
| Time of the app | same `make` (`app_time_test`) | 261 | delay of a frame from the time of the app: every delay up to 2.4 s, bursts, silences, drift of 100 ppm for an hour, jumps of the clock, a new connection, old apps; sticks and silence through `app_link` ([rule](flight-core.md#time-of-the-app)) |
| Link to the BLE bridge | same `make` (`bridge_test`) | 136 | both ends of the H7 ↔ WB5MMG link ([page](bridge-link.md)) on a wire that loses, corrupts and cuts frames: KILL with the queue full and no window, age limits with two clocks, frames held for 1 s, telemetry window, reset limit of the supervision |
| DShot outputs | same `make` (`dshot_test`) | 120 | frames against published values, timer ticks, DMA words read back as an ESC does, ARM after 4 s of stops, then 1.5 s, one-shot frames, KILL, motor test, commands, telemetry bit ([page](dshot.md)) |
| Telemetry of the ESCs | same `make` (`esc_tlm_test`) | 189 | the ten bytes, four ESCs on one wire (late, silent, wrong, noise), a motor that does not turn, a hot ESC ([page](dshot.md#telemetry-of-the-escs)) |
| Confirmation of a new firmware | same `make` (`confirm_test`) | 9 | 60 s of IMU and estimate without a break, never while armed, a failed write tried again ([Bootloader](h7.md#bootloader)) |
| Time step of the rate loop | same `make` (`rate_dt_test`) | 17 | Mech B1 on the 6-DOF plant with a sensor from 864 to 1056 Hz: nominal against measured step, one sample missing, steps that are not a time |
| Autotuning, calculations only | same `make` (`tune_test`) | 329 | test signal, model of each axis and gains on the real attitude control and mixer with random vehicles: 270 tests in hover (light wind, wrong start gains, other frames, gusts, inertia of the CAD model) and 150 on a stand (friction, and the printed one); refused tests leave the gains alone. `tune_test -v` prints the tables ([ADR 0030](../decisions/0030-attitude-autotune.md)) |
| Tuning stand | same `make` (`stand_test`) | 9200 | flight core, cascade law and control loop on a drone held by the printed stand (**assumed**): the whole test on roll and pitch against the true model, refused starts, 15 reasons to stop at 11 moments each, motors off in time and no result from half a test, a second test after an abort, stand turned the wrong way, gains that oscillate. `stand_test -v` prints the times |
| Flight loop | same `make` (`flight_loop_test`) | 143 | the loop of the ImuTask on a simulated board, down to the motor values: 43 s with take-off, position hold, landing, bus errors, a FIFO overrun, the IMU lost and found. Order, times and rates of every call against a reference taken from the loop before it was moved ([below](#flight-loop)); the loop alone at 960 and 1920 gyro steps/s |
| Simulated flights | `make -j` in `00 - FC_FW/Tests/sitl`, Linux and Windows | 20 flights | the real firmware in closed loop with a simulated Mech B1: hold, sticks, wind, landing, orders of a program, and failures ([below](#simulated-flights)) |
| Optical flow | same `make` (`flow_test`) | 40 | from the raw counts of a geometric camera to the ground speed: slides at three heights, tilts in place, `flowScale`; the position hold on it with four sizes of a count ([page](sensors.md#from-counts-to-speed)) |
| Attitude IEKF, cold start | same `make` (`iekf_test`) | 32 | the production estimator pipeline (`app_est_config()`) re-initialised 30°–179° off, static and moving, with and without the tangential innovation ([Cold start](../theory/iekf-embedded.md#cold-start-and-re-initialisation)) |
| Attitude IEKF, covariance | same `make` (`cov_test`) | 4 | the 3×3 block algebra against the full matrices in double precision: 20,000 random steps, 10 min of filter, P symmetric and positive |
| Heading without the magnetometer | same `make` (`heading_test`) | 34 | the production estimator pipeline with the indoor hold: 10 min of flight with a disturbed field, DISARM, a wrong heading and gyro bias at ARM, ARM at rest or in the hand; position hold with a heading that is wrong, drifts or swings ([Heading indoors](flight-core.md#heading-indoors)) |
| Two IMUs | same `make` (`imu_spare_test`); whole loop in `motors_test` of the STM32H743 | 55 | takeover (silent, frozen, only armed, once), limits of the comparison, difference learnt and not learnt from a wrong sensor ([rule](sensors.md#two-imus)) |
| Temperatures, drift of the barometer | same `make` (`board_temp_test`) | 12 | a warm-up of 20 °C through the altitude filter: 0.75 m without the correction, under 3 cm with it, both signs, no step when the value changes ([use](sensors.md#drift-of-the-barometer-with-temperature)) |
| Two compasses | same `make` (`compass_test`) | 239 | the real flight loop and estimator on a simulated drone with two compasses: which one is chosen, axes, comparison, one that stops in flight (no jump, 8° between the two), one that cannot be trusted, both lost, indoors, a calibration of both with one movement ([Two compasses](sensors.md#two-compasses)) |
| Vertical loop, two frames | same `make` (`vert_test`) | 286 | flight core, cascade law, mixer, hover estimate and altitude filter with noisy sensors, at a hover of 0.09 … 0.30 (Mech B1, **assumed** plant) and 0.51 (bench vehicle); ToF + baro, baro only, no height, the motor limit in a climb, the height dying in flight, in TAKEOFF (aborted: idle whatever the stick) and in LAND: after the app falls silent the drone descends and disarms. Expiry of the altitude validity, range of `hoverThr`. `./vert_test -v` prints every run |
| Corner cases of the flight core | same `make` (`corner_test`, `corner6_test`) | 32, 176 | on the vertical and on the 6-DOF simulation: lifted by hand without TAKEOFF, mode change with a LAUNCH in the hand, a covered ToF lens, HOLD in the spool-up, a height that comes back after the arming, the millisecond counter that wraps in flight; take-off from a slope, flips at T/W 2 and 5, a mode change in the rotation, a flip on the optical flow |
| Crash detection | same `make` (`crash_test`) | 2364 | flight core, cascade law and mixer on a 6-DOF plant with a floor, for the bench vehicle and Mech B1 (**assumed**), indoors and outdoors: gusts, off-centre battery, vibration, stick reversals with a low battery, hard landings, touch and go, take-offs with a wrong hover thrust, a covered ToF lens at 20 m, hits, ACRO and flip must not stop the motors, and use at most 70 % of each time; a drone held by hand, upside down, tipped over or without a propeller (within 1.5 s from 1.5 m) must be stopped. The attitude is the true one: errors of the estimator are not covered. `./crash_test -v` prints the margins |
| Landing that is not given back | same `make` (`land_test`) | 1668 | same simulation, the record of the flight, indoor rules: 1 s of silence in every mode, action and setting of `fsAppShort` / `fsAppLong` is a LAND to the floor; who ends it and who does not, in the air and on the floor; LAND of the battery; the 8 s without a height on two frames, with a hover estimate up to 43 % too high, a ceiling and a wrong accelerometer; the touchdown after a hard contact, and a ToF that says "floor" in the air; outdoors hover for `fsHoverTime`, then the long action, also after a second loss. `./land_test -v` prints the landings without a height; no jump after a contact at 1 to 3 m/s |
| Tones of the motors | same `make` (`tones_test`); with the ESCs in `motors_test` of the STM32H743 | 71 | same simulation: which tone and which motor, FIND, the silence in tests, calibrations, updates, with a cable and after a KILL, a flight that ends without a link ([page](dshot.md#tones-on-the-ground)) |
| Motor layouts | same `make` (`layout_test`) | 369 | quad X, hexa X, octo X, Y6, X8 against the real position of each motor: a pure roll, pitch or yaw gives nothing else, saturation keeps roll and pitch, no motor above `motorMax`; output maps; the four motors left by a lost ESC; control loop on 8 outputs down to DShot |
| Loss of one ESC | same `make` (`esc_test`) | 1368 | flight core, cascade law and control loop on a 6-DOF plant with eight motors (**assumed**), X8 and octo X: an ESC stops in a hover, in wind, tilted, turning, climbing, landing; the drone lands level and does not arm again. Broken current wire, gusts, full sticks, wrong hover thrust, weak motors must not be taken for a loss. `./esc_test -v` prints the runs ([Control](control.md#loss-of-one-esc)) |
| Loss of one motor | same `make` (`motor_out_test`) | 55 140 | same plant, hexa X, octo X, Y6 and X8, with the telemetry of the ESCs: every motor stops in a hover, in wind, flying, at full stick; the drone flies on, obeys the sticks and lands, or lands by itself when it must. A telemetry wire that fails, gusts, full sticks and an off-centre battery must take no motor away. Quad: only told. `./motor_out_test -v` prints the runs ([Control](control.md#loss-of-one-motor)) |
| Failsafes in closed loop | same `make` (`failsafe_test`) | 271 | same simulation: the app sends HEARTBEAT but no sticks (climbing, hovering, descending, indoors and outdoors), the ToF lost, a landing on a floor 0.5 m lower to 1 m higher with a jump of the barometer, an SBUS receiver that sends its presets |
| Position from the GNSS | same `make` (`gnss_pos_test`) | 871 | estimator, flight core, cascade law and control loop on a 6-DOF plant with a simulated receiver (**assumed**): wind, late, wrong, missing and inaccurate solutions, every `fsGpsLost`, compass wrong by 15° to 180° and a good one in hard flying, home, indoors, silent app ([results](../theory/control-loops.md)) |
| Return to home, largest distance | same `make` (`return_test`) | 861 | the same simulation: wind, every way to start and to cancel the return, position lost, headwind too strong, compass wrong on the way, height limit, `gfMaxDist` in three modes, every `gfAction` |
| Guided mode | same `make` (`guided_test`) | 441 | the module with a drone that follows late: ten squares, turns of more than half a turn, a wall, no sensor, a position that jumps; the flight core outdoors: speeds that hold, stop, turn and meet the circle; orders, refusals, ten ways to end it ([ADR 0033](../decisions/0033-guided-mode.md)) |
| Loading of the flow board | same `make` (`flow_load_test`) | 22 | the loader under ExtTask on a model of the STM32C011 and its ROM bootloader: supply cut and restart of the flight controller at every transaction, faults, another chip, arming half way ([ADR 0022](../decisions/0022-flow-board-update.md#validation)) |
| Flow bridge | `make test` in `01 - FLOW_FW` | 26 | register map against the FC driver, I²C target protocol, PMW3901 sequences |
| Frames vs app decoders | `frames.bin` and `power_frames.bin` from the FC host tests, decoded by the app (`src/protocol`) | every v2 frame | byte-for-byte layout of CAPS, FLIGHT, POWER, NAV, MOTORS, SYSTEM, EVENT, PARAM, CALIB (battery too), ACK, CHECKS |
| Python tools | `pytest` in `02 - Tools/01 - Python` | 80 | parity of the Python filters and parsers with MATLAB; flight-log decoder on a log written by the firmware code (`log_test` → `flightlog_sample.bin`), download client and sender of a firmware against an emulated drone |
| Programs in Python and C++ | `pytest` in `02 - Tools/01 - Python` (`test_acwing*.py`, `test_tcp_port.py`; on Windows without C++ and Ctrl+C) | 16 + 11 flights | the library against a drone that loses messages, refuses, is taken back or goes silent; then the real firmware in the simulator, in both languages: a square, a refusal, a stick moved, a simulator that stops, a program that corrects its speed, a Ctrl+C, commands that a program may not give ([ADR 0034](../decisions/0034-program-libraries.md)) |
| Control from the PC | `pytest` in `02 - Tools/01 - Python` (`test_phone.py`), `npm test` in the app (`src/pc`) | 9 + 20 | keys and messages the same in both languages, a wrong code, a changed or repeated message, who may command; the page with a PC that goes silent; a Python program that flies the simulated drone of the app through the real helper ([ADR 0035](../decisions/0035-control-from-the-pc.md)). The TCP plugin of the phone is only compiled |
| Programs through ROS 2 | `pixi run test` in `07_ROS2` | 6 flights | the same square and a Ctrl+C in Python and C++, `cmd_vel`, errors and the cancel of a move, through the bridge, on the simulator |
| Instructions of the flight loop | `python3 Tests/target/perf_fw.py` in `00 - FC_FW` | 2 budgets | the flight of `flight_loop_test` compiled for the Cortex-M7 and run in QEMU ([below](#instructions-of-the-flight-loop)) |
| STM32H743 | `make check` in `04 - FC_H7_FW` | about 111,000 | flight loop on a simulated IMU over SPI at 960 and 1920 Hz (attitude, unplugged sensor, bus errors, no INT1), flight core that cannot arm, no motor output in the image, pin table against the hardware pin map and ST's pin data, flash map against the linker script and MCUboot's rules, both boards built with the shared `App/`, bindings still missing, watchdog rule ([page](h7.md)) |
| STM32H743 motor outputs | same `make check` (`motors_test` at 960 and 1920 Hz, `dshot_tim_test`, `esc_uart_test`) | 589, 13 840, 18 | from the simulated IMU to eight simulated ESCs: ARM, KILL, motor test, faults, telemetry of the ESCs on five layouts; two IMUs, the first failing in four ways in a turn at 60°/s with the motors on, both lost, second missing or with the wrong scale; the timer, serial port and DMA registers on a model, with a fault at every µs of a frame ([DShot](dshot.md#tests)) |
| STM32H743 bootloader | same `make check` (`boot_test`, `check_boot_images.py`) | 41, 1,221 power cuts | the real MCUboot on the simulated flash of the chip, power cut at every erase and mark of an exchange, also twice; images of another key or board refused; the signed images of both boards ([ADR 0021](../decisions/0021-h7-bootloader.md#validation)). `./boot_test all`: many more cuts, over a minute |
| Firmware update | same `make check` (`fw_update_test`); from end to end in the emulator by hand, `Tests/renode/fw_update.resc` | 232 | the receiver with MCUboot's own check on the simulated flash: blocks lost, repeated and out of order, phone gone and back, abort in every phase, image of another key or board, cut or damaged, errors of the flash, power lost at 28 moments ([ADR 0024](../decisions/0024-firmware-transfer.md)) |
| Release | same `make check` (`check_release.py`) | 20 | a whole release with keys made for the test: signed with either key, refused with the development key or files built with other keys, stolen key withdrawn ([ADR 0025](../decisions/0025-release-keys.md)) |
| List of the releases | same `make check` (`check_release_list.py`) | – | invented releases: order, drafts left out, files checked |
| STM32H743 battery | same `make check` (`batt_test`) | 171 | voltages at the pins to battery state, on a model of the registers of ADC1 and ADC3: supply from 3.1 to 3.5 V, zeros, one ESC that stops, missing sensor, ADC dead ([Battery](battery.md#stm32h743)) |
| Flight end of the link | `make check` in `04 - FC_H7_FW` (`link_test`) | 886 | write of the phone → bridge → H7 → protocol task → flight core → answer: first frames, ARM refused, KILL with the protocol task blocked, bridge silent (reset, no arming, one event each), bridge that does not read, phone gone, bridge with an older firmware, empty, with the boot pin not connected; a whole firmware update over Bluetooth and over USB |
| Loading of the BLE bridge | same `make check` (`bridge_load_test`) | 3.7 million, almost all on the single bytes | a model of the STM32WB5MMG and its ROM bootloader: supply cut or flight controller restarted at 1467 moments of a loading, wrong bit, another chip, silence; the radio stack never touched ([ADR 0023](../decisions/0023-ble-bridge-update.md)) |
| BLE bridge | `make check` in `05 - BRIDGE_FW` | 8886 | the application of the bridge joined to the flight end of the link: BLE thread blocked for 1.6 s, wire stopped at every byte of an RC frame for up to 2 s (no old RC looks fresh, the KILL arrives), telemetry, STATUS; in the linked image, the interrupt vectors and the functions placed in front of the ST stack |
| STM32H743 barometer and compass | same `make check` (`sens_test`, `imu_test`) | 30, in the row above | both sensors on a simulated bus: missing, unplugged, restarted, bus held low, old samples; attitude and heading of the flight board from the directions in which its parts are soldered ([Barometer and compass](h7.md#barometer-and-compass)) |
| STM32H743 radio receiver, restart reasons | same `make check` (`rc_uart_test`, `restart_test`, `board_rev_test`) | 28, 15, 25 | port settings of the four protocols, ring, errors, an i-BUS frame up to the sticks; every fault and reset flag to the argument of EVENT 52; the eight codes of the revision pins |
| STM32H743 Qwiic ports | same `make check` (`qwiic_test`) | 47 453 | the drivers of `App/` on two simulated ports: every device on either port, cable pulled or moved, hung bus, supply lost for a moment, short circuit, broken power good, battery low ([Qwiic ports](h7.md#qwiic-ports)) |
| STM32H743 flight log on the microSD card | same `make check` (`log_card_test`) | 3.7 million, almost all on the single transfers | the LogTask, FatFs and the SD protocol on a simulated card: FAT32, FAT16, no format, full card, file in pieces; supply lost at the writes that make the file and at 60 writes of a flight, card pulled out, stuck or with one wrong read; the files of the user never change ([microSD card](logging.md#microsd-card-stm32h743)) |
| STM32H743 raw record of the IMUs | same `make check` (`raw_log_test`) | 189 | on a card in RAM: every read is found again, a card that stops for 250 ms loses none, a longer stop is counted, the ring over its end, loss of supply at 40 points, a file of the user, another card. It writes `raw_sample.bin` for the Python reader |
| STM32H743 USB | same `make check` (`imu_test`, `motors_test`); the driver in the emulator by hand, `Tests/renode/usb.resc` | in the rows above | telemetry to the PC only with the port open, 240 Hz without gaps; ARM and motor test refused with a PC connected; in the emulator, a simulated PC finds, configures and uses the device ([USB](h7.md#usb)) |
| STM32H743 configuration in flash | same `make check` (`journal_test`) | 36 934 | journal and `cfg_store.c` on a simulated flash with the rules of the chip: power loss at every write and erase, twice in a row, ECC errors, bad words ([ADR 0017](../decisions/0017-h7-flash-map-and-configuration-journal.md)) |
| ESC (AM32) | `./build.sh 2900 14` in `06 - ESC_FW` | – | it builds; each of the 48 settings is at the place of the AM32 source; an erased page is refused |

The C suites build with **AddressSanitizer and UBSan**, so an out-of-bounds
access or an undefined shift fails the test, not only a wrong value.

## FC host tests

```mermaid
flowchart LR
  T["test_main.c"] --> FC["fc_core"]
  T --> AT["app_task (HOST_TEST)"]
  AT --> FC
  AT --> P["params · cfg_store (RAM record)"]
  AT --> CAL["calib_mgr · checks"]
  T --> ALT["alt_est · alt_ctrl"]
  T --> DRV["vl53l1x · flow_bridge"]
  AT --> BLE["tlm_ble rings"] --> BIN[("frames.bin")]
  PL["vertical plant<br/>thrust → h, vz"] <--> FC
```

They cover:

- the ACK cache;
- TAKEOFF rules: no altitude sensor, not armed, no lift-off within 6 s, a
  second TAKEOFF;
- TAKEOFF → hold 1 m → LAND → auto-disarm, against a simple vertical plant.
  This checks the climb rate, the overshoot and the `autoDisarm` timing;
- the indoor model:
  - POS_HOLD at the target, and the slow landing below 1 m;
  - flow lost, and the ceiling;
  - no FLOW_LOST and no position hold below 80 mm, at take-off and landing;
- the app-link failsafe timings (short at 1 s, long at 3 s, then landing and
  disarm), with BLE silent, and the GAP disconnect;
- the altitude filter:
  - baro only;
  - baro + ToF with a baro drift;
  - re-anchoring on a step;
  - the "on the ground" reading;
  - the vertical acceleration at rest and tilted;
- the VL53L1X driver against a register model, and the flow-bridge decoder;
- the AppTask protocol:
  - the subscribe order CAPS → INIT → CHECKS, and the rates;
  - PARAM_SET repeated with the same seq, executed once;
  - PARAM_SAVE and a reload from flash;
  - ARM blocked by CHECKS;
  - TAKEOFF with the saved `takeoffAlt`;
  - KILL with EVENT 70 sent 3 times;
  - REQUEST, SET_NAME, a Flow board plugged in late, a flash error reported;
- the CHECKS flow item on the ground and in the air;
- HI/LO ring priority: an ACK right after a half-sent STATE frame, and HI
  frames accepted while LO is full.

## ExtTask end to end

`ext_test` runs `app/ext_sens.c` with a VL53L1X register model and, for the
flow, the **real bridge firmware logic** (`01 - FLOW_FW/Core/Src/bridge.c`).
The bridge sits behind a simulated I²C bus, reached through the FC
`flow_bridge` driver. The test covers:

- the probe at 0 s and 5 s, with nothing plugged;
- a board plugged in at 7 s and found at 10 s;
- ToF samples on data ready;
- flow frames every cycle, with motion only when new;
- status-only frames when the sensor is below its minimum height;
- a ToF lost after 50 errors and found again.

If the FC driver and the bridge firmware ever disagree on the register map or
the latch semantics, this test fails.

## Cross-check with the app

The FC host test writes every frame the AppTask sends to `frames.bin`. To
check the layouts against the app:

1. parse the stream with the app's `StreamParser`
   (`02 - Tools/02 - App/src/protocol/frame.ts`);
2. decode each frame with `decodeFrame()`;
3. re-encode it with the matching `encode*()`.

The bytes must be identical, and there must be no CRC error. Last result:
143 frames from `frames.bin` and 507 from `power_frames.bin` (POWER, battery
CALIB, CHECKS with the battery item), 0 CRC errors, 0 mismatches.

## Attitude IEKF cold start

`iekf_test` runs `est_pipeline.c` (calibration, multi-rate IEKF, stillness
detector, mag latency) with the configuration the firmware uses,
`app_est_config()`, on simulated sensors. After the static calibration it
calls `iekf_reset_attitude()` with an error of 30°, 90°, 150° and 179° about 6
axes, on a still and on a rotating drone, and prints a table: how many runs
converge below 5° for good within 10 s, the worst time, the lockouts and the
final error. It repeats the runs with the full innovation, with the production
$P_0$ and without the grace period. The table is in
[IEKF on the microcontroller](../theory/iekf-embedded.md#cold-start-and-re-initialisation).
It takes about 20 s with the sanitizers.

The C filter, the Python port (`acwing_tools.filters.embedded`) and the MATLAB
reference (`iekfCore*.m`) were checked to give the same state to 6 digits, with
the tangential innovation on and off and the NIS inflation on.

## Flight loop

`flight_loop_test` runs the loop of the ImuTask with the clock, the RTOS and the IMU simulated
(`floop_board.c`). The motion of the sensors is prescribed, so the test shows whether the code does the same thing, not
whether the drone flies. That motion does not answer the control, like a drone held in a hand, so the test drops the
answer of the crash detection.

`flight_loop_ref.txt` has one line per half second: the number of calls of each kind, a hash of their order, times and
integer arguments (compared exactly), and 52 values such as estimate, setpoint and motor values (small tolerance for the C
library). The simulated board has no GNSS, so the reference flight is an indoor flight.

When a change of the flight core, a filter or a parameter alters the flight on purpose, the test fails and the
reference must be written again. Say in the pull request why it changes:

```
./flight_loop_test --ref flight_loop_ref.txt
```

To prove that a change of the code alters nothing, compare the full record of the two builds, about 240 000 calls with every
float bit by bit: `./flight_loop_test --trace FILE` with each of them, then `cmp`.

## Simulated flights

`make -j` in `00 - FC_FW/Tests/sitl` closes the loop: the same code on a simulated board, but the sensors follow a simulated Mech B1 that
its motor values move. Twenty flights, each judged as a pilot would: where the drone is, how hard it lands, what it told the phone.

| Flight | Must |
|---|---|
| position hold for 19 s, landing | stay within 15 cm and 3°, touch the floor below 0.6 m/s |
| forward, then stop | go north, stop, keep the height |
| wind of 4.5 m/s | come back to its point |
| phone silent for 0.4 s, phone lost | go on; land and say why |
| ToF lost, battery critical | land and say why |
| optical flow lost | keep height and attitude |
| program: a square of 1 m, up, a full turn | close within 15 cm, every order reported |
| program: 2 m in the wind | arrive within 15 cm |
| program: a speed, then silence; a circle | flies it, stops after half a second and stays there |
| program: the pilot moves a stick; phone, flow, battery lost | end the guided mode, and do what the failure asks |
| one motor stopped | stop the others |
| KILL | motors off at once |
| no ToF before the take-off | refuse to arm |

The same code is a program to fly by hand, to use with the PC tools or with ROS 2, and to break something in flight:
[README](https://github.com/ACwing-UAV/ACwing_FW/blob/main/00%20-%20FC_FW/Tests/sitl/README.md). The numbers of the drone are calculated or
assumed, so the limits are wide: these flights show a loop that does not close or a failsafe that does not act, not the tuning.

They found their first defect at once: the position hold oscillated and grew, because the attitude filter trusted the accelerometer
[in flight](../theory/iekf-embedded.md#in-flight) as on the ground.

## Instructions of the flight loop

`python3 Tests/target/perf_fw.py` (in `00 - FC_FW`, needs `qemu-system-arm`) compiles the sources of `flight_loop_test`
for the Cortex-M7 at -O2 and runs its flight of 43 s in the emulator. It prints the instructions of
`est_process` (filters, control, motor outputs) and of `fc_service` (flight core), and fails above a budget about 10 %
over the present values. `--profile 30` lists the functions that cost most.

| Millions of instructions per second of flight | `est_process` | `fc_service` |
|---|---|---|
| today | 2.53 | 0.54 |
| budget | 2.8 | 0.60 |

The emulator counts instructions, not cycles: flash wait states and the time of the interrupts are not in these numbers.
They compare two builds. The load of the CPU is `cpu` in the SYSTEM frame, on the board.

## Flight log across languages

`log_test` writes one downloaded log, produced by the firmware's own store,
queues and LogTask, to `log_sample.bin`. The same file is
`02 - Tools/01 - Python/tests/data/flightlog_sample.bin`: the Python decoder
test and the MATLAB decoder (`acwingLogDecode`, checked with Octave) read it
and must find the same records. `motor_sample.bin` → `motorlog_sample.bin` is the same for the records of the motors, `temp_sample.bin` → `templog_sample.bin` for the temperatures, and `log_test`
fails when the copy is not what the firmware writes. When the format changes, regenerate the file
with `make` and copy it.

## On the board

The tests above do not replace the board. The acceptance tests of
`HANDOVER_FW.md` §16 (with the app), the hand test of TAKEOFF/LAND
([Flight core](flight-core.md#testing-on-the-bench)) and the first checks of
the Flow board ([ACwing Flow bridge](flow-bridge.md#on-the-first-board)) are
still to be run.
