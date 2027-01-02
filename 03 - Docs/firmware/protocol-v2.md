# ACwing Pilot protocol v2

The **ACwing Pilot** app (`02 - Tools/02 - App/`) talks to the drone with
protocol v2. The contract is
[`HANDOVER_FW.md`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/02%20-%20Tools/02%20-%20App/HANDOVER_FW.md),
and the app simulator `src/sim/simDrone.ts` is the reference for behaviour.

Protocol v2 only **adds** frames `0x05…0x0F` and commands `≥ 0x10` on the GATT
service of [BLE telemetry](ble.md). The phase-2 frames, the legacy commands
and the PC tools are unchanged; the PC tools ignore the new frame types.

The code is in `App/app/`: `app_task.c` (start, one step, streams, link in control), `app_cmd.c` (dispatcher),
`app_frames.c`, `app_tx.c` (ACK, events), `app_param.c`, `app_cal.c`, `app_image.c` (flash); their shared state is in
`app_int.h`. Then in
`App/telemetry/` (`proto_v2`, `app_link`, `ack_cache`, `tlm_ble`) and in the
[flight core](flight-core.md).

## Frames sent by the drone

| Type | Frame | When | Source |
|---|---|---|---|
| `0x05` | CAPS | on subscribe, on REQUEST, every 5 s, when a sensor appears | AppTask |
| `0x06` | FLIGHT | 10 Hz (STREAM_RATES 1–20) | flight-core snapshot |
| `0x07` | POWER | 5 Hz (STREAM_RATES 1–10), on REQUEST; only on boards that measure the battery | BattTask snapshot, see [Battery](battery.md) |
| `0x08` | NAV | 5 Hz, also on indoor models (baro, ToF, flow quality; `fix = 0xFF`) | estimator snapshot |
| `0x09` | MOTORS | 5 Hz | flight-core snapshot |
| `0x0A` | SYSTEM | 2 Hz | estimator snapshot (loop rate, jitter, CPU, vibration, attitude uncertainty, magnetic interference) |
| `0x0B` | EVENT | on event; ERROR and CRITICAL sent 3 times, 100 ms apart | flight core, AppTask |
| `0x0C` | PARAM | answer to PARAM_GET/SET/LIST/SAVE/DEFAULTS, lists paced to the TX ring | AppTask |
| `0x0D` | CALIB | 10 Hz while a calibration is active, and on every state change | calib_mgr |
| `0x0E` | ACK | one per command with a sequence number | AppTask |
| `0x0F` | CHECKS | 2 Hz disarmed, 0.5 Hz armed, on REQUEST | checks |

The payload layouts are packed C structs in `telemetry/proto_v2.h`, checked by
`_Static_assert`. The host test checks them byte for byte against the app's own
encoders and decoders (see [Testing](testing.md)).

## Connection: subscribe order

```mermaid
sequenceDiagram
  participant App as ACwing Pilot
  participant M0 as BLE bridge
  participant BLE as tlm_ble (rings)
  participant AT as AppTask
  participant TT as TelemetryTask
  App->>M0: connect, MTU exchange, subscribe (CCCD)
  M0->>BLE: state STREAMING → subscribe flag, LO ring closed
  AT->>BLE: take_subscribe(): reset ACK cache
  AT->>BLE: HI: CAPS
  AT->>BLE: HI: INIT (copy of the estimator INIT frame)
  AT->>BLE: HI: CHECKS
  AT->>BLE: open_streams(): LO ring accepts frames
  TT->>BLE: LO: STATE (decimated), STATUS
  AT->>BLE: HI: FLIGHT 10 Hz, NAV, MOTORS, SYSTEM, CHECKS, CAPS…
  BLE-->>App: notifications, HI first, frame boundaries kept
```

The app always learns what the drone can do (CAPS) and the filter
configuration (INIT) before the first periodic frame.

## Commands and ACKs

Commands are `[op][seq][payload]`, at most 20 bytes, written without
response on the CMD characteristic. RC (`0x11`) and HEARTBEAT (`0x10`) have no
ACK, and their second byte is the [time of the app](flight-core.md#time-of-the-app); every other command gets **exactly one** ACK.

```mermaid
sequenceDiagram
  participant App
  participant L as app_link (BLE thread)
  participant AT as AppTask
  participant C as ACK cache
  participant FC as flight core (ImuTask)
  App->>L: ARM [0x12][seq 7][A5 5A]
  L->>L: time stamp (app-link timer)
  L->>AT: command queue (SPSC)
  AT->>C: begin(0x12, 7) → NEW
  AT->>FC: core command queue (SPSC)
  FC->>FC: exec: arming rules (§7.1 of the handover)
  FC-->>AT: result OK, EVENT ARMED
  AT->>C: finish(0x12, 7, OK)
  AT-->>App: ACK {0x12, 7, OK}, EVENT 1
  Note over App: no ACK within 600 ms?<br/>re-send, same seq (twice at most)
  App->>L: ARM [0x12][seq 7] (repeat)
  L->>AT: command queue
  AT->>C: begin(0x12, 7) → DONE
  AT-->>App: cached ACK, ARM not executed again
```

- **ACK cache** (`ack_cache.c`, 32 entries, the handover asks ≥ 16). A repeat
  of a command still running (PENDING) is ignored, since its ACK is on the
  way. A repeat of a finished one gets the cached ACK again. A repeated ARM,
  TAKEOFF or MOTOR_TEST can never run twice.
- **Core commands** (ARM, DISARM, TAKEOFF, LAND, RTH, HOLD, KILL, SET_MODE,
  MOTOR_TEST) go to the flight core and are executed in the ImuTask. While
  one is pending, the AppTask takes no new command (at most one control cycle,
  4 ms).
- **Local commands** (parameters, calibrations, requests, name) run in the
  AppTask. Any of them stops a running motor test first, as the handover asks.
- Unknown opcode → `UNSUPPORTED`; a payload that is too short or has a bad
  magic → `INVALID`.

## BLE rings and priorities

Two rings of 2 KB feed the TX thread (`telemetry/tlm_ble.c`). The thread
drains **HI** first and switches ring only at a frame boundary, so a frame is
never interleaved with another. Each frame type may be queued only up to a fill
level, so that the important frames always find room:

| Frame types | Ring | Admitted up to |
|---|---|---|
| ACK, EVENT, CAPS | HI | 100 % |
| CALIB, PARAM, INIT, STATUS | HI / LO | 85 % |
| FLIGHT, CHECKS | HI | 70 % |
| POWER, NAV | HI | 55 % |
| STATE | LO | 50 % |
| MOTORS, SYSTEM | HI | 45 % |

Parameter lists are paced: the AppTask sends the next PARAM only while more
than 256 bytes are free in the HI ring, so a list never pushes out an ACK.

## What is implemented, and what is reported as missing

| Area | Implemented | Reported honestly as missing (as §15 of the handover asks) |
|---|---|---|
| Frames | CAPS (sensor bits detected at run time, cells), FLIGHT 10 Hz, POWER 5 Hz, NAV 5 Hz (also indoor: baro, ToF, flow quality; with the GPS board fix, satellites, pDOP, position, velocity from the M10, ADR 0014), MOTORS 5 Hz, SYSTEM 2 Hz (with the flash log %), CHECKS 2 Hz (0.5 Hz armed), CALIB, EVENT (ERROR and CRITICAL sent 3 times, 100 ms apart), PARAM, ACK | POWER only where the battery is measured (ACwing FC; not on the bench by default): elsewhere `REQUEST(POWER)` returns `UNSUPPORTED` |
| Commands | ACK cache of 32 entries: a repeat gets the cached ACK and is not executed again. ARM, DISARM, KILL, SET_MODE, TAKEOFF, LAND, HOLD, PARAM_*, CAL_*, MOTOR_TEST (behind `MOTORS_ENABLE`), STREAM_RATES, REQUEST, SET_NAME | RTH → `NO_GPS` / `NO_HOME` without a position or a home (flown from firmware 0.49.0). MOTOR_REVERSE → `REJECTED/FIXED_DIRECTION` (not done in software: two of the three wires are swapped), MOTOR_REMAP → `UNSUPPORTED` |
| Parameters | the full ids.ts table; saved as one record of the flash journal (ADR 0017); save allowed only when disarmed | – |
| Calibrations | ACCEL (6 positions), LEVEL, GYRO, COMPASS (ellipsoid fit, 36-sector coverage), BATTERY (voltage and current scales), each with one backup per type (CAL_RESTORE) | FLOW_TOF → `UNSUPPORTED` while the board is present. STICKS, MOTORS → `SENSOR_MISSING`; BATTERY too without CAPS CURRENT |
| Failsafes | app link (RC stale 0.25 s, short 1 s, long 3 s with EVENT 20, link back 0.5 s, ground disarm 3 s), geofence ceiling (gfMaxAlt, gfCeiling with ToF), flow lost in POS_HOLD, no RC with the link up (0.5 s: HOLD, `fsHoverTime`: LAND), ToF lost indoors (LAND), battery (LOW / CRITICAL → LAND / EMERGENCY → locked LAND, events 30/31/32/22) | GNSS lost (`fsGpsLost`) from firmware 0.48.0; distance geofence and return to home from 0.49.0, LAND without a position |

## Parameters and flash

- The table is the same as `ids.ts` (`App/app/params.c`): ids, defaults,
  ranges and the sensor each parameter needs. Parameters whose sensor is
  missing are not listed. PARAM_SET checks the range and the battery
  thresholds' order (warn > crit > emergency), and changes RAM only (flag
  *dirty*).
- PARAM_SAVE, CAL_SAVE, CAL_RESTORE and SET_NAME write one **flash image**
  (`App/app/cfg_store.c`): parameters, name, calibrations, one backup per
  calibration type, and the charge of the last flight (for the BATTERY
  calibration, written at disarm). The parameters are stored **by id**, so a
  new parameter needs no conversion while there is a free slot (128 slots).
  The image has a version (5): an image of another version is not read. The
  versions 1 to 4 belonged to earlier prototypes and are gone from the code
  (firmware 0.50.3); the next change of the layout must raise the version and
  convert the images of version 5. All of these commands are refused while armed.
- The name keeps 15 bytes, cut between two characters (UTF-8).
- On the board the image goes to the configuration journal in bank 2 ([ADR 0017](../decisions/0017-h7-flash-map-and-configuration-journal.md)).

## Calibrations

`App/control/calib_mgr.c` runs in the AppTask. The ImuTask sends raw samples
(calibration removed) only while a calibration needs them, and takes the
result when it is DONE.

| Type | Procedure | Result |
|---|---|---|
| ACCEL | six positions in any order, 2 s still window each | per-axis offset and scale (FAILED outside 0.9–1.1 or offset > 0.25 g) |
| LEVEL | 5 s average of roll and pitch, the board still | trim = − measured (CAL_SET_REF ≤ 5°) |
| GYRO | 5 s still window; movement restarts it, more than 3 restarts → FAILED | bias |
| COMPASS | 36-sector coverage in 3 rings, 6-parameter axis-aligned ellipsoid fit | hard iron + per-axis scale, quality and interference, for each compass; one movement for both |

ACCEL and COMPASS restart the attitude estimator, because the gravity and
field references change; GYRO moves the IEKF bias by the same amount. BATTERY
(multimeter voltage, then the charge put back by the charger) is described in
[Battery](battery.md#battery-calibration-106). FLOW_TOF is `UNSUPPORTED` for
now; STICKS and MOTORS are `SENSOR_MISSING`.

## USB: a ground link

The USB CDC port carries the protocol too, but never flies the drone
([ADR 0009](../decisions/0009-usb-ground-link.md), contract in
`HANDOVER_FW.md` §5.2):

```mermaid
flowchart LR
  PC["PC program<br/>(Web Serial, Python, MATLAB)"] -- "CMD frames" --> LT["LogTask<br/>USB RX"]
  LT -- "LOG_*, SET_TIME" --> LT
  LT -- "other commands<br/>(SPSC queue)" --> AT["AppTask"]
  AT -- "PARAM_*, CAL_*, REQUEST,<br/>STREAM_RATES, SET_NAME" --> OK["executed"]
  AT -- "ARM, KILL, RC, TAKEOFF, ..." --> NO["REJECTED / NOT_OVER_USB"]
  AT -- "telemetry, events, ACKs" --> R1["APP ring"]
  LT -- "log answers" --> R0["LOG ring"]
  TT["TelemetryTask"] -- "STATE, INIT, STATUS" --> R2["TLM ring"]
  R0 & R1 & R2 --> EP["USB IN endpoint<br/>(whole frames)"]
```

- **Allowed:** parameters, calibrations, REQUEST, STREAM_RATES, SET_NAME, the
  log commands and SET_TIME. Every flight command is answered
  `REJECTED / NOT_OVER_USB` (18) and USB never feeds the app-link failsafe.
- **No arming with a computer attached:** while a USB host has the device
  configured, the flight core refuses ARM, LAUNCH, TAKEOFF and MOTOR_TEST from any
  link with `REJECTED / USB_CONNECTED` (17), and CHECKS item 12 "USB" is in
  FAIL. A charger does not enumerate and does not block. DISARM, LAND and KILL
  always work.
- **The first link opened has control** of the configuration. BLE is open
  while subscribed and a command arrived in the last 3 s (the app's 5 Hz
  heartbeat; FW 0.16.8: Windows can keep the radio link of a closed app
  open); USB while a program holds the port (DTR) or sent a
  command in the last 3 s. Configuration changes from the other link are
  refused with `REJECTED / OTHER_LINK` (19); reads, requests and CAL_ABORT
  are allowed from both, telemetry and events go to both, ACKs only to the
  link of the command (separate ACK-cache entries). Control passes when the
  owner closes; a calibration started over USB is aborted when USB closes.
- **PC telemetry:** with a program on the port the TelemetryTask also sends
  STATE, INIT and STATUS (`APP_USB_TLM`), as on the UART: on the ACwing FC
  there is no ST-LINK virtual COM port.
- **The app over the cable** (Chrome or Edge on a computer): telemetry,
  settings, calibrations, logs. No cockpit, no arming, no motor test and **no
  KILL button**, because the drone would refuse it. If the drone is armed the
  app says that the cable cannot stop it.

## Firmware extensions

Additions that the handover does not list yet. The app knows the parameters
and the events; the log download over USB and the rest of the app work are
described in
[`HANDOVER_APP.md`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/02%20-%20Tools/02%20-%20App/HANDOVER_APP.md).

| Kind | Id | Meaning |
|---|---|---|
| EVENT | 8 TAKEOFF_ABORTED (WARN) | no lift-off within 6 s: back on the ground, motors at idle |
| EVENT | 48 FLIGHT_RECORD (INFO) | at every disarm: longest silence, gaps, reason of the last landing ([layout](flight-core.md#record-of-the-flight)) |
| EVENT | 49 BRIDGE_RESET (ERROR) | the Bluetooth module of the drone did not answer and was reset; arg = resets since the start ([bridge](flight-core.md#bluetooth-bridge)) |
| EVENT | 52 FC_RESTARTED (ERROR) | the previous run ended with a fault, a watchdog reset or armed: arg = reason << 24 \| address ([faults](architecture.md#safety-isolation)) |
| EVENT | 53 NO_STICKS (ERROR) | HEARTBEAT without RC in the air: hover, then landing ([rule](flight-core.md#no-sticks-with-the-link-up)) |
| EVENT | 54 TOF_LOST (ERROR) | indoors, no ToF reading for 2 s: landing ([rule](flight-core.md#tof-lost-indoors)) |
| EVENT | 55 ESC_LOST (CRITICAL) | X8, octo X: one ESC stopped, landing at once on the other; arg 0 = A, 1 = B ([rule](control.md#loss-of-one-esc)) |
| EVENT | 56 COMPASS (WARN, ERROR, INFO) | in flight the heading changed compass; arg 1 = the other one, 2 = none, gyro alone, 3 = back ([rule](sensors.md#two-compasses)) |
| EVENT | 57 MOTOR_STOPPED (CRITICAL) | armed, this motor does not turn although it is asked to, or its ESC alone no longer answers; arg = motor. On the ground the drone disarms (0.41.0) ([rule](dshot.md#a-motor-that-does-not-turn)) |
| EVENT | 58 MOTOR_OUT (CRITICAL) | 6 or 8 motors: flying on without this motor; arg = motor, + 256 heading not controlled, + 512 landing at once; motor 0 = turns too fast, landing ([rule](control.md#loss-of-one-motor)) |
| EVENT | 2 DISARMED, cause 10 | a motor does not turn, on the ground (0.41.0) |
| EVENT | 59 IMU_SPARE (CRITICAL, WARN, ERROR, INFO) | second IMU; arg 1 = flying on it, 2 = it does not measure, 3 = the two disagree, 4 = good again (0.43.0) ([rule](sensors.md#two-imus)) |
| CHECKS | item 2, value | 0 = good or one IMU, 1 = the second does not measure (WARN), 2 = the two disagree (FAIL), 4 = the first stopped in flight, restart needed (FAIL) |
| CHECKS | item 3, bits 8 and 9 of the value | 0x100 = the two compasses do not agree, 0x200 = the one in use does not measure |
| EVENT | 33 BATTERY_MONITOR_LOST (ERROR) | the BattTask stopped: battery unknown, ARM refused |
| PARAM | 23 battCapacity (mAh, 0 = unknown) | coulomb counting and POWER.remain |
| PARAM | 24 battCells (0 = detect) | forces the cell count; 0 = no arming (0.30.0) |
| PARAM | 110 frame, 82 motorMax | [frame profile](control.md#frame-profile) and highest motor command (0.30.0). A SET of `frame` is answered with the PARAM of the frame and of the values it wrote |
| PARAM | 111 motorLayout, 112–119 motorOut1…8 | [motor layout](control.md#motor-layout) and output of each motor (0.30.0), read at start-up |
| PARAM | 120 motorPoles | magnets of the rotor, for the rpm of MOTORS (0.40.0); listed with CAPS ESC_TLM |
| CAPS | bit 7 ESC_TLM | from the first answer of an ESC: MOTORS has speed and temperature (0.40.0, STM32H743) |
| CAPS | `frame` 3 Y6, 4 X8 | the layout in use; `nMotors` follows it |
| Command | 0x60 FW_INFO, 0x61 FW_BEGIN, 0x62 FW_DATA, 0x63 FW_APPLY, 0x64 FW_ABORT | firmware update, both links (0.46.0, STM32H743 with the bootloader; otherwise `UNSUPPORTED`). [ADR 0024](../decisions/0024-firmware-transfer.md) |
| Frame | 0x12 FW, 39 bytes | phase, error, flags (bit 0 confirmed), progress, block u8; room u16; next, size, max, board u32; hash of the image that arrives and of the one that runs, 8 bytes each. Never sent unless asked for |
| PARAM | 121 rcKillSw | [KILL switch of the radio](rc.md#kill-switch) (0.50.0) |
| PARAM | 122 rawLog (0 off, 1 armed, 2 always) | [raw record of the IMUs](logging.md#raw-record-of-the-imus), listed with CAPS FLASH_LOG (0.52.0) |
| PARAM | 123 baroTempCo, Pa/°C | [drift of the barometer](sensors.md#drift-of-the-barometer-with-temperature), listed with CAPS BARO (0.54.0) |
| Command | 0x1C FIND, seconds u8 (0 = stop, 120 at most) | [siren of the motors](dshot.md#tones-on-the-ground) on the ground, Bluetooth only (0.56.0) |
| Command | 0x1D STAND, 0xA5 0x5A, axis u8 (0 roll, 1 pitch) | [one axis on the tuning stand](../decisions/0030-attitude-autotune.md#the-mode-for-the-stand), Bluetooth only; `auto` 8, EVENT 15–18, DISARMED cause 11 (0.57.0) |
| Command | 0x1E GUIDED, on u8, radius u8 (m, 0 = 5); 0x1F MOVE, 11 bytes | [guided mode](../decisions/0033-guided-mode.md), Bluetooth only; `auto` 9, EVENT 62 and 63 (0.59.0) |
| Command | 0x28 VELOCITY, 8 bytes: forward, left, up cm/s, turn 0.1°/s | a speed in the guided mode, for 0.5 s (0.60.0) |
| PARAM | 124 motorTones (0 off, 1 on) | warnings played by the motors on the ground (0.56.0) |
| ACK reason | 30 RADIO_KILL | ARM, LAUNCH, MOTOR_TEST: that switch is on |
| ACK reason | 31 WRONG_BOARD | ARM, LAUNCH, TAKEOFF, MOTOR_TEST: [firmware for another revision of the board](h7.md#revision-of-the-board) (0.55.0) |
| ACK reason | 32 STICKS | GUIDED: a stick is not at the centre, or the app sends none (0.59.0) |
| ACK reason | 28 FW_UPDATE | an update is running: only its commands, KILL, DISARM and the reads |
| ACK reason | 29 FW_UNCONFIRMED | FW_BEGIN: the running firmware is still on trial |
| ACK reason | 27 MOTOR_LAYOUT | layout or outputs not possible on this board, or changed and not restarted |
| ACK reason | 26 NO_FRAME | no frame profile, or the number of cells not set or wrong |
| PARAM | 70 logMode (0 off, 1 armed, 2 always) | flight log, listed with CAPS FLASH_LOG |
| ACK reason | 17 USB_CONNECTED, 18 NOT_OVER_USB, 19 OTHER_LINK | see [USB: a ground link](#usb-a-ground-link) |
| CHECKS | 12 USB | FAIL while a USB host is connected: no ARM |
| Command | 0x43 SET_TIME | wall clock for the flight log, any state, BLE and USB (firmware 0.6). See [Flight log and USB](logging.md#wall-clock) |
| Command | 0x50 LOG_LIST, 0x51 LOG_READ, 0x52 LOG_ERASE | USB: every log; BLE: LIST and READ of the last flight only, ERASE unsupported. See [Flight log and USB](logging.md#over-bluetooth-the-last-flight) |
