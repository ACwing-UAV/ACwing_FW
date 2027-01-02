# ACwing Pilot ↔ flight controller: firmware handover

**For:** the agent/developer who owns the flight-controller firmware (`00 - FC_FW/`).
**From:** the ACwing Pilot app (`02 - Tools/02 - App/`).
**Protocol version:** 2 (`PROTO_VERSION = 2`, sent in CAPS).

This document is the complete contract between the drone and the app: what the
firmware must send, what it receives, the rules behind every command, and which
data feeds which screen of the app. Everything here is already implemented on
the app side and exercised against a simulator.

> **Executable reference.** Where this text and the code disagree, the code
> wins and this file must be fixed:
>
> | File | What it is |
> |---|---|
> | `src/protocol/ids.ts` | every number: frame types, opcodes, enums, bit masks, parameter table |
> | `src/protocol/messages.ts` | byte layout of every frame (`encodeX` = what the firmware must write) |
> | `src/protocol/commands.ts` | byte layout of every command (`Cmd.x` = what the firmware receives) |
> | `src/protocol/frame.ts` | framing, CRC16, stream parser |
> | `src/sim/simDrone.ts` | **behavioural reference**: a drone that answers every command the way the firmware should (arming rules, failsafes, calibration state machines, CHECKS) |
> | `src/link/drone.ts` | how the app sends, retries and times out |
>
> `npm test` runs the protocol and simulator tests (`src/**/*.test.ts`).

---

## Contents

1. [Scope and principles](#1-scope-and-principles)
2. [Transport (BLE)](#2-transport-ble)
3. [Framing and frame catalogue](#3-framing-and-frame-catalogue)
4. [Frame layouts, drone → app](#4-frame-layouts-drone--app)
5. [Commands, app → drone](#5-commands-app--drone)
6. [Link supervision, input arbitration, failsafes](#6-link-supervision-input-arbitration-failsafes)
7. [Arming and automatic flight](#7-arming-and-automatic-flight)
8. [Parameters](#8-parameters)
9. [Pre-flight checks (CHECKS)](#9-pre-flight-checks-checks)
10. [Calibrations](#10-calibrations)
11. [Events](#11-events)
12. [Data per app section](#12-data-per-app-section)
13. [Indoor and outdoor models](#13-indoor-and-outdoor-models)
14. [Bandwidth budget](#14-bandwidth-budget)
15. [Suggested firmware structure and phases](#15-suggested-firmware-structure-and-phases)
16. [Acceptance tests](#16-acceptance-tests)
17. [Out of scope and open points](#17-out-of-scope-and-open-points)

---

## 1. Scope and principles

- **One link, no server.** The app talks to the drone directly over Bluetooth
  LE, on PC, Mac, tablets, Android and iOS. There is no backend.
- **Backward compatible.** The phase-2 GATT service, the frame format and the
  frames `0x01 STATE`, `0x02 INIT`, `0x03 STATUS`, `0x04 REPLAY` and the
  legacy commands `0x01`/`0x02` stay exactly as they are. Protocol v2 only
  **adds** frame types `0x05…0x0F` and command opcodes `≥ 0x10`. The PC tools
  (MATLAB/Python) keep working and simply ignore the new frame types.
- **The drone is the authority.** The app never assumes a command worked: it
  waits for the ACK and then for the telemetry that shows the new state. Every
  safety rule (arming, failsafe, geofence, limits) is enforced by the firmware;
  the app only mirrors them in the UI.
- **The drone describes itself.** The app adapts to what CAPS says
  (indoor/outdoor, sensors fitted, motors, cells). Nothing in the app is
  hard-wired to a model.
- **Settings live on the drone.** Parameters and calibrations are stored in the
  drone's flash; the app only stores its own preferences (language, units,
  stick feel, voice).
- **Coordinates and units.** World NWU, body FLU, quaternion body→world
  `[w x y z]` (unchanged). On the wire: little-endian, packed, integers in
  fixed-point units given per field (cm, cdeg, mV…). `0xFF` / `0xFFFF` /
  `-128` mark "not available" where stated.

## 2. Transport (BLE)

Unchanged from phase 2 (`App/bsp/ble_tlm_svc.c`, `App/telemetry/tlm_ble.c`):

| Item | Value |
|---|---|
| Service | `7E4A0001-2C6B-4F8E-9A5D-3B1C0E1D2F30` |
| TLM characteristic | `7E4A0002-…`, **notify**; continuous byte stream of frames, split at any MTU |
| CMD characteristic | `7E4A0003-…`, **write and write-without-response**, **≤ 20 bytes** |
| Advertised name | must start with **`ACw`** (the app's device picker filters on `ACw`, `IEKF`, `STM32WB`). Keep `ACwFC` or use `ACw-<short id>` |
| Connection params | keep the phase-2 request (15–30 ms, 4 s supervision) |
| MTU | the app works with any MTU (≥ 23). Frames may span notifications |

Required changes on this layer:

1. **CMD handling must leave the BLE callback.** Today
   `tlm_ble_on_command()` handles the two legacy commands inline. Keep that
   for `0x01`/`0x02`, and for every other opcode copy the bytes (≤ 20) into a
   small queue (≥ 8 entries) consumed by the control/application task.
   RC at 25 Hz plus bursts of commands must never block the BLE stack.
2. **On notification enable (CCCD)** send, in this order: `CAPS`, `INIT`
   (as today), then `CHECKS`, then start the periodic streams.
3. **TX priority** when the TX pool is short: `ACK` > `EVENT` > `CALIB` >
   `PARAM` > `FLIGHT` > `CHECKS` > `POWER` > `NAV` > `MOTORS` > `SYSTEM` >
   `STATUS` > `STATE`. Dropping STATE is fine; dropping an ACK costs a 600 ms
   retry; dropping an EVENT may hide a warning.
4. **USB/UART** carry the same frames (the PC tools ignore unknown types).
   From firmware 0.6.0 the USB port is a **ground link** (§5.2): telemetry,
   parameters, calibrations and log, never flight commands.

## 3. Framing and frame catalogue

Unchanged frame: `A5 5A | TYPE u8 | LEN u8 | PAYLOAD[LEN] | CRC16 (LSB, MSB)`,
CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no xor-out) over
`TYPE, LEN, PAYLOAD`. Reference: `frame.ts → crc16()`, `encodeFrame()`.

| Type | Name | Payload | Rate / trigger | Status |
|---|---|---|---|---|
| `0x01` | STATE | 71 B | 240 Hz / decimation (`[0x02,N]`) | existing |
| `0x02` | INIT | 137 B | on subscribe, on `[0x01]` | existing |
| `0x03` | STATUS | 62 B | 10 Hz | existing |
| `0x04` | REPLAY | – | USB only | existing, ignored by the app |
| `0x05` | **CAPS** | 39 B | on subscribe, on REQUEST, every 5 s | new |
| `0x06` | **FLIGHT** | 25 B | 10 Hz (STREAM_RATES 1–20) | new |
| `0x07` | **POWER** | 13 B | 5 Hz (1–10) | new |
| `0x08` | **NAV** | 31 B | 5 Hz (1–10) | new |
| `0x09` | **MOTORS** | 1 + 4·n B | 5 Hz (1–10) | new |
| `0x0A` | **SYSTEM** | 31 B | 2 Hz (1–5) | new |
| `0x0B` | **EVENT** | 8 + text (≤ 40) B | on event; level ≥ ERROR repeated ×3, 100 ms apart | new |
| `0x0C` | **PARAM** | 11 B | answer to PARAM_GET/SET/LIST/SAVE/DEFAULTS | new |
| `0x0D` | **CALIB** | 6 + data B | 10 Hz while a calibration is active + on every state change | new |
| `0x0E` | **ACK** | 4 B | answer to every command with a sequence number | new |
| `0x0F` | **CHECKS** | 2 + 4·n B | 2 Hz disarmed, 0.5 Hz armed, on REQUEST | new |
| `0x10` | **LOG_ENTRY** | 15 B | answer to LOG_LIST, one per log (§5.1) | firmware 0.5.0 |
| `0x11` | **LOG_DATA** | 6 + n B (n ≤ 240) | answer to LOG_READ (§5.1) | firmware 0.5.0 |
| `0x12` | **FW** | 39 B | firmware update: phase, bytes received, room (`proto_v2.h`; `decodeFw()` in `messages.ts`) | firmware 0.46.0 |
| `0x20` | **CMD** | 2 + args | **app → drone over USB only**: the bytes a BLE CMD write carries (§5.1) | firmware 0.5.0 |

The app reads STATE for the attitude (HUD, telemetry) and STATUS for the BLE
diagnostics (`bleDrop`, `bleMtu`); it ignores INIT content.

## 4. Frame layouts, drone → app

All little-endian, packed. `off` = byte offset in the payload.

### 0x05 CAPS (39 B)

| off | type | field | notes |
|---|---|---|---|
| 0 | u8 | proto | `2` |
| 1 | u8×3 | fw major, minor, patch | shown in Settings › Drone & firmware |
| 4 | u8 | hwRev | one ASCII letter: `'A'` ACwing FC rev A, `'N'` NUCLEO-H753ZI. From 0.55 the flight board reads it from three pins, so it is the letter of the board, not the one the firmware was built for |
| 5 | u8 | model | `0` INDOOR, `1` OUTDOOR |
| 6 | u16 | sensors | bit mask, see below |
| 8 | u8 | nMotors | 4, 6 or 8 |
| 9 | u8 | frame | `0` QUAD_X, `1` HEXA_X, `2` OCTO_X, `3` Y6, `4` X8 (firmware 0.30.0) |
| 10 | u8 | cells | detected series cells, `0` = not known yet |
| 11 | char[16] | name | UTF-8, zero padded; user name (SET_NAME), default `ACwing #1` |
| 27 | char[12] | serial | ASCII, zero padded |

`sensors` bits: `0` IMU, `1` BARO, `2` MAG_FC, `3` MAG_GPS, `4` GNSS, `5` FLOW,
`6` TOF, `7` ESC_TLM (RPM/temperature), `8` CURRENT, `9` ELRS (from firmware 0.7.0: **any RC receiver**
that has sent valid frames, whatever its protocol, see parameter 100), `10` LEDS,
`11` FLASH_LOG. **Set a bit only if the part is detected at boot**, not if it
is merely supported: the app hides every feature whose sensor bit is 0.

### 0x06 FLIGHT (25 B)

| off | type | field | unit / notes |
|---|---|---|---|
| 0 | u8 | arm | `0` disarmed, `1` armed |
| 1 | u8 | mode | `0` ACRO, `1` ANGLE, `2` ALT_HOLD, `3` POS_HOLD |
| 2 | u8 | auto | `0` none, `1` TAKEOFF, `2` LAND, `3` RTH, `4` HOLD (pause), `5` FAILSAFE, `6` LAUNCH (firmware 0.11), `7` FLIP (firmware 0.13), `8` STAND (firmware 0.57), `9` GUIDED (firmware 0.59) |
| 3 | u8 | failsafe | bits: `0` APP_LINK, `1` RADIO, `2` BATTERY, `3` GEOFENCE, `4` GPS, `5` FLOW |
| 4 | u16 | flags | bits: `0` IN_AIR, `1` LANDED, `2` HOME_SET, `3` GEOFENCE_ON, `4` BEGINNER, `5` ARM_BLOCKED (checks not ready and `armRequireChecks`=1) |
| 6 | u8 | input | who commands the sticks: `0` none, `1` APP, `2` ELRS |
| 7 | u16 | flightTime | s since takeoff (kept after landing until the next arm) |
| 9 | i32 | altRel | cm above takeoff point, + up |
| 13 | i16 | vz | cm/s, + up |
| 15 | u16 | groundSpeed | cm/s |
| 17 | u16 | heading | cdeg 0…35999, 0 = north, clockwise (compass heading). Indoors, from ARM to DISARM, from the gyro alone: it drifts (firmware 0.21.0) |
| 19 | u16 | homeDist | m, `0xFFFF` = n/a (no home, or no good position now) |
| 21 | u16 | homeBearing | cdeg, direction **from the drone to home**, clockwise from north |
| 23 | u16 | rthEta | s, `0xFFFF` = n/a |

### 0x07 POWER (13 B)

| off | type | field | unit / notes |
|---|---|---|---|
| 0 | u16 | vbat | mV, whole pack |
| 2 | i16 | current | cA (0.01 A); 0 if no current sensor |
| 4 | u16 | used | mAh since power-on |
| 6 | u8 | cells | detected cells |
| 7 | u16 | cellAvg | mV |
| 9 | u8 | pct | 0…100, firmware estimate (voltage under load + used mAh) |
| 10 | u16 | remain | s of flight left, `0xFFFF` = n/a |
| 12 | u8 | warn | `0` OK, `1` LOW (< battWarn), `2` CRITICAL (< battCrit), `3` EMERGENCY (< battEmerg) |

Firmware 0.5.0 behaviour, which the app follows: POWER is sent only by boards
that measure the battery (otherwise never, and `REQUEST(POWER)` is
`UNSUPPORTED`: the app works without POWER). `cellAvg` is the sagged voltage
the failsafes use. `warn` is **latched**: up after 2 s below a threshold, down
only when disarmed — the app shows `warn`, it does not recompute a level.
`pct` is corrected by coulomb counting once `battCapacity` is set; `remain` is
`0xFFFF` unless armed with a current sensor and a capacity (the app then links
to the capacity setting). `cells` may be 0 until the pack is detected.

### 0x08 NAV (31 B)

Fields of absent sensors carry their n/a value; **send NAV also on indoor
models** (ToF, flow, baro).

| off | type | field | unit / notes |
|---|---|---|---|
| 0 | u8 | fix | `0` none, `2` 2D, `3` 3D, **`0xFF` = no GNSS hardware** |
| 1 | u8 | sats | |
| 2 | u16 | hdop | ×100. From firmware 0.15 the **pDOP** of NAV-PVT (the receiver gives no hDOP; pDOP ≥ hDOP) |
| 4 | i32 | lat | 1e-7 deg |
| 8 | i32 | lon | 1e-7 deg |
| 12 | i32 | altMsl | cm |
| 16 | i16×3 | vel N, E, D | cm/s |
| 22 | u16 | tof | mm, `0xFFFF` = n/a or out of range |
| 24 | u8 | flowQ | 0…100, `0xFF` = n/a |
| 25 | u32 | baro | Pa |
| 29 | u16 | wind | cm/s estimate, `0xFFFF` = n/a |

### 0x09 MOTORS (1 + 4·n B)

`n u8`, then for each motor (M1…Mn, Betaflight numbering, see §10.7). From firmware 0.7.0 `out` is the PWM duty
the mixer applies while armed (0 when disarmed, the test output during MOTOR_TEST):
`rpm u16` (`0xFFFF` = n/a), `temp i8` °C of the ESC (`-128` = n/a), both from the telemetry of the ESCs (firmware 0.40.0),
`out u8` commanded output 0…100 %.

### 0x0A SYSTEM (31 B; 23 B before firmware 0.14)

| off | type | field | unit / notes |
|---|---|---|---|
| 0 | u8 | lq | RC receiver link quality % (any protocol, see CHECKS item 6), `0xFF` = no receiver seen; 0 = link lost |
| 1 | i8 | rssi | dBm (ELRS) |
| 2 | i8 | snr | dB (ELRS) |
| 3 | u16 | pktRate | Hz (ELRS) |
| 5 | u16 | txPower | mW (ELRS telemetry) |
| 7 | u8 | cpu | %, all tasks and interrupts over 1 s (firmware 0.32.0; before, the estimator and the control only) |
| 8 | u16 | loopHz | measured control loop rate |
| 10 | u16 | jitter | µs |
| 12 | u8 | log | flash log used % |
| 13 | i16 | imuTemp | c°C, of the first IMU (firmware 0.54; before, and without an answer: the barometer) |
| 15 | u16 | vibration | mg RMS |
| 17 | u16 | accClip | count since arm |
| 19 | u16 | attUnc | cdeg, 1σ attitude uncertainty from the estimator |
| 21 | u8 | estFlags | bit0 EKF ok, bit1 acc update gated, bit2 mag update gated, bit3 magnetic interference |
| 22 | u8 | magInterf | % |
| 23 | u16 | heapMinFree | bytes, lowest free RTOS heap since boot; `0xFFFF` n/a — firmware 0.14 |
| 25 | u16 | stackMinFree | bytes, smallest stack margin of any task since boot; `0xFFFF` n/a |
| 27 | char[4] | stackMinTask | that task's name, first 4 characters, NUL padded |

The memory fields are appended: a decoder reads them only when the frame is longer than 23 bytes. The firmware lists
the tasks once and measures one stack per SYSTEM frame (no scheduler suspension), so a margin settles after one
round of all the tasks (about 8 s at 2 Hz).

### 0x0B EVENT (8 + len B)

`level u8` (`0` INFO, `1` WARN, `2` ERROR, `3` CRITICAL), `code u16` (§11),
`arg i32` (code-specific), `len u8`, `text[len]` (ASCII, ≤ 40, English
fallback shown only for codes the app does not know). Events of level ≥ ERROR
are sent 3 times 100 ms apart; the app de-duplicates (same code + arg within
600 ms).

### 0x0C PARAM (11 B)

`id u16`, `value f32`, `flags u8` (bit0 = differs from flash, bit1 =
read-only), `index u16` (position in the table), `count u16` (table size).

### 0x0D CALIB (6 + data B)

Header: `type u8` (§10), `state u8` (`0` IDLE, `1` RUNNING, `2` WAITING_USER,
`3` DONE, `4` FAILED, `5` SAVED), `step u8` (1-based, see each type),
`progress u8` 0…100, `quality u8` 0…100 (`0xFF` n/a), `reason u8` (Reason, when
FAILED). Data per type:

| type | data (off from 6) | size |
|---|---|---|
| 1 ACCEL | `doneMask u8` (bit = position), `current u8` (0…5), `stillPct u8` (0…100 of the 2 s still window), `offset i16×3` mg, `scale u16×3` ×1e4, `fitErr u16` %×100 | 17 |
| 2 LEVEL | `roll i16` cdeg, `pitch i16` cdeg (measured), `remaining u16` ms, `trimRoll i16` cdeg, `trimPitch i16` cdeg | 10 |
| 3 GYRO | `remaining u16` ms, `bias i16×3` m°/s, `noise u16` m°/s RMS, `temp i16` c°C | 12 |
| 4 COMPASS | `coverage u8×5` (36 bits, bit i = byte i>>3, bit i&7), `interfFc u8` %, `interfGps u8` % (`0xFF` n/a), `qualityFc u8`, `qualityGps u8` (`0xFF` until DONE / n/a) | 9 |
| 5 FLOW_TOF | `tof u16` mm (raw), `height u16` mm (corrected), `flowQ u8`, `match u8` % (gyro vs flow), `axesDone u8` (bit0 roll, bit1 pitch), `scaleX u16` ×1e4, `scaleY u16` ×1e4, `tofOffset i16` mm | 13 |
| 6 BATTERY | `vbat u16` mV (as measured with the current scale), `scaleV u16` ×10, `scaleI u16` ×1e4, `usedMah u16` (last flight) | 8 |
| 7 MOTORS | `motor u8` (spinning motor, 0 none), `spinning u8` 0/1, `revMask u8` (bit m-1 = reversed), `okMask u8` (bit m-1 = tested) | 4 |
| 8 STICKS | `centre u16×4`, `min u16×4`, `max u16×4` (µs, order throttle, yaw, pitch, roll), `auxPos u8×4` (AUX1…4: `0` unused, `2` two-position, `3` three-position) | 28 |

### 0x0E ACK (4 B)

`op u8`, `seq u8`, `result u8`, `reason u8`.

`result`: `0` OK, `1` REJECTED (valid but not allowed now, see `reason`),
`2` BUSY, `3` INVALID (malformed, bad magic, out of range), `4` UNSUPPORTED
(unknown opcode or feature not built), `5` IN_PROGRESS (accepted, still
running; optional).

`reason`: `0` NONE, `1` NOT_LANDED, `2` CHECKS_FAILING, `3` THROTTLE_NOT_LOW,
`4` NO_GPS, `5` BATTERY_LOW, `6` NO_HOME, `7` RADIO_OVERRIDE, `8` ARMED,
`9` PROPS_CONFIRM_MISSING, `10` NOT_ARMED, `11` CALIBRATING, `12`
NOT_CALIBRATING, `13` NOT_STILL, `14` OUT_OF_RANGE, `15` UNKNOWN_PARAM,
`16` SENSOR_MISSING, `17` USB_CONNECTED (ARM, LAUNCH, TAKEOFF, MOTOR_TEST while a
USB host is connected), `18` NOT_OVER_USB (a flight command received over
USB), `19` OTHER_LINK (a configuration change from the link that does not
have control) — 17…19 from firmware 0.6.0, §5.2; `20` THRUST_LOW (not enough
thrust-to-weight at the present cell voltage for the manoeuvre, firmware 0.11); `21` MOTORS_DISABLED (MOTOR_TEST or
the motors calibration on a firmware built without motor outputs, `MOTORS_ENABLE` 0; firmware 0.16.2, before it
`SENSOR_MISSING`); `22` FIXED_DIRECTION (MOTOR_REVERSE, which this firmware does not do: the
wires of that motor must be swapped; firmware 0.16.4); `23` INDOOR (ACRO, LAUNCH or FLIP while the indoor rules
apply) and `24` NO_TOF (ARM indoors without a ToF that answers), firmware 0.18.0, `flightArea` in §8; `25` NO_BRIDGE (ARM, LAUNCH, TAKEOFF,
MOTOR_TEST while the Bluetooth module does not answer), firmware 0.25.0, only on boards with a separate module; `26` NO_FRAME (ARM, LAUNCH: no frame profile chosen, `battCells` 0, or more than
4.5 V per cell) and `27` MOTOR_LAYOUT (ARM, LAUNCH, MOTOR_TEST, PARAM_SET: motor layout or outputs not possible on this board, or changed and
not restarted, firmware 0.30.0; or an ESC stopped in the last flight, 0.33.0), `30` RADIO_KILL (0.50.0, §6), `31` WRONG_BOARD (ARM, LAUNCH, TAKEOFF, MOTOR_TEST: firmware built for another revision of the board, 0.55.0), `32` STICKS (GUIDED: a stick out of the centre, or no RC, 0.59.0), `frame` and `motorLayout` in §8. The app translates each reason into the user's language
("Not done: throttle is not at minimum").

### 0x0F CHECKS (2 + 4·n B)

`ready u8` (1 = arming allowed as far as checks go), `n u8`, then n ×
`id u8`, `state u8` (`0` OK, `1` WARN, `2` FAIL, `3` N/A), `value i16`.
Item meaning in §9.

## 5. Commands, app → drone

Format: `[op u8][seq u8][payload…]`, **≤ 20 bytes**. Legacy `0x01` (send
INIT) and `0x02 N` (STATE decimation) keep their phase-2 format without seq.

**Sequence and ACK rules**

- The ACK cache is **per link** (BLE and USB keep separate entries) and is
  forgotten only for the link that starts a new session (BLE subscribe, USB
  port opened): a new session restarts its sequence numbers, the other link's
  retries are still answered from its cache (firmware 0.6.1).
- Every command with a seq is answered by exactly one ACK `{op, seq, result,
  reason}`, **except RC (0x11) and HEARTBEAT (0x10)**: no ACK, and
  that byte is the time of the app (§6, "Time of the app"); 0 = no time, as the apps before firmware 0.26.0 send.
- The app re-sends a command without ACK after **600 ms**, **twice at most**,
  with the **same seq**. The firmware must keep a cache of the last ≥ 16
  `(op, seq) → ACK` pairs and, on a repeat, **re-send the cached ACK without
  executing again** (a repeated ARM, TAKEOFF or MOTOR_TEST must not happen
  twice). Reference: `SimDrone.command()`.
- **KILL** is the exception: every 40 ms, same seq, until its ACK or a FLIGHT
  frame with DISARMED, for 5 s at most. After a reconnection it is the first
  write, possibly before the app subscribes to TLM, with a new seq. An ACK that
  is not OK makes the app take a new seq.
- Send the ACK **after** validating, before or while starting the action. The
  result of a long action is visible in FLIGHT/CALIB, not in the ACK.
- Unknown opcode → `UNSUPPORTED`. Payload too short / bad magic → `INVALID`.

| op | name | payload after seq | ACK / rules |
|---|---|---|---|
| `0x10` | HEARTBEAT | – (time of the app in the seq byte) | no ACK; refreshes app-link timer (5 Hz when the cockpit is closed) |
| `0x11` | RC | `thr i16, yaw i16, pitch i16, roll i16` (−1000…1000), `buttons u8` (time of the app in the seq byte) | no ACK; 25 Hz while the cockpit is open; refreshes app-link timer. thr −1000 = stick bottom; yaw + = right; pitch + = forward; roll + = right |
| `0x12` | ARM | `A5 5A` | §7.1 |
| `0x13` | DISARM | – | only on the ground (`NOT_LANDED`) |
| `0x14` | TAKEOFF | `alt u16` cm (0 = param `takeoffAlt`) | §7.2 |
| `0x15` | LAND | – | `NOT_ARMED` if not armed or not in air |
| `0x16` | RTH | – | `NO_GPS` without GNSS, `NO_HOME`, `NOT_ARMED` |
| `0x17` | HOLD | – | in air: auto = HOLD (pause); on ground: no-op OK. Indoors, during a LAND of the app or of the link failsafe → `REJECTED/NONE`, RTH too (firmware 0.20.0, §6) |
| `0x18` | KILL | `4B 49 4C 4C` ("KILL") | **always executed**, any state, in flight too; motors off at once, disarm, EVENT 70 CRITICAL |
| `0x19` | SET_MODE | `mode u8` | `INVALID` > 3; POS_HOLD without GNSS and FLOW → `SENSOR_MISSING`; ACRO with `beginner`=1 → `REJECTED/NONE`; ACRO indoors → `INDOOR` |
| `0x1B` | FLIP | `axis u8` | autonomous flip (§7.8, firmware 0.13): `0` roll right, `1` roll left, `2` pitch forward, `3` pitch back; `INVALID` > 3; `INDOOR` indoors; `NOT_ARMED` not in the air; `REJECTED/NONE` in ACRO, beginner, during an automatic action or a failsafe, or with the link not fresh; `SENSOR_MISSING` without altitude; `THRUST_LOW` below `flipMinTw` now; `OUT_OF_RANGE` below `flipMinH` or < 0.6 m to the ceiling; `NOT_STILL` tilted > 10°, rotating, moving; `BATTERY_LOW`; refused over USB |
| `0x1A` | LAUNCH | `0xA5 0x5A` | hand launch (§7.7, firmware 0.11): `INDOOR` indoors; the ARM checks, then `SENSOR_MISSING` without an altitude estimate, `THRUST_LOW` below T/W 1.5 now (1.7 with `launchDrop`) or without a battery reading, `REJECTED/NONE` with `beginner`=1 or from the radio; refused over USB |
| `0x1C` | FIND | `seconds u8` | the motors play a siren on the ground (firmware 0.56.0), 0 = stop; `INVALID/OUT_OF_RANGE` > 120; `ARMED`, `CALIBRATING`, `RADIO_KILL`, `FW_UPDATE`, `USB_CONNECTED`, `MOTORS_DISABLED`, `NO_BRIDGE`, `CHECKS_FAILING` (ESCs not ready). ARM and KILL end it. The drone ends it by itself, also if the link is lost. Not over USB |
| `0x1D` | STAND | `0xA5 0x5A`, `axis u8` | one axis on the tuning stand (ADR 0030, firmware 0.57.0): `0` roll, `1` pitch; `INVALID` without the two bytes or > 1. **It arms and the motors start at once.** The ARM checks, then `OUT_OF_RANGE` tilted > 10°, `NOT_STILL`, `CHECKS_FAILING` without attitude or while the last result is calculated, `REJECTED/NONE` with another control law; refused over USB. 14 s in all, then it disarms by itself. Any stick out of the centre, LAND, HOLD, RTH, TAKEOFF and SET_MODE end it (LAND and HOLD answer OK, the others `REJECTED/NONE`). IN_AIR stays 0. Page `#/stand` of the app |
| `0x1E` | GUIDED | `on u8`, `radius u8` | guided mode (ADR 0033, firmware 0.59.0). `1`: the pilot lets a program fly, at most `radius` m from here (`0` = 5). In the air, sticks at the centre and RC arriving. Refused: `NOT_ARMED`, `RADIO_OVERRIDE`, `BATTERY_LOW` from critical, `SENSOR_MISSING` without a position, `STICKS`, `NONE` during another automatic action or without a motor. The mode becomes POS_HOLD, `auto` 9. `0`: hover. Keep sending RC with the sticks at the centre: a stick moved by 30 % takes the drone back |
| `0x1F` | MOVE | `id u8`, `forward i16`, `left i16`, `up i16` cm, `turn i16` 0.1°, `speed u16` cm/s | one order, only in guided mode. `id` 1–255, a new one each time; the same again is answered, not flown again. `turn` + to the left, ±720°. `speed` 0 = 50, at least 10. `BUSY` while one runs, `OUT_OF_RANGE` outside the radius, under 0.4 m or over the height limit − 0.2 m. The end is EVENT 62, or 63 when it is cut short |
| `0x28` | VELOCITY | `forward i16`, `left i16`, `up i16` cm/s, `turn i16` 0.1°/s | a speed, only in guided mode (firmware 0.60.0). It holds for 0.5 s: send it again every 100 ms, or the drone stops, still in the mode. Four zeros stop it at once. `forward` is the nose, `turn` + to the left. Cut to the speeds of the pilot; the drone stops at the radius and at the two heights of MOVE instead of refusing. `BUSY` while a MOVE runs, and MOVE answers `BUSY` until the drone has stopped. Pushing for 6 s without moving: EVENT 63, reason 5 |
| `0x20` | PARAM_GET | `id u16` | answer PARAM frame; `INVALID/UNKNOWN_PARAM` |
| `0x21` | PARAM_SET | `id u16, value f32` | `INVALID/OUT_OF_RANGE` outside min…max; RAM only (flag dirty), answer PARAM |
| `0x22` | PARAM_SAVE | – | write all params to flash, EVENT 60, then PARAM for every id (dirty cleared). Allowed armed? **No** → `REJECTED/ARMED` recommended (flash write stalls) — the app only saves from Settings |
| `0x23` | PARAM_DEFAULTS | – | `REJECTED/ARMED` if armed; RAM ← defaults (dirty until SAVE), PARAM for every id |
| `0x24` | PARAM_LIST | – | PARAM for every id (index/count filled), paced to the TX pool |
| `0x30` | CAL_START | `type u8, option u8` | §10 |
| `0x31` | CAL_CAPTURE | – | §10 (step-specific "next / capture now / skip") |
| `0x32` | CAL_ABORT | – | discard results, state IDLE, previous values kept. `NOT_CALIBRATING` if none |
| `0x33` | CAL_SAVE | – | only in DONE (MOTORS: in any running state); write to flash, CALIB state SAVED once, EVENT 50 (arg = type), then IDLE |
| `0x34` | CAL_RESTORE | `type u8` | restore the previous saved set of that type (keep one backup per type); `REJECTED/ARMED` if armed |
| `0x35` | CAL_SET_REF | `type u8, index u8, value f32` | reference values typed by the user, §10.5 and §10.6 |
| `0x36` | MOTOR_TEST | `motor u8 (1…n), pct u8 (≤ 20), ms u16 (≤ 3000), 0x50` | `PROPS_CONFIRM_MISSING` without `0x50`; `ARMED`; `INVALID/OUT_OF_RANGE`; `UNSUPPORTED/MOTORS_DISABLED` on a firmware without motor outputs. App sends pct 8, 2000 ms |
| `0x37` | MOTOR_REVERSE | `motor u8` | ESC motors: toggle direction (DShot spin-direction command / ESC setting), store with CAL_SAVE. This firmware does not send that command: `REJECTED/FIXED_DIRECTION`, `revMask` stays 0 (firmware 0.16.4; `UNSUPPORTED` before) |
| `0x38` | MOTOR_REMAP | `map u8×n` (n ≤ 8; map[i] = output for motor i+1) | `ARMED`. Not supported: use the parameters 112–119 |
| `0x40` | STREAM_RATES | `flight, power, nav, motors, system` u8 Hz | clamp to the ranges in §3; 0 = keep current. **Lasts one session**: the defaults of §3 again at every new subscription (and when the USB port opens with no app subscribed) — firmware 0.6.1. Reserved: the app uses the defaults today |
| `0x41` | REQUEST | `frameType u8` | send that frame once now (CAPS, CHECKS, INIT, FLIGHT, POWER, NAV, MOTORS, SYSTEM); others `UNSUPPORTED` |
| `0x42` | SET_NAME | `name char[16]` (zero padded UTF-8) | store in flash, re-send CAPS |
| `0x43` | SET_TIME | `unix_s u32` (UTC), `ms u16` (0…999), `tzMin i16` (−840…840, minutes east of UTC) | the wall clock for the flight log (§5.1), any state. `INVALID/OUT_OF_RANGE` before 2024-01-01. The app sends it at every connection — firmware 0.6.0; older firmware answers `UNSUPPORTED` |
| `0x50` | LOG_LIST | – | §5.1: LOG_ENTRY × n, **then** ACK |
| `0x51` | LOG_READ | `id u16, offset u32, length u32` (0 = to the end) | §5.1: LOG_DATA …, **then** ACK |
| `0x52` | LOG_ERASE | `57 49 50 45` ("WIPE") | §5.1: USB only; ACK `IN_PROGRESS`, then ACK `OK` |

### 5.1 Flight log (firmware 0.5.0)

Implemented by the firmware (`App/app/log_task.c`, `App/log/log_format.h`) and
used by the app's Flight logs screen. Reference client and decoder:
`src/log/client.ts`, `src/log/format.ts` (ports of
`02 - Tools/01 - Python/acwing_tools/flightlog.py`); reference drone:
`src/sim/simDrone.ts` (`logCommand`) and `src/sim/simUsbTransport.ts`.

| Path | Who | What |
|---|---|---|
| BLE (CMD characteristic, raw `op, seq, args`) | every platform | **last flight only**: LOG_LIST lists the newest log, LOG_READ of another id → `REJECTED/OUT_OF_RANGE`, LOG_ERASE → `UNSUPPORTED`, LOG_LIST refused while armed |
| USB CDC (VID/PID `0483:5740`, any baud rate), commands in **CMD frames `0x20`** | web app on PC/Mac (Web Serial), Android Chrome | every log, erase. The other commands: §5.2 (USB is a ground link) |

`LOG_ENTRY` (15 B): `id u16, index u8, count u8, flags u8 (bit0 truncated,
bit1 being written), sectors u16, t0 u32 (ms after power-on), bytes u32`.
`LOG_DATA`: `id u16, offset u32, data[≤ 240]`.

**Wall clock (firmware 0.6.0).** The drone has no battery-backed clock: the
app sends `SET_TIME` (0x43) at every connection, over BLE or USB. The drone
writes an `LR_TIME` record (type `0x02`: `t_ms u32` uptime, `unix_s u32`,
`ms u16`, `tz_min i16`) right after `LR_INFO` of every log opened afterwards,
and into the log being recorded when the command arrives. A decoder adds
`unix − t_ms` to any record time to get UTC (`DecodedLog.wallclock` in
`format.ts`). Logs written before the first `SET_TIME` since power-on have no
`LR_TIME`. SET_TIME does not pause the recording (the log commands do, 5 s).

Rules both sides rely on:

- **The ACK comes after the data**: it means "complete". The app reads in
  chunks (32 KB over BLE, 256 KB over USB), checks that offsets are
  contiguous and the byte count matches, and re-reads only a failed chunk.
- 2 s without a log frame while a command is pending → the app retries with a
  new seq. LOG_ERASE: after `IN_PROGRESS` the app waits up to 300 s.
- A repeated `(op, seq)` while a read runs is ignored (ACK cache pending); after
  the end it gets the cached ACK.
- Refusals: `REJECTED/ARMED` (READ/ERASE armed, LIST over BLE armed, armed
  during a READ), `REJECTED/SENSOR_MISSING` (no log flash), `INVALID/OUT_OF_RANGE`
  (unknown id or offset past the end), `BUSY` (a READ is running).
- BLE: log frames use up to 60 % of the high-priority ring; the app lowers the
  STATE rate to 1 Hz during a download (`[0x02, 240]`) and restores it after.
- The first log command closes the log being written; recording pauses for
  5 s after the last log command.

What the app sends right after connecting: `REQUEST CAPS`, `REQUEST CHECKS`,
`PARAM_LIST`, `[0x02 N]` (STATE decimation from the user's telemetry rate:
N = 240 / {5, 10, 20, 50} Hz), then HEARTBEAT at 5 Hz (or RC at 25 Hz).

### 5.2 USB link: a ground link (firmware 0.6.0)

The USB CDC port carries the same frames as BLE, in both directions (commands
in CMD frames `0x20`), but it **never flies the drone** (ADR 0009):

| Over USB | Commands | Answer |
|---|---|---|
| allowed | PARAM_GET/SET/SAVE/DEFAULTS/LIST, CAL_START/CAPTURE/ABORT/SAVE/RESTORE/SET_REF, STREAM_RATES, REQUEST, SET_NAME, LOG_*, SET_TIME, HEARTBEAT | as over BLE |
| refused | ARM, DISARM, KILL, RC, TAKEOFF, LAND, RTH, HOLD, SET_MODE, MOTOR_TEST, MOTOR_REVERSE/REMAP | `REJECTED / NOT_OVER_USB` (18) |
| refused | legacy `0x01`, `0x02` | `UNSUPPORTED` |

- **Link open.** The USB link is open while a program holds the port (DTR set)
  or sent a command in the last 3 s (send HEARTBEAT at 1 Hz if your serial
  API does not set DTR). When it opens the drone sends CAPS, INIT and CHECKS,
  then the same periodic frames as over BLE (FLIGHT, POWER, NAV, MOTORS,
  SYSTEM, CHECKS, CAPS) and every EVENT. ACKs go only to the link of the
  command. A program on the port also gets the PC telemetry (STATE, INIT,
  STATUS): skip frame types you do not know.
- **No arming with a computer attached.** While a USB host has the device
  configured, ARM, LAUNCH (firmware 0.20.1), TAKEOFF and MOTOR_TEST are refused with
  `REJECTED / USB_CONNECTED` (17) from any link, and CHECKS item 12 is FAIL.
  The app shows "unplug the USB cable" as a pre-flight blocker. Plugged in
  while armed: nothing is cut, DISARM, LAND and KILL still work.
- **First link, control.** With the app on BLE and a program on USB, the link
  opened **first** has control of the configuration. From the other link
  PARAM_SET/SAVE/DEFAULTS, CAL_START/CAPTURE/SAVE/RESTORE/SET_REF,
  STREAM_RATES and SET_NAME are refused with `REJECTED / OTHER_LINK` (19);
  reads, REQUEST and CAL_ABORT are allowed. Control passes when the owner
  closes (BLE unsubscribed, disconnected or silent for 3 s, since FW 0.16.8:
  the app must keep its 5 Hz HEARTBEAT going; USB closed). A calibration
  started over USB is aborted when the USB link closes.

## 6. Link supervision, input arbitration, failsafes

**App link.** The app link is alive while RC or HEARTBEAT (or any command)
arrives. Silence measured on the drone:

| silence | in air | on ground |
|---|---|---|
| > 1 s | `failsafe |= APP_LINK`; action **fsAppShort** (`0` hover/HOLD, `1` land) | nothing (armed on ground: disarm after 3 s) |
| > **fsHoverTime** (5 s; fixed 3 s before firmware 0.22.0) | action **fsAppLong** (`1` land, `2` RTH; RTH without GNSS or home → land); EVENT 20 ERROR | – |
| link back (< 0.5 s) | clear APP_LINK; if the short action was HOLD and the long one never triggered, give control back. If the long action triggered, **keep it** until the pilot changes mode/cancels | – |

**A failsafe hover is temporary** (firmware 0.22.0): it always ends with a landing or an RTH, `fsHoverTime` after the last
frame. `fsRadio` = 0 too: hover, then land. `fsAppLong` = 0 (hover without end) no longer exists: `INVALID`, and a saved 0
becomes the default. A LAND that runs is not replaced by any failsafe action. A HOLD ordered by a connected pilot has no limit.

**No sticks, link up** (firmware 0.28.0): in the air with the app in control and no automatic action, no RC for 0.5 s while
HEARTBEAT arrives → HOLD, EVENT 53; RC again → control back; still none `fsHoverTime` after the last → LAND. An app that
stops its sticks on purpose sends one neutral RC frame first.

**Indoors** (`flightArea`, firmware 0.20.0): > 1 s in the air → LAND, whatever fsAppShort and fsAppLong say; EVENT 20
at 3 s as above. This LAND, and one ordered by the app, goes on when the link is back: only SET_MODE, TAKEOFF (on the
floor) or KILL end it. HOLD and RTH → `REJECTED/NONE`; RC does nothing, also after the touchdown. Outdoors the table
applies. Since 0.20.0 every new loss of the link has its long action again, also when the one before was never ended
with SET_MODE.

The app shows its own "link lost" banner after 1.5 s without any frame; the
drone acts on its own timers above.

> **Requirement: the app-link watchdog must not depend on the BLE stack.**
> The failsafe has to trigger even when the cause of the silence is on the
> drone (BLE stack, CPU2 or radio stalled, TX/RX queue blocked, task
> starved), not only when the phone goes away.
>
> - The BLE path only **records** the arrival: the CMD write callback (or the
>   task that drains the CMD queue) stores `t_last_app = now` from a
>   monotonic hardware tick (e.g. the 1 kHz timebase or a free-running
>   timer), together with the RC values. Nothing else happens in the BLE
>   context.
> - The **check** runs in the control/flight-manager loop (≥ 50 Hz, the loop
>   that also runs the attitude controller), which computes
>   `silence = now − t_last_app` and applies the 1 s / 3 s actions. It never
>   waits on BLE: no blocking calls, no mutex shared with the BLE thread
>   (a single 32-bit timestamp written atomically is enough; RC values via a
>   double buffer or sequence counter).
> - **No other source refreshes the timer**: BLE connection events, CCCD
>   writes, notifications sent, link-layer keep-alives do not count. Only
>   frames received on CMD (RC, HEARTBEAT or any command) do.
> - **Disconnection** (GAP disconnect event) is not required to start the
>   count: the timer runs regardless. A disconnect may only make the
>   failsafe start *earlier*, never later.
> - If the BLE stack reports a fatal error or CPU2 stops answering, treat it
>   as silence (do not reset the timer), and keep the hardware watchdog
>   (IWDG) fed only by the control loop, so that a hung control task resets
>   the MCU rather than flying on stale commands.
> - **Time of the app** (firmware 0.26.0, `App/telemetry/app_time.c`; reference in the app: `src/link/appClock.ts`,
>   `src/sim/appTime.ts`). RC and HEARTBEAT carry, in the byte that is the seq of the other commands,
>   `floor(t / 10 ms) mod 255 + 1`: 1…255, never 0. `t` never goes back. The firmware compares the time between two
>   frames with the time between their arrivals, and so knows how late a frame is with respect to the fastest one of
>   this connection. The delay is taken off the arrival time: the silence counts the true age of the sticks. A frame
>   more than **250 ms** late is dropped and restarts no timer. In flight a jump of the app's clock is never
>   forgiven; with the drone disarmed the firmware learns the clock again after 3 s.
> - Stale RC: when `silence > 0.25 s`, stop using the last RC values for
>   attitude/thrust setpoints (hold the last mode's neutral: level attitude,
>   hold altitude where available) before the 1 s failsafe proper. In ACRO /
>   ANGLE the neutral collective is the last one **in the air** and **idle on
>   the ground**: a throttle left up (cockpit closed, then slide-to-arm, §7.1)
>   must never lift the drone off (firmware 0.6.1).
>
> Test: with the drone in flight state on the bench (props off), stall the
> BLE thread on purpose (debug flag that blocks its loop) and check that the
> 1 s and 3 s actions, the APP_LINK bit and EVENT 20 still happen on time.

**Input arbitration.** `input` in FLIGHT says who flies:

1. **ELRS radio** has absolute priority whenever the receiver is linked and its
   arm switch or sticks are active. Then RC from the app is ignored, app ARM →
   `REJECTED/RADIO_OVERRIDE`, and EVENT 43 WARN is sent once. The app switches
   to a telemetry-only cockpit.
2. **App** (RC frames) otherwise.
3. **None**: no input → in air, failsafe as above.

Firmware 0.7.0 (`control/input_arb.c`, `control/radio_fs.c`), for **any** RC receiver (parameter 100), the
"ELRS" input above meaning the radio:

- **Taking control:** the receiver link is up and the pilot uses the radio: arm switch AUX1 above 1700 µs, a
  roll/pitch/yaw stick beyond 15 %, or the throttle above the bottom. EVENT 43 once. A radio lying at rest (switch
  off, sticks centred, throttle down) never takes control from the app.
- **Keeping it:** while armed, the radio keeps control, also with its link lost. Disarmed, control goes back to
  the app after 1 s with the radio idle, or at once when its link is lost.
- **While the radio has control:** the app RC is ignored, app ARM → `REJECTED/RADIO_OVERRIDE`, the app-link
  failsafe does not act (FLIGHT.input = 2). LAND, RTH, HOLD and KILL from the app still work.
- **Radio failsafe:** no valid radio frame for 1 s in the air → `fsRadio` (RTH without GNSS + home = land),
  FLIGHT.failsafe bit 1, EVENT 21 ERROR once; RC values older than 0.25 s are already replaced by the neutral
  sticks. A frame with the SBUS failsafe flag, or with CRSF LQ 0, carries presets of the receiver: it is not used, not even for
  the 0.25 s before the sticks are stale (firmware 0.28.0). Link back (< 0.5 s): a HOLD gives control back, LAND/RTH are kept until the pilot changes mode. Armed on
  the ground with the link lost for 3 s → disarm.

**Radio switches** — firmware 0.8.0 (`control/rc_switches.c`). Edges, never levels; tracked whenever the radio link
is valid, acting only while the radio has control. The commands run through the same checks as the app ones but
send no ACK: a refusal is **EVENT 9 WARN RADIO_REFUSED**, arg = `op << 8 | reason`.

| Switch | Edge | Action |
|---|---|---|
| AUX1 (arm) | off → on (> 1700 µs) | ARM, only if the switch was seen off before: a switch left on at power-up never arms |
| AUX1 | on → off, on the ground | DISARM |
| AUX1 | on → off, in the air | KILL with `rcArmSwKill` = 1 (default, as Betaflight); with 0 a DISARM, refused (NOT_LANDED) |
| AUX2 (modes) | position change, or the radio taking control | SET_MODE from `rcModeMap`: 1 = low ANGLE / mid ALT_HOLD / high POS_HOLD, 2 = ACRO / ANGLE / ALT_HOLD; **0 = off (default)** |

**KILL switch** (`rcKillSw`, firmware 0.50.0): 1 = AUX3, 2 = AUX4, 0 = off (default). To high (> 1700 µs) for 3 frames in a row = KILL,
**whoever flies**, as long as the link is valid. Moved during a link loss, it acts when the link is back. High since the first frame:
nothing until it has been low. While high, ARM, LAUNCH and MOTOR_TEST are refused with reason `30` RADIO_KILL.

- The arm switch on takes the control, so off → on → off also stops a drone flown by the app: two movements, with the throttle of the
  radio in between.
- The radio taking control with the arm switch off never disarms a drone the app armed (no level is acted on).
- After a link loss the first valid frame sets the positions again without an edge: a switch moved while the link was
  down does nothing until it is moved again.
- The mode switch is off by default because receivers send 1500 µs (mid) on the channels without a switch: a map
  always on would change the mode whenever the radio takes control.
- Positions: low < 1300 µs, mid, high > 1700 µs, no signal < 800 µs.

**RC mapping** (same as the ELRS mapping, after the app's own
deadband/expo/sensitivity):

| mode | throttle | yaw | pitch / roll |
|---|---|---|---|
| ACRO | collective | rate | rate |
| ANGLE | collective | rate (maxYawRate) | angle (maxTilt) |
| ALT_HOLD | climb rate, centre = hold (maxClimb) | rate | angle |
| POS_HOLD | climb rate, centre = hold | rate | horizontal velocity (maxHSpeed), centre = hold position |

Beginner mode (`beginner`=1) halves maxTilt, maxYawRate, maxClimb, maxHSpeed
and forbids ACRO. Indoors (`flightArea`) ACRO is refused and the horizontal
speed is at most 2 m/s (since 0.20.0 by `flightArea`, before on the models without GNSS).

**Horizontal position hold** — firmware 0.9.0 (`control/pos_ctrl.c`, `03 - Docs/theory/control-loops.md`). With the
optical flow usable (ToF ≥ 80 mm, flow quality, no flow failsafe) and the altitude loop on, the angles come from a
position loop in **POS_HOLD and in every automatic action** (TAKEOFF, LAND, RTH, HOLD, failsafe hover):

- POS_HOLD, pilot: pitch/roll sticks → horizontal velocity (`maxHSpeed`, at most 2 m/s indoors), along the heading; released
  (±5 %), the drone brakes and holds the point where it stopped (no flying back the braking distance);
- automatic actions: the sticks are ignored, the drone holds the point;
- flow not usable (below 80 mm, lost): angles from the sticks, level when centred, height still held;
- outdoors, from firmware 0.48.0 (ADR 0026), the position of the GNSS does the same while it is good: accuracy within limits, compass
  calibrated and measuring at the arming, and a motion that agrees with the heading. Without it and without flow POS_HOLD is refused
  (`SENSOR_MISSING`) and the takeoff ends in ALT_HOLD. Indoors the GNSS is never used.

The setpoint carries two flags, `alt_ctrl` (vertical loop) and `pos_hold` (position loop); `pos_hold` implies
`alt_ctrl`. Both are in the flight log (VERT flags bits 4, 5).

**Manual collective** (ACRO / ANGLE, and any mode while no altitude estimate is
available) — firmware 0.6.1, simulator alike:

- **Stick → collective**: bottom = 0, **centre = hover**, top = 1 (piecewise
  linear). The hover collective is **learned** in steady flight (|vz| <
  0.15 m/s, any mode with an altitude estimate, time constant 3 s), starting
  from 0.45 and kept for the next flights of the same power cycle.
- **No jump at a mode change in the air.** The app puts the throttle stick at
  the **centre** when the mode changes from a hold mode to ACRO / ANGLE in the
  air (never at the bottom: that would be collective 0), so the collective
  starts at hover; entering an altitude-hold mode (or HOLD, LAND, a failsafe)
  starts the vertical loop from the learned hover, not from an old integrator.
- **Geofence in the manual modes too**: with an altitude estimate the
  collective may not push above gfMaxAlt / gfCeiling. The allowed climb rate
  falls with the distance to the ceiling (√(2·2.5 m/s²·d)), so a full-throttle
  climb stops in time; EVENT 23 once, FLIGHT.failsafe bit 3 at the ceiling.
- **Without an altitude estimate** (no baro/ToF, or not valid):
  - *in air* is detected from the collective (> 0.8 × hover for 0.3 s), so the
    in-air failsafes work and the 10 s no-take-off auto-disarm never stops the
    motors in flight; *touchdown* = stick at the bottom for 1 s;
  - HOLD and the failsafe hover hold the **hover collective** (open loop: the
    height drifts);
  - LAND / RTH (and the failsafes that land) descend **open loop**: the
    collective ramps in 1 s from its value to 0.85 × hover and is kept for at
    most 20 s (8 s indoors, firmware 0.20.0), then LANDED and motors off.
    Indoors the hover value of this descent is corrected with the
    accelerometer, only downwards (firmware 0.23.0): the drone comes down also
    when the learned hover is up to 30 % too high.
  - TAKEOFF stays refused (`SENSOR_MISSING`); a TAKEOFF that loses the
    estimate becomes HOLD.

**Other failsafes** (bits in FLIGHT.failsafe, one EVENT each):

| trigger | action | event |
|---|---|---|
| ELRS lost (receiver fitted and was linked) | **fsRadio** (`0` hover, then land after fsHoverTime, `1` land, `2` RTH) | 21 ERROR |
| battery < battCrit per cell (sagged, filtered ≥ 2 s) | **battCritAct** (`1` land, `2` RTH if GNSS+home; firmware 0.49.1; the margin is not computed). A return that runs goes on | 31 ERROR, then 22 |
| battery < battEmerg | land now, no override except KILL | 32 CRITICAL |
| geofence: alt > gfMaxAlt, ToF height > gfCeiling (indoor), dist > gfMaxDist (GNSS position and home, firmware 0.49.0) | climb, or flight away from home, stopped at the limit. Distance only: ACRO, ANGLE and ALT_HOLD go to POS_HOLD (EVENT 5), then **gfAction** (`0` stop and move back inside, `1` hover, `2` RTH) | 23 WARN |
| ToF without a reading for 2 s, indoors (firmware 0.28.0) | land; gfCeiling from the floor seen last | 54 ERROR |
| one ESC of two stopped, X8 and octo X (firmware 0.33.0) | land now, no override except KILL and DISARM | 55 CRITICAL |
| GNSS lost in POS_HOLD | **fsGpsLost** (`0` use optical flow if fitted, `1` ALT_HOLD, `2` land) | 24 WARN |
| GNSS lost in RTH | hover for `fsHoverTime`, then land; `fsGpsLost` = 2: land at once (§7.4) | 24 WARN, then 61 |
| flow lost (quality < threshold) in POS_HOLD indoor | **fsFlowLost** (`0` ALT_HOLD + warning, `1` land) | 25 WARN |

## 7. Arming and automatic flight

### 7.1 ARM

Accept only if **all** of:

- payload `A5 5A` (else `INVALID`);
- not armed (`ARMED`), no calibration running (`CALIBRATING`), on the ground (`NOT_LANDED`);
- ELRS not in control (`RADIO_OVERRIDE`);
- throttle low on the active input: **ACRO/ANGLE ≤ −900**, **ALT_HOLD/POS_HOLD ≤ +100** (centre stick = hold altitude) → else `THROTTLE_NOT_LOW`. If the app sent no RC in the last 0.5 s (slide-to-arm from the pre-flight screen), the throttle rule is satisfied;
- if `armRequireChecks`=1: CHECKS `ready` (`CHECKS_FAILING`); battery FAIL → `BATTERY_LOW`;
- while the internal flash is being written, some 50 ms after a SAVE (`CHECKS_FAILING`, firmware 0.32.0).

On success: motors at idle, EVENT 1, HOME set now if the GNSS position is good (EVENT 7), else as soon as it is, but only while the
drone still stands on the ground (firmware 0.48.0): never in the air,
flight time reset. Auto-disarm if not taken off within 10 s.

### 7.2 TAKEOFF

`alt u16` cm, 0 → param `takeoffAlt` (default **1.0 m**), clamp 0.5…3 m.
Requires armed and on ground (`NOT_ARMED` / `NOT_LANDED`). Climb at ≤ 0.6 m/s
to the target, hold, then `auto` = NONE and mode = POS_HOLD if GNSS or FLOW,
else ALT_HOLD. EVENT 3 at start. The RC throttle stick is ignored during
takeoff; pitch/roll/yaw are honoured.

### 7.3 LAND

Descend at `landSpeed` (default 0.7 m/s; slow to 0.3 m/s below 1 m when ToF is
available), detect touchdown (after a hard contact in about 1.3 s, firmware 0.23.0; it was 6 s), EVENT 4, `flags.LANDED`, then **auto-disarm
after `autoDisarm` s** (default 2) → EVENT 2. Any stick input does not cancel
LAND (only KILL, a mode change or a new TAKEOFF).

**After any touchdown the motors stay at idle** until the disarm, or until the
throttle stick has been at the bottom (≤ −900) once: in ACRO / ANGLE the stick
may still stand at the centre after an automatic landing, which is about hover
collective and would lift the drone off again. A pilot who lands by hand
already has the stick at the bottom and can take off again before the
auto-disarm (firmware 0.6.1).

### 7.4 RTH (GNSS models only)

From firmware 0.49.0 (ADR 0027). Before it the command is refused, and every failsafe set to RTH lands where the drone is: the app reads
the version in CAPS (`src/link/goesHome.ts`), offers no return and shows such a failsafe as "Land".

Climb to `rthAlt` above the take-off (or stay higher; never above `gfMaxAlt`), fly home at 5 m/s at most, descend at 1.5 m/s to 10 m, land
as 7.3 (`auto` = LAND). Closer than 5 m it lands at once. EVENT 6 at the start, whoever started it. Cancelled by
pitch/roll stick > 30 % if `rthStickCancel`=1, once the stick has been at the centre. A lost link does not stop it. When it cannot go on, EVENT 61 and LAND on the spot. `homeDist`, `homeBearing`,
`rthEta` in FLIGHT. On models without GNSS the command is rejected (`NO_GPS`)
and every failsafe action "RTH" becomes "land".

### 7.5 HOLD (pause)

In air: stop, hold position (POS_HOLD capable) or altitude. Moving any stick
by more than 30 % gives control back (`auto` = NONE). Yaw, pitch and roll are
measured from the centre; the **throttle from its position when HOLD began**
(in ACRO / ANGLE it is the collective and is not centred, so an absolute test
would cancel HOLD at once) — firmware 0.6.1.

### 7.6 KILL

Immediate motor stop, also in flight. The app asks for a 0.5 s hold
indoors (`flightArea`, §8); outdoors for 2 s and, in the air, a confirmation. Disarm, EVENT 70 CRITICAL.

### 7.7 LAUNCH (hand launch) — firmware 0.11, ADR 0011

`LAUNCH` arms the drone **with the motors stopped** (`auto` = 6, EVENT 10).
The pilot holds it still and level for 0.5 s, then tosses it up. The release
is the push of the hand (> 1.3 g) followed by free fall (< 0.3 g for 60 ms);
the motors start only once the drone is 10 cm from the release point, or at
the top of the toss if it rose at least 4 cm (EVENT 11, arg = ms from the
release). The flight core then recovers the attitude at full authority and
holds the height reached, in POS_HOLD with the flow or ALT_HOLD (EVENT 5).

- While in the hand, the drone is not "in the air" whatever its height, and
  the 10 s no-take-off disarm is replaced by the launch timeout.
- EVENT 12 WARN (arg): `1` 10 s in the hand, `2` link lost for 1 s, `5` toss
  too weak (it rose less than 4 cm: it would fall back onto the hand) → disarm,
  motors never started; `3` not level within 1.5 s → LAND; `4` attitude
  estimate lost → motors off; `6` a USB cable to a PC while still in the hand
  (firmware 0.20.1) → disarm. After the release USB cuts nothing.
- `launchDrop` (104) = 1 also accepts a drop without the push (T/W ≥ 1.7);
  it costs 0.4–1.3 m of height.
- DISARM and KILL work as usual while in the hand.
- **Not distinguishable from a toss:** a jump with the drone in the hand.
  The app tells the pilot to stand still (ADR 0011, validation).

The app offers it with a 1.5 s hold button while disarmed, and shows the
gesture while the drone is in the hand.

### 7.8 FLIP — firmware 0.13, ADR 0012

One full turn about the roll or the pitch axis, then back to the mode and the
height it started from (`auto` = 7 while it runs):

1. climb: full thrust, level, 0.18 s;
2. rotate: `flipRate` (106, 1400 °/s) on the axis, collective 0.25; it ends
   at 360° minus the braking lead;
3. recover: level, full thrust while falling, then the hover thrust;
4. done (level within 5°, slow): EVENT 13 INFO (arg = height lost, cm).

During the climb, the rotation and the recovery the attitude estimate runs on
the gyro only (no accelerometer or compass update), the ToF and the touchdown
test are ignored, the hover learning and the position hold are off.

- A stick moved by more than 50 %, the link lost or the gyro saturated during
  the rotation cut it short: straight to the recovery, then EVENT 14 WARN
  (arg = `2 << 8 | reason`: `1` too slow, `2` stick, `3` link, `4` gyro).
- Not level within 1 s of recovery (`5`) or the estimate lost (`6`): EVENT 14
  and LAND.
- The gate (`0x1B` above) uses the thrust-to-weight available **now**
  (hover estimate and cell voltage), not the frame: a T400 at the end of its
  pack is refused like a heavy T1200 (ADR 0012).

The app shows four hold buttons (forward, back, left, right; 0.8 s) while in
the air.

## 8. Parameters

Values are **f32 on the wire**, ids are stable forever (add new ids, never
reuse). Stored in flash with a version/CRC; on a bad CRC load defaults.

| id | key | default | min | max | unit | meaning |
|---|---|---|---|---|---|---|
| 1 | takeoffAlt | **1.0** | 0.5 | 3 | m | auto takeoff target |
| 2 | landSpeed | 0.7 | 0.3 | 1.5 | m/s | |
| 3 | autoDisarm | 2 | 1 | 10 | s | after touchdown |
| 4 | maxTilt | 30 | 10 | 45 | ° | indoor capped at 30 (firmware 0.19.0) |
| 5 | maxYawRate | 120 | 30 | 360 | °/s | indoor capped at 120 (firmware 0.19.0) |
| 6 | maxClimb | 2.0 | 0.5 | 5 | m/s | |
| 7 | maxHSpeed | 8 | 1 | 15 | m/s | indoor (`flightArea`) capped at 2 |
| 8 | beginner | 0 | 0 | 1 | bool | |
| 10 | fsAppShort | 0 | 0 | 1 | enum | 0 hover, 1 land. Outdoors only: indoors always land (firmware 0.20.0) |
| 11 | fsAppLong | 2 | 1 | 2 | enum | after the hover: 1 land, 2 RTH (0 hover until firmware 0.21). Outdoors only, as fsAppShort |
| 12 | fsRadio | 2 | 0 | 2 | enum | 0 hover, then land after fsHoverTime, 1 land, 2 RTH |
| 15 | fsHoverTime | 5 | 2 | 30 | s | longest failsafe hover, counted from the last frame (firmware 0.22.0). The app uses it too when it is covered |
| 13 | fsGpsLost | 0 | 0 | 2 | enum | position lost in POS_HOLD: 0 use the flow if it measures there, else ALT_HOLD; 1 ALT_HOLD; 2 land. An automatic action goes on, with the flow or level (firmware 0.48.0) |
| 14 | fsFlowLost | 0 | 0 | 1 | enum | 0 ALT_HOLD + warn, 1 land (FLOW models) |
| 20 | battWarn | 3.6 | 3.3 | 3.9 | V/cell | |
| 21 | battCrit | 3.5 | 3.2 | 3.8 | V/cell | |
| 22 | battEmerg | 3.3 | 3.0 | 3.6 | V/cell | |
| 23 | battCapacity | 0 | 0 | 20000 | mAh | 0 = unknown: no remaining time, `pct` from voltage only (CURRENT models) — firmware 0.5.0 |
| 25 | battCritAct | 1 | 1 | 2 | enum | at battCrit in the air: 1 land, 2 RTH (else land). GNSS models — firmware 0.49.1 (0.49.0 always returned) |
| 24 | battCells | 0 | 0 | 6 | cells | 0 = detected when the pack is connected — firmware 0.5.0; from 0.30.0 the drone does not arm with 0 |
| 30 | gfMaxAlt | 30 | 5 | 120 | m | all models (baro) |
| 31 | gfCeiling | 2.0 (2.5 before firmware 0.24.1; a saved value stays) | 1 | 4 | m | ToF models, indoors only (`flightArea`, firmware 0.20.0). Without a ToF reading it counts from the floor seen last (firmware 0.28.0; before, only gfMaxAlt was left) |
| 32 | gfMaxDist | 150 | 20 | 500 | m | GNSS models. Applied from firmware 0.49.0 |
| 33 | gfAction | 0 | 0 | 2 | enum | 0 stop and move back, 1 hover, 2 RTH, at `gfMaxDist`. Applied from firmware 0.49.0 |
| 34 | flightArea | 0 | 0 | 2 | enum | 0 auto (indoor when no GNSS board is found), 1 indoor, 2 outdoor. Indoor: ACRO, LAUNCH and FLIP refused, ARM only with a ToF that answers, whatever `armRequireChecks` says. Kept from ARM to DISARM — firmware 0.18.0. Magnetometer not used while armed — firmware 0.21.0 |
| 40 | rthAlt | 30 | 5 | 60 | m | GNSS models, above the take-off (§7.4) |
| 41 | rthStickCancel | 1 | 0 | 1 | bool | GNSS models (§7.4) |
| 50 | armRequireChecks | 1 | 0 | 1 | bool | |
| 60 | compassPrimary | 1 | 0 | 1 | enum | 0 FC compass, 1 GPS compass (MAG_GPS models). Used from firmware 0.38.0: on the ground; a compass that is calibrated comes before one that is not |
| 70 | logMode | 1 | 0 | 2 | enum | flight log: 0 off, 1 each flight (arm → 1 s after disarm), 2 always (FLASH_LOG models) — firmware 0.5.0 |
| 80 | hoverThr | 0.51 | 0.08 | 0.85 | – | hover thrust of the frame (normalised): the seed of the in-flight estimate at every arm; T400 0.51, T800 0.58, T1200 0.65, +0.04 with the GPS board (ADR 0010) — firmware 0.7.0 |
| 81 | thrCurve | 1.0 | 0 | 1 | – | thrust curve θ of the mixer, f(u) = θu² + (1−θ)u: 1 quadratic, 0 linear; from the thrust stand (ADR 0010) — firmware 0.7.0 |
| 82 | motorMax | 0.80 | 0.50 | 1.0 | – | highest ESC throttle, limited inside the mixer (F12): Mech B1 0.80 for the first flights, then 0.90 — firmware 0.30.0 |
| 90 | rateP | 0.020 | 0.002 | 0.1 | per rad/s | roll/pitch rate loop P — firmware 0.7.0 |
| 91 | rateI | 0.20 | 0 | 2 | per rad | roll/pitch rate loop I |
| 92 | rateD | 0.0004 | 0 | 0.004 | per rad/s² | roll/pitch rate loop D (on the measurement) |
| 93 | yawP | 0.040 | 0.002 | 0.2 | per rad/s | yaw rate loop P |
| 94 | yawI | 0.20 | 0 | 2 | per rad | yaw rate loop I |
| 95 | attP | 6.0 | 1 | 15 | 1/s | tilt loop P (ANGLE-type modes) |
| 96 | gyroLpf | 90 | 20 | 250 | Hz | gyro low-pass of the rate loop |
| 97 | dtermLpf | 70 | 20 | 250 | Hz | D-term low-pass |
| 98 | gyroNotch | 0 | 0 | 400 | Hz | gyro notch, 0 = off |
| 99 | motorIdle | 0.05 | 0 | 0.15 | – | thrust of each motor when armed (fraction of the maximum) |
| 100 | rcProtocol | 1 | 0 | 4 | enum | RC receiver on the FC: 0 none, 1 CRSF (ExpressLRS, TBS Crossfire/Tracer), 2 SBUS (FrSky, Futaba…), 3 i-BUS (FlySky), 4 DSM2/DSMX (Spektrum) — firmware 0.7.0 |
| 101 | rcMap | 0 | 0 | 1 | enum | channel order: 0 AETR, 1 TAER |
| 102 | rcArmSwKill | 1 | 0 | 1 | enum | arm switch off in the air: 1 motors off (KILL), 0 refused — firmware 0.8.0 |
| 103 | rcModeMap | 0 | 0 | 2 | enum | mode switch AUX2: 0 off, 1 ANGLE/ALT_HOLD/POS_HOLD, 2 ACRO/ANGLE/ALT_HOLD — firmware 0.8.0 |
| 104 | launchDrop | 0 | 0 | 1 | enum | hand launch (§7.7): 0 toss up only, 1 a drop is accepted too — firmware 0.11 |
| 105 | ctlLaw | 0 | 0 | 3 | enum | control law (ADR 0013): 0 cascade PID (default), 1–3 laws added with `ctl_register()`; applied only while disarmed, an index without a law falls back to 0 — firmware 0.12 |
| 106 | flipRate | 1400 | 600 | 2000 | °/s | flip rotation rate (§7.8) — firmware 0.13 |
| 107 | flipMinH | 2.0 | 1.0 | 5.0 | m | least height above the floor (ToF) or the take-off point |
| 108 | flipMinTw | 1.6 | 1.3 | 2.5 | – | least thrust-to-weight available now |
| 110 | frame | 0 | 0 | 3 | enum | frame profile: 0 not chosen (no ARM: `NO_FRAME`), 1 Mech B1, 3 custom; 2 (the old brushed bench) is refused from 0.50.1. A SET of 1 writes hoverThr, thrCurve, motorMax, battCells, and fsAppLong and fsRadio = land (firmware 0.50.0), and the drone sends a PARAM for each; refused while armed — firmware 0.30.0 |
| 111 | motorLayout | 0 | 0 | 4 | enum | 0 quad X, 1 hexa X, 2 octo X, 3 Y6, 4 X8 (as `CAPS.frame`). Read at start-up: save, then restart. Refused while armed — firmware 0.30.0 |
| 112–119 | motorOut1 … motorOut8 | 0 | 0 | 8 | – | output of M1 … M8: 1–4 ESC A, 5–8 ESC B. All 0 = default of the layout. Read at start-up — firmware 0.30.0 |
| 120 | motorPoles | 14 | 2 | 40 | – | magnets of the rotor: rpm shown = electrical speed / (motorPoles / 2); listed with CAPS ESC_TLM — firmware 0.40.0 |
| 121 | rcKillSw | 0 | 0 | 2 | enum | KILL switch of the radio (§6): 0 off, 1 AUX3, 2 AUX4 — firmware 0.50.0 |
| 122 | rawLog | 0 | 0 | 2 | enum | raw record of both IMUs in `ACWING.RAW`: 0 off, 1 each flight, 2 always; read while disarmed (FLASH_LOG models) — firmware 0.52.0 |
| 123 | baroTempCo | 0 | −1 | 1 | Pa/°C | drift of the barometer with its temperature, measured on each board (`acwing-tools baro-temp`; BARO models) — firmware 0.54.0 |
| 124 | motorTones | 1 | 0 | 1 | bool | warnings played by the motors on the ground: ARM refused, faulty motor, battery critical, landed without a link. FIND plays anyway — firmware 0.56.0 |

The loop gains (90–95) are in **normalised thrust per motor**: a roll torque of 0.1 raises the left motors and lowers
the right ones by 0.1 of the maximum thrust. The mixer compensates the battery and the thrust curve, so the gains do
not change over the pack (`03 - Docs/firmware/control.md`). They apply at once, armed too (5 Hz); PARAM_SAVE stores
them. The app shows them under Settings › Controls › Flight tuning.

Rules: battWarn > battCrit > battEmerg (if a SET breaks the order →
`INVALID/OUT_OF_RANGE`). Enum values the model cannot do (RTH without GNSS)
are accepted but executed as "land". `flags.bit0` dirty = RAM ≠ flash; the app
shows "Changes not saved on the drone yet" until PARAM_SAVE. **Only PARAM_SAVE
writes the parameters**: CAL_SAVE, CAL_RESTORE and SET_NAME also write the
flash but keep the parameters last saved, so unsaved edits stay dirty. A flash
write that fails leaves the drone's settings in RAM as they were (firmware
0.6.1). Parameters that
need a sensor the drone lacks may be omitted from PARAM_LIST.

## 9. Pre-flight checks (CHECKS)

Send only the items that apply, others as N/A (the app greys them). `ready` =
no item in FAIL.

| id | item | value (i16) | OK / WARN / FAIL |
|---|---|---|---|
| 1 | Battery | average cell mV; **0** = no battery measured | N/A without a monitor; WARN with value 0 = no battery (USB power); FAIL with value 0 = battery monitor stopped; else FAIL < battCrit (or latched CRITICAL), WARN < battWarn (or latched LOW) |
| 2 | IMU & level | from firmware 0.43.0 the second IMU: 1 = it does not measure, 2 = the two disagree, 4 = the first stopped in flight, restart needed; else 0 | FAIL if IMU missing / not calibrated (accel never calibrated), 2 or 4; WARN 1 |
| 3 | Compass | bits 0–7 interference %; from firmware 0.38.0 also 0x100 = the two compasses do not agree, 0x200 = the one in use does not measure | WARN > 15 %, compass recommended, 0x100 or 0x200; FAIL if uncalibrated on GNSS models, outdoors (firmware 0.48.0) |
| 4 | GNSS | satellites | N/A without GNSS; WARN < 3D or < 8 sats (or the solution older than 2 s) |
| 5 | Home | horizontal accuracy dm (value/10 = m) | N/A without GNSS; OK when set or, disarmed, when arming now would set it; else WARN |
| 6 | ELRS radio | LQ % | N/A without receiver/not bound; WARN LQ < 70. From firmware 0.7.0 any RC receiver: LQ from CRSF link statistics, from the SBUS lost frames, 100 for i-BUS/DSM while frames arrive, 0 when the link is lost. From firmware 0.51.0 bits 0–7 are the LQ and bit 8 (0x100) = no KILL switch chosen (`rcKillSw` 0): WARN, arming is allowed |
| 7 | EKF | 0 | FAIL if not converged; WARN if attUnc > 3° |
| 8 | Geofence · failsafe | geofence radius m (gfMaxDist), or gfMaxAlt without GNSS. The app shows gfMaxAlt, and gfMaxDist beside it from firmware 0.49.0 | WARN if a failsafe action cannot be executed |
| 9 | Optical flow | quality % | N/A without FLOW; WARN < 50 |
| 10 | Throttle low | 0 | FAIL if the active input throttle is not low (§7.1) |
| 11 | Calibration | **low byte = required** calibrations, **high byte = recommended** (bit = CalType − 1) | FAIL if any required, WARN if any recommended |
| 12 | USB | 0 | FAIL while a USB host (a computer) is connected: ARM refused with `USB_CONNECTED` (§5.2) — firmware 0.6.0 |
| 13 | Thrust margin | hover thrust needed at the present cell voltage, % of the maximum ($\hat t_h (4.2/V_{cell})^2$) | N/A without a battery measurement; WARN above 80 % (less than 20 % of the thrust left for control); FAIL only with value 0 (no frame profile), −1 (motor layout or outputs not possible) or −2 (changed: restart), firmware 0.30.0, or −3 (an ESC stopped in the last flight: restart), 0.33.0, or −4 (a motor stopped in the last flight: restart), 0.41.0 — firmware 0.7.0 (ADR 0010) |

Item 11 drives the badges in Settings › Calibration and the "Calibrate"
shortcut on the pre-flight screen. Suggested logic: ACCEL required if never
done; COMPASS recommended if interference high or never done outdoors;
FLOW_TOF recommended if never done on FLOW models; MOTORS required after a
remap; others recommended when their stored data is missing.

## 10. Calibrations

Common rules:

- Only disarmed (`CAL_START` armed → `REJECTED/ARMED`); one at a time
  (`BUSY/CALIBRATING` if another is not DONE or FAILED: a failed one, whose values were put back, blocks neither
  a new start nor arming, firmware 0.16.5); missing sensor →
  `REJECTED/SENSOR_MISSING`; MOTORS on a firmware without motor outputs →
  `REJECTED/MOTORS_DISABLED`; unknown type → `INVALID`.
- During a calibration send CALIB at 10 Hz and once on every state/step
  change. Results are applied to RAM only; **CAL_SAVE** writes them to flash
  (keeping the previous set as the backup for CAL_RESTORE). **CAL_ABORT** or
  a lost app link (> 3 s) discards them.
- Failure: state FAILED with `reason` (e.g. `NOT_STILL`), EVENT 51 (arg =
  type). The app offers "Restart" (= CAL_ABORT + CAL_START).
- The app leaving the wizard sends CAL_ABORT unless the state is SAVED.

Per type (the app's screens follow exactly these steps):

### 10.1 ACCEL (type 1) – six positions

`CAL_START(1)` → WAITING_USER, step 2 (positions), `current` = first missing
position. Position order and expected specific force (body FLU):
`0` level (+Z up, f = 0,0,+1 g), `1` upside down (0,0,−1), `2` nose down
(−1,0,0), `3` nose up (+1,0,0), `4` left side down (0,−1,0), `5` right side
down (0,+1,0). For the current position: when the gyro norm stays under the
still threshold, fill `stillPct` 0→100 over **2 s** and capture automatically;
movement resets it. `CAL_CAPTURE` forces the capture now (if roughly still,
else `REJECTED/NOT_STILL`). The firmware may also accept positions in any
order by detecting the dominant axis. After 6: ellipsoid/6-point fit →
`offset`, `scale`, `fitErr`, `quality`; DONE, step 3, progress 100.

### 10.2 LEVEL (type 2) – trim

`CAL_START(2)` → RUNNING, step 2; average roll/pitch over **5 s** (`remaining`
counts down, progress 0→100); movement → FAILED/NOT_STILL. DONE, step 3:
`trimRoll/trimPitch` = −measured. In DONE the user can fine-tune:
`CAL_SET_REF(2, 0, roll_deg)`, `CAL_SET_REF(2, 1, pitch_deg)` (|v| ≤ 5°,
else `INVALID/OUT_OF_RANGE`), answered with an updated CALIB. Then CAL_SAVE.

### 10.3 GYRO (type 3) – bias

The firmware does this at every power-on already. `CAL_START(3)` → RUNNING,
5 s still (`remaining`), movement restarts the window (or FAILED/NOT_STILL
after 3 restarts). DONE with `bias`, `noise`, `temp`. CAL_SAVE stores the
bias as the boot default.

### 10.4 COMPASS (type 4)

`CAL_START(4, option)`: option `0` both compasses, `1` FC only, `2` GPS only
(→ `SENSOR_MISSING` if absent). RUNNING, step 2. Fill `coverage`: 36 sectors
in 3 rings of 12 (30° each): ring 0 (bits 0–11) rotation about the vertical
("spin flat"), ring 1 (bits 12–23) nose up/down, ring 2 (bits 24–35) roll
left/right. Any binning of the body-frame field direction that reaches 100 %
exactly when the data is good enough for the fit is fine. `progress` =
coverage %. At 100 %: ellipsoid fit per compass → DONE, step 3,
`qualityFc/qualityGps` and `interfFc/interfGps` (% field deviation with motors
off; optional motor-current compensation later). The user picks the primary
compass with PARAM_SET `compassPrimary` before CAL_SAVE. From firmware 0.38.0 the
firmware does all three options: with `0` a sector counts when both compasses
have seen it, and with only one compass on board it calibrates that one.

### 10.5 FLOW_TOF (type 5)

`CAL_START(5)` → WAITING_USER, step 1: drone flat on the floor, `tof` raw
live. `CAL_CAPTURE` → `tofOffset` = current reading (ground = 0 m), step 2,
RUNNING: the user holds the drone ~1 m high and tilts it left-right then
forward-back; compare flow rate with gyro rate per axis (`match`), estimate
`scaleX/scaleY`, set `axesDone` bits when an axis has enough excitation.
Both axes → DONE, step 3. Rejected without FLOW (`SENSOR_MISSING`).

### 10.6 BATTERY (type 6)

`CAL_START(6)` → WAITING_USER, step 1, `vbat` live with the current scale.
`CAL_SET_REF(6, 0, volts_measured)` (2.5…30 V) → new `scaleV` =
scaleV·(measured / read), step 2. Then either
`CAL_SET_REF(6, 1, mAh_put_back_by_charger)` (50…20000) → `scaleI`, or
`CAL_CAPTURE` (skip) → DONE, step 3. CAL_SAVE.

Firmware 0.5.0 (the app follows it): the drone stores the mAh of the last
flight together with the scaleI they were counted with, and computes
`scaleI = scaleI_flight × mAh_charged / mAh_counted` (equal to
`mAh / usedMah` only when scaleI was 1). CALIB `usedMah` is that last-flight
count, 0 if no flight above 20 mAh since the data was saved. Refused: a voltage
more than ±30 % from the reading (`INVALID/OUT_OF_RANGE`), a current ratio
outside 0.5–2 (`INVALID/OUT_OF_RANGE`), `CAL_SET_REF(6,1,…)` without a
recorded flight (`REJECTED/OUT_OF_RANGE`). The app greys the mAh field and
says "no flight recorded yet" when `usedMah` is 0.

### 10.7 MOTORS (type 7) – order and direction, **props off**

Motor numbering of the other layouts: [Control](../../03%20-%20Docs/firmware/control.md#motor-layout); the app draws the one in `CAPS.frame`.
Motor numbering for quad X (Betaflight): **M1 rear right CW, M2 front right
CCW, M3 rear left CCW, M4 front left CW** (the app draws this layout;
`revMask` flips the drawn direction). `CAL_START(7)` → WAITING_USER. The app
sends `MOTOR_TEST(m, 8 %, 2000 ms, 'P')` when the user taps a motor: spin
that output, CALIB with `motor`, `spinning`=1, set the `okMask` bit; at the
end `spinning`=0. `MOTOR_REVERSE(m)` toggles `revMask` on a drone that can turn a motor round; this firmware answers
`REJECTED/FIXED_DIRECTION` and the app marks the motor "wrong direction" (swap its wires).
Firmware 0.16.4 implements the procedure (`cal_motors.c`): WAITING_USER, step 1, a CALIB frame when a
MOTOR_TEST starts and when it stops; before it `CAL_START(7)` answered `UNSUPPORTED` with no reason. `CAL_SAVE` stores
direction in flash; the output of each motor is a parameter (112–119). Any MOTOR_TEST must stop after `ms`, on
CAL_ABORT, on link loss and on any new command other than MOTOR_TEST.

### 10.8 STICKS (type 8) – ELRS

Rejected without a linked receiver (`SENSOR_MISSING`). `CAL_START(8)` →
WAITING_USER, step 1, `centre` live (µs). `CAL_CAPTURE` → store centres,
step 2, RUNNING: track `min`/`max` per channel while the user moves the
sticks; detect AUX switch positions (`auxPos`). `CAL_CAPTURE` → DONE, step 3.
CAL_SAVE.

Firmware 0.8.0 (`control/cal_sticks.c`): the first CAPTURE is refused while no valid frame has arrived; the second
one is refused with `OUT_OF_RANGE` unless every stick moved at least **350 µs** each side of its centre (throttle:
700 µs over its range). 350 µs takes Spektrum at 100 % travel (1100–1900 µs) and refuses a calibration with the
sticks moved only part of the way, which would scale a full deflection far beyond 1000. The result is applied at
once (the receiver input uses it from its next frame) and at every boot; a sticks-calibrated drone maps centre →
0 and each end → ±1000, throttle min → −1000. Saved in the configuration image.

## 11. Events

| code | level | name | arg | when |
|---|---|---|---|---|
| 1 | INFO | ARMED | – | arm accepted |
| 2 | INFO | DISARMED | cause: 0 command, 1 no take-off in 10 s, 2 landed (`autoDisarm`), 3 app silent on the ground, 4 radio failsafe, 5 KILL, 6 hand launch cancelled, 7 IMU lost (0.16.9), 8 crash or grab (0.19.0), 9 the control gave a number that is not one (0.27.0), 10 a motor does not turn, on the ground (0.41.0), 11 end of a test on the tuning stand (0.57.0) (`PV2_DISARM_*`, firmware 0.16.3; 0 before it) | any disarm |
| 3 | INFO | TAKEOFF_STARTED | target cm | |
| 4 | INFO | LANDED | – | touchdown |
| 5 | INFO | MODE_CHANGED | mode | |
| 6 | INFO | RTH_STARTED | – | command or failsafe |
| 7 | INFO | HOME_SET | accuracy, dm | firmware 0.48.0 |
| 8 | WARN | TAKEOFF_ABORTED | – | no lift-off within 6 s, or the height lost before it: back on the ground, motors at idle until the stick has been at the bottom (firmware 0.23.1; before, a centred stick in ACRO / ANGLE gave the hover thrust) — firmware 0.5.0 |
| 9 | WARN | RADIO_REFUSED | op << 8 \| reason | a radio-switch command refused (§6 radio switches) — firmware 0.8.0 |
| 10 | INFO | LAUNCH_READY | launchDrop | LAUNCH accepted: armed, motors stopped (§7.7) — firmware 0.11 |
| 11 | INFO | LAUNCH_RELEASED | ms | the motors started, ms from the release |
| 12 | WARN | LAUNCH_ABORTED | reason | §7.7 |
| 13 | INFO | FLIP_DONE | cm lost | §7.8 — firmware 0.13 |
| 14 | WARN | FLIP_ABORTED | phase << 8 \| reason | §7.8 |
| 15 | WARN | STAND_ABORTED | phase << 8 \| reason | tuning stand, motors off (0.57.0). Phase 1 idle, 2 thrust rises, 3 held level, 4 signal. Reason 1 tilt, 2 the held axis moves, 3 it oscillates, 4 stick, 5 link lost or radio in control, 6 another command, 7 no attitude, 8 battery, 9 USB cable, 10 the signal did not end |
| 16 | INFO | STAND_GAIN | axis << 24 \| error << 16 \| gain | result: gain in rad/s² for one unit of torque, with the inertia of the stand; error of the fit in 0.1 %. The text has the same numbers |
| 17 | INFO | STAND_LAG | lag << 16 \| delay | follows STAND_GAIN, both in 0.01 ms |
| 18 | WARN | STAND_NO_MODEL | axis << 8 \| result | the test ended without a usable model: 1 motors at their limit, 2 no model, 3 bad fit |
| 20 | ERROR | FAILSAFE_APP_LINK | action | long app-link failsafe |
| 21 | ERROR | FAILSAFE_RADIO | action | |
| 22 | ERROR | FAILSAFE_BATTERY | action | |
| 23 | WARN | GEOFENCE_BREACH | 0 alt, 1 ceiling, 2 distance | |
| 24 | WARN | GPS_LOST | 0 no good solution, 1 the compass is wrong | firmware 0.48.0. With 1 the position is not used until the disarm |
| 25 | WARN | FLOW_LOST | – | |
| 30 | WARN | BATTERY_LOW | cell mV | crossing battWarn |
| 31 | ERROR | BATTERY_CRITICAL | cell mV | crossing battCrit |
| 32 | CRITICAL | BATTERY_EMERGENCY | cell mV | crossing battEmerg |
| 33 | ERROR | BATTERY_MONITOR_LOST | – | the battery task stopped: battery unknown, ARM refused (`BATTERY_LOW`) — firmware 0.5.0. The app shows a red pre-flight blocker and, in flight, a critical banner |
| 40 | WARN | MAG_INTERFERENCE | % | > 30 %, rate-limited 1/30 s |
| 41 | WARN | HIGH_VIBRATION | mg | rate-limited |
| 42 | WARN | MOTOR_HOT | motor | its ESC at 80 °C or more (the motors have no sensor); again only after 70 °C — sent from firmware 0.40.0 |
| 43 | WARN | RADIO_OVERRIDE | – | ELRS takes control |
| 44 | WARN | HOVER_THRUST | hover thrust × 1000 | the in-flight hover estimate left 0.69…1.47 × `hoverThr` or rose above 0.75 (0.35…0.75 fixed before firmware 0.17.0; wrong `hoverThr`, lost propeller, damaged motor); once per flight — firmware 0.7.0 |
| 45 | ERROR | IMU_LOST | outages since boot | no gyro sample for 50 ms: the IMU or its I2C bus stopped. The firmware recovers the bus and re-initialises the sensor every 250 ms; armed, the rate-loop watchdog has already cut the motors; disarmed and still lost after 5 s, the MCU resets (IWDG) — firmware 0.16.9, #106 |
| 46 | INFO | IMU_RECOVERED | outage ms | samples flowing again for 100 ms after a recovery; the estimator restarts (keep the drone still ~2 s) — firmware 0.16.9 |
| 47 | CRITICAL | CRASH_STOP | rule << 8 \| value | crash or grab detected, motors off and DISARMED (cause 8). Rule 1 tilt (value in deg), 2 blocked (torque in %), 3 spin (yaw rate in rad/s) — firmware 0.19.0; rule 2 also on the floor, pushing without leaving it — 0.31.0 |
| 48 | INFO | FLIGHT_RECORD | packed | at every disarm, before DISARMED: bits 0–15 longest silence of the phone in ms, 16–23 silences above 0.25 s, 24–27 why the last landing began (0 none, 1 stick, 2 ordered, 3 app silent, 4 radio, 5 battery, 6 flow lost, 7 launch or flip not recovered, 8 ToF lost, 9 no sticks from the app — firmware 0.28.0, 10 ESC lost — 0.33.0, 11 motor lost — 0.41.0), 28–30 bridge resets — firmware 0.24.0 |
| 49 | ERROR | BRIDGE_RESET | resets since the start | the Bluetooth module did not answer for 0.5 s and was reset. The app sees it only if the link comes back; the flight log always has it — firmware 0.25.0 |
| 53 | ERROR | NO_STICKS | action | the app sends HEARTBEAT but no RC: 4 (HOLD) after 0.5 s, 2 (LAND) after `fsHoverTime` — firmware 0.28.0 |
| 54 | ERROR | TOF_LOST | – | indoors, no height from the ToF for 2 s: landing — firmware 0.28.0 |
| 55 | CRITICAL | ESC_LOST | 0 = ESC A, 1 = ESC B | X8 and octo X: one ESC stopped in flight, the drone lands at once on the other — firmware 0.33.0 |
| 56 | WARN, ERROR, INFO | COMPASS | 1, 2, 3 | in flight the compass in use stopped: 1 (WARN) the heading comes from the other one, 2 (ERROR) from the gyro alone, it drifts, 3 (INFO) the compass measures again — firmware 0.38.0 |
| 57 | CRITICAL | MOTOR_STOPPED | motor | armed, the motor does not turn although it is asked to (telemetry of its ESC), or its ESC alone no longer answers; once until the next ARM, on the ground the drone disarms (0.41.0), in the air see 58 — firmware 0.40.0 |
| 58 | CRITICAL | MOTOR_OUT | motor, + 256 heading not controlled, + 512 landing at once | 6 or 8 motors: this motor stopped in flight and the drone flies on with the others. Tilt limited to 20°; ACRO, FLIP and TAKEOFF are refused; no arming until a restart. Motor 0 (arg 768): it turns too fast, landing — firmware 0.41.0 |
| 59 | CRITICAL, WARN, ERROR, INFO | IMU_SPARE | 1 flying on the second IMU, 2 it does not measure, 3 the two disagree, 4 good again | with 1 the pilot must land soon: there is no other spare, and ARM is refused until a restart; with 3 disarmed, ARM is refused — firmware 0.43.0 |
| 50 | INFO | CALIB_DONE | type | after CAL_SAVE |
| 51 | ERROR | CALIB_FAILED | type | |
| 52 | ERROR | FC_RESTARTED | reason << 24 \| address | the previous run ended badly: 1 fault, 2 failed check, 3 stack overflow, 4 no memory, 5 watchdog, 6 reset while armed. Address from the start of the flash, 0 = not known. Sent at every connection until the first ARM — firmware 0.27.0 |
| 60 | INFO | PARAMS_SAVED | – | |
| 61 | ERROR | RTH_STOPPED | 1 no position, 2 not getting closer, 3 no height, 4 away from home | the return cannot go on: LAND on the spot. With 4 the position is not used until the disarm and the drone drifts with the wind — firmware 0.49.0 |
| 62 | INFO | GUIDED_DONE | id | the order of MOVE is done (0.59.0) |
| 63 | INFO, WARN | GUIDED_ENDED | reason << 8 \| id | guided mode over; id of the order cut short, 0 = none. Reason 1 GUIDED off, 2 sticks or radio, 3 another command, a failsafe, a disarm, 4 no position, 5 not getting closer. With 1, 4 and 5 the drone hovers (0.59.0) |
| 70 | CRITICAL | MOTOR_KILLED | – | KILL |

The app turns events into a toast, a spoken message in the user's language
and a vibration; WARN codes 23, 24, 25, 30, 40, 41, 42, 43 can be muted by the
user, ERROR/CRITICAL cannot. Unknown codes show the `text`.

## 12. Data per app section

Every section exists on PC, tablet and phone (web, iOS, Android); the data
is the same on every device.

| App section | Reads (frames · fields) | Sends |
|---|---|---|
| **Connect** (device list, pre-flight checks, slide to arm) | advertising name; CAPS (name, model, fw); CHECKS (all items, `ready`); POWER.cells; SYSTEM.lq | REQUEST CAPS/CHECKS, PARAM_LIST, `[0x02 N]`, HEARTBEAT, ARM |
| **Cockpit** (HUD, sticks, modes, actions) | STATE (attitude); FLIGHT (all); POWER (vbat, cell, pct, used, remain, warn); NAV (fix, sats, hdop, tof, flowQ, wind); MOTORS (rpm or out); SYSTEM (lq, rssi, magInterf, estFlags); EVENT; CAPS.sensors | RC 25 Hz, ARM, DISARM, TAKEOFF, LAND, RTH (GNSS only), HOLD, KILL, SET_MODE |
| **Telemetry** (charts, all values, messages, CSV export) | STATE (q, gyro, acc, mag, bias); FLIGHT; POWER; NAV; MOTORS; SYSTEM (all); STATUS (bleDrop, bleMtu); EVENT log | – |
| **Settings › General** | CAPS.name | SET_NAME |
| **Settings › Controls & sticks** | PARAM 1–8; SYSTEM.lq (ELRS linked) | PARAM_SET, PARAM_SAVE |
| **Settings › Safety & failsafe** | PARAM 10–14, 20–22, 30–31, 40–41, 50; CAPS.sensors (hides GNSS/TOF/FLOW items); POWER.cells | PARAM_SET, PARAM_SAVE |
| **Settings › Calibration** | CHECKS item 11; SYSTEM.magInterf; CAPS.sensors | CAL_RESTORE; opens the wizards |
| **Calibration wizards** (8) | CALIB (all types); POWER; CAPS.nMotors/frame; PARAM 60 | CAL_START, CAL_CAPTURE, CAL_SET_REF, CAL_ABORT, CAL_SAVE, MOTOR_TEST, MOTOR_REVERSE, PARAM_SET 60 |
| **Settings › Connection** | SYSTEM (lq, rssi, snr, pktRate, txPower); STATUS (bleMtu, bleDrop) | `[0x02 N]` (telemetry rate) |
| **Settings › Alerts & voice** | EVENT, FLIGHT, POWER (callouts are generated in the app) | – |
| **Settings › Drone & firmware** | CAPS (fw, hwRev, serial, model, sensors, nMotors, frame, cells); SYSTEM.log; PARAM 70 | PARAM_DEFAULTS + PARAM_SAVE (reset), PARAM_SET 70 |
| **Flight logs** (last flight, all logs, viewer, export) | LOG_ENTRY, LOG_DATA, ACK; CAPS.sensors (FLASH_LOG); SYSTEM.log; FLIGHT.arm | BLE: LOG_LIST, LOG_READ, `[0x02 N]`; USB: the same in CMD frames, LOG_ERASE |
| **Update firmware** | FW, ACK; CAPS.fw; POWER.pct; FLIGHT.arm | FW_INFO, FW_BEGIN, FW_DATA (no ACK), FW_APPLY, FW_ABORT, BLE and USB |

## 13. Indoor and outdoor models

The app does not know model names; it reads CAPS:

| CAPS says | App behaviour |
|---|---|
| no `GNSS` | no GNSS/Home checks (N/A), no RTH button (RTH → Land), no map/distance, no `fsGpsLost`, `gfMaxDist`, `rthAlt`, `rthStickCancel` |
| no `MAG_GPS` | compass wizard without the GPS/FC choice, no `compassPrimary` |
| `FLOW`+`TOF` | ToF altitude and flow quality in the cockpit, ceiling geofence, flow calibration, POS_HOLD available indoor |
| no `ESC_TLM` | motors shown as output % instead of RPM |
| no `ELRS` | no radio items, no sticks calibration |
| `cells` | battery thresholds shown per cell; 1S indoor models fine |

**Firmware 0.15 (ADR 0014):** CAPS `GNSS` / `MAG_GPS` mean the GPS board answered. **Firmware 0.48 (ADR 0026):** the drone holds its position on
the GNSS and records home. **Firmware 0.49 (ADR 0027):** return to home and the `gfMaxDist` fence. With an older one the app hides
`gfMaxDist`, `gfAction`, `rthAlt`, `rthStickCancel` and every return.

Reference configurations in the simulator: outdoor = 4S, IMU, BARO, MAG_FC,
MAG_GPS, GNSS, FLOW, TOF, ESC_TLM, CURRENT, ELRS, LEDS, FLASH_LOG; indoor = 1S,
same without GNSS, MAG_GPS, ESC_TLM and with ELRS fitted but not bound.

## 14. Bandwidth budget

With 6 bytes of framing per frame, at the default rates:

| frame | bytes × Hz | B/s |
|---|---|---|
| STATE (20 Hz, app default) | 77 × 20 | 1540 |
| STATUS | 68 × 10 | 680 |
| FLIGHT | 31 × 10 | 310 |
| NAV | 37 × 5 | 185 |
| MOTORS (quad) | 23 × 5 | 115 |
| CHECKS (13 items, disarmed) | 60 × 2 | 120 |
| POWER | 19 × 5 | 95 |
| SYSTEM | 37 × 2 | 74 |
| CAPS | 45 × 0.2 | 9 |
| **total** | | **≈ 3.1 kB/s** |

Phase 2 measured 57 STATE/s ≈ 4.4 kB/s without loss, so there is margin; at
50 Hz STATE the total is ≈ 5.4 kB/s and STATE is the first to be thinned.
Uplink: RC 11 B × 25 Hz = 275 B/s.

## 15. Suggested firmware structure and phases

Modules (names indicative): `app_link` (CMD queue, seq/ACK cache, app-link
timer, RC store), `tlm_v2` (encoders for 0x05–0x0F, scheduler with the rates
and the TX priority), `params` (table, flash store, defaults), `checks`,
`events` (queue, repeat ×3), `calib_mgr` (state machine + per-type modules),
`flight_mgr` (arm/disarm, auto actions, failsafes, input arbitration).
Telemetry encoders should be generated from, or tested against,
`src/protocol/messages.ts` (round-trip tests in `protocol.test.ts`).

Suggested order (each step is usable with the app):

1. **Link and identity** – CMD queue, ACK/seq cache, HEARTBEAT, REQUEST, CAPS,
   SYSTEM (CPU, loop, estimator fields), EVENT. *App: connect screen, About,
   Telemetry system cards.*
2. **Parameters** – table, PARAM_GET/SET/SAVE/DEFAULTS/LIST, flash. *App: all
   settings pages.*
3. **Calibrations available today** – ACCEL, LEVEL, GYRO, COMPASS (the
   current hardware: LSM6DSV16X + LIS2MDL). CALIB, CHECKS item 11. *App: 4
   wizards.*
4. **Power and checks** – POWER (once the ADC/current sensor exist), CHECKS,
   BATTERY calibration.
5. **Flight** – FLIGHT, RC, ARM/DISARM/KILL, SET_MODE, app-link failsafe,
   MOTORS, MOTOR_TEST/REVERSE (motors are disabled today: keep MOTOR_TEST
   behind the props-off magic and a compile switch).
6. **Automatic flight** – TAKEOFF/LAND/HOLD (needs altitude: baro + ToF).
7. **Outdoor** – NAV with GNSS, home, RTH, geofence, GPS compass.
8. **ELRS** – input arbitration, radio failsafe, STICKS calibration.

Until a feature exists, report it honestly: sensor bit 0 in CAPS, N/A in
CHECKS, `0xFF`/`0xFFFF` fields, `UNSUPPORTED` ACKs. The app is built for that.

## 16. Acceptance tests

Run the app (`npm run dev`, Chrome/Edge on a PC with Bluetooth, or the
Android/iOS build) against the board, and compare each behaviour with the
simulator (Connect › Simulator).

1. Connect: the device appears as `ACw…`; CAPS name and fw show in the device
   card within 1 s; the pre-flight list matches CHECKS.
2. Repeated command: send ARM twice with the same seq (e.g. by dropping the
   first ACK) → one arm, two identical ACKs.
3. Every opcode of §5 with a bad payload → `INVALID`; unknown op → `UNSUPPORTED`.
4. Settings: change takeoff altitude → PARAM echo, "not saved" bar; Save →
   EVENT 60, bar disappears; power-cycle → value kept.
5. App link: arm and take off (or simulate in-air flag), close the app → after
   1 s fsAppShort, after fsHoverTime (5 s) fsAppLong + EVENT 20.
6. ARM rules: throttle stick up in ANGLE → `THROTTLE_NOT_LOW`; a FAIL check
   with armRequireChecks=1 → `CHECKS_FAILING`.
7. Takeoff to 1.0 m, hold, land, auto-disarm after 2 s; events 3, 4, 2.
8. Each calibration wizard runs start to Save on PC and on a phone, and Abort
   leaves the previous values in place.
9. Motor test: rejected when armed or without the `P` magic; stops after 2 s,
   on abort and on link loss.
10. Indoor CAPS (no GNSS): RTH button absent, RTH command → `NO_GPS`,
    failsafe "RTH" executes "land".
11. 10 minutes connected at 20 Hz STATE: STATUS.bleDrop stays 0, no CRC errors
    in the app (Settings › Connection).
12. Watchdog independence (§6): stall the BLE thread on the drone with a debug
    flag while in flight state (props off) → fsAppShort after 1 s, fsAppLong
    and EVENT 20 after fsHoverTime, exactly as when the phone is switched off.

## 17. Out of scope and open points

- **Indoor flight over Bluetooth only** (no ELRS receiver, owner decision of
  2026-12-24): requirements for the app and the firmware, with the acceptance
  tests, in [`HANDOVER_INDOOR.md`](HANDOVER_INDOOR.md). To do on both sides
  before the first free indoor flight.
- **Firmware update** – done in firmware 0.46.0 (STM32H743 boards) with the
  commands `0x60`–`0x64` and the frame `0x12`, over BLE and USB; app:
  `#/firmware`, `src/fwupdate/`. Still open: the list of the releases, and the
  update from inside the app without a file.
- **USB as a flight link** – by design never (ADR 0009): from firmware 0.6.0
  USB is a ground link (§5.2). App side still to do: a `Drone` over Web
  Serial for telemetry, settings and calibrations with the flight controls
  hidden. **Wi-Fi** bridge: not available yet. The frames are
  transport-independent.
- **Older logs over BLE** – only the last flight (a full flash over BLE would
  take about half an hour); the whole memory goes over USB.
- **Wall-clock time in the logs** – done in firmware 0.6.0: SET_TIME (§5,
  §5.1). Logs written before the first connection since power-on have no
  date.
- **STREAM_RATES** is defined but the app UI does not send it yet. **MOTOR_REMAP** is replaced by the parameters 112–119.
- **Open point for the firmware owner:** if a field cannot be produced with
  the planned hardware, keep its offset and send the n/a value; do not shorten
  frames. Propose changes as a new frame type or by appending fields at the end
  (the app decoders read only the bytes they know, so appended bytes are
  backward compatible).
