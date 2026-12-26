# Indoor flight over Bluetooth only: handover to the app and the firmware

**Author:** Andrea Cirillo (ACwing) · **Date:** 2026-12-24 · **For:** the agents that own ACwing Pilot (app) and the flight-controller firmware
**Extends:** `HANDOVER_FW.md` of ACwing Pilot (protocol 2), sections 6, 7, 8, 11 and 16. App code read at commit d74609b.

## 1. Decision and what it costs

The indoor drone flies **without an ELRS receiver**. Phone, app and Bluetooth carry both the control and the kill command. A second phone as a kill switch was considered and rejected (owner, 2026-12-24).

There is then no second way to stop the motors when the phone fails. The drone must therefore make itself safe, and the app must never leave without telling it. Rules for both sides:

1. **The drone never needs the phone to become safe.** Every timer runs on the H7, in the control loop.
2. **The app never disappears silently.** It sends LAND before the system suspends it.
3. **Control is never given back by itself.** After an interruption the pilot takes it again with a deliberate action.

**Owner decisions, 2026-12-25**

| Topic | Decision |
|---|---|
| Motors after a processor failure | the 0.5 s time-out of the stock AM32 firmware is accepted (F6); it was 0.3 s |
| Arming without a ToF height sensor | refused indoors (F11) |
| ACRO, hand launch, flip | refused indoors (F11) |
| KILL | two buttons, one beside each stick (A6) |
| Weak link colour | the orange already in the palette, no new yellow (A8) |
| Development board | NUCLEO-H753ZI |
| Motor output, Mech B1 | 90 % at most, 80 % for the first flights (F12) |

Residual risk, accepted: with the phone dead the drone reacts after 1 s and lands. From 2 m this takes about 5 s more (0.7 m/s, then 0.3 m/s below 1 m), with the propellers turning.

## 2. What the app did when this was written

| Fact in the code | Consequence |
|---|---|
| No wake lock, no page-visibility or app-state handling anywhere in `src/` | the screen locks in flight; the RC timer (`setInterval`, 40 ms) slows down or stops |
| `send()` rejects while the link is `reconnecting` | a KILL pressed in those 5 s is lost |
| KILL uses the normal command path: a write with response, repeated after 600 ms, 3 attempts | it waits behind other writes; one lost packet costs 0.6 s |
| KILL = 2 s hold, plus a confirmation when `killConfirm` is on | 3 s or more before the motors stop |
| After a reconnection the session starts again and RC flows at once | the old stick position can act again |

On iOS a suspended app can keep its Bluetooth connection open. The drone must not wait for a disconnection.

## 3. Cases and required reaction

| # | Case | App | Drone |
|---|---|---|---|
| 1 | Screen timeout | wake lock from the pre-flight page to disarm: it must not happen | – |
| 2 | Lock button | background: neutral sticks, then LAND | LAND; if nothing arrives, silence timers |
| 3 | Incoming call, banner only | `inactive`: neutral sticks, HOLD; nothing if the app keeps the touches | HOLD |
| 4 | Call answered, or full-screen call | background: LAND | LAND |
| 5 | Other app, home gesture | background: LAND | LAND |
| 6 | Notification or control centre pulled down | `inactive`: HOLD; page returns: pilot taps **Resume** | HOLD |
| 7 | App crash, phone off, phone battery empty | – | 0.25 s neutral, 1 s land |
| 8 | Out of range, interference | banner; KILL stays armed (A5) | as 7 |
| 9 | Bluetooth switched off | banner | as 7 |
| 10 | App user interface frozen, Bluetooth alive | RC must stop when the page does not draw (A4) | as 7 |
| 11 | Bluetooth module of the drone stalls or resets | – | as 7, plus restart of the module (F4) |
| 12 | Drone hits something, or is grabbed | – | motors off (F5) |

## 4. Requirements for the app

- **A1 – Wake lock.** Held from the pre-flight page until disarm, and requested again when the page returns. Native plugin on iOS and Android, Screen Wake Lock API in the browser. **If it cannot be obtained, ARM is disabled** and the reason is shown.
  - **Done** (`src/preflight/screenKeeper.ts`), to be tested on phones. ARM is disabled indoors only; the lock is asked for with every drone. Bluefy has no Wake Lock API: no indoor arming there. The native apps use the KeepAwake plugin.
- **A2 – Life cycle.** One module (`src/link/flightGuard.ts`) listens to the native app state and to `visibilitychange` / `pagehide`.
  - `inactive`: sticks to neutral, then HOLD.
  - `hidden` or `background`, in air: sticks to neutral, then LAND, sent first in the queue, 3 times, 40 ms apart, without waiting for the ACK. RC and HEARTBEAT then **stop**: silence is the back-up.
  - on the ground and armed: DISARM.
  - **Done for page events** (`src/link/flightGuard.ts`, `appLife.ts`), indoors. **Outdoors** (owner, 2026-12-25): in both states neutral sticks and HOLD at once, then the failsafe set in the drone; the sticks give control back. LAND goes out before the neutral RC, because the phone may stop the page right after the event. Nothing is sent with the ELRS radio in control: the firmware executes LAND, HOLD and DISARM of the app even then.
  - **Native apps, done** (`appLife.ts`, `@capacitor/app`), to be tested on phones. When the app loses the screen or the touches: HOLD, indoors too (confirmed by the owner, 2026-12-25), and LAND if it is still covered after `fsHoverTime` (owner, same day: a failsafe hover is temporary). In the background: indoors LAND, then silence. iOS: `willResignActive`, then `didEnterBackground`. Android: `onPause` or loss of the focus, then `onStop`. HOLD is sent three times, as outdoors, because one that overtakes the neutral sticks is cancelled by the drone.
  - **What each system leaves after that moment.** iOS: the page runs normally until the background; after it Apple grants a few seconds, without a promise for the web view. Android: `onPause` does not stop the page; after `onStop` its timers may be slowed to one a second, so the two repetitions may come late, not the first order. If no LAND gets out, the silence does: the drone lands after 1 s (firmware 0.20.0). The Bluetooth stacks take the write from the app and send it on their own. That the frame is really on the air is proven only by the drone: tests 2 to 5.
  - **Needs firmware 0.20.0 (F8).** Up to 0.19, with `fsAppShort` = 0, the short failsafe replaces the LAND of the app with a HOLD after 1 s of silence and the drone lands again at 3 s: test 5 cannot pass.
- **A3 – Return.** RC does not restart by itself. The cockpit shows what the drone is doing and a **Resume control** button; the first RC frame after it has centred sticks. The same applies after a reconnection.
  - **Done** (`src/link/controlLease.ts`, `src/ui/ResumePanel.tsx`), indoors only. Resume = SET_MODE with the mode in FLIGHT, then RC after its ACK. It works with the firmware of today and with F8 (the simulator tests both, `SimDrone.landKept`). Outdoors RC is back with the link.
- **A4 – No blind RC.** An RC frame is sent only if the page has drawn within the last 200 ms and the stick values are younger than 100 ms. Never send RC from a background task.
- **A5 – KILL path.** Its own path, ahead of every queued write: write without response, every 40 ms, until the ACK or DISARMED, for up to 5 s. Pressed while the link is down, it stays pending and is **the first frame** after the reconnection. A pending kill older than 10 s is dropped with a message.
  - **Done** (`src/link/killSwitch.ts`, `writeLane.ts`). One KILL keeps one seq, so the ACK cache of the firmware answers its repetitions without executing them. It takes a new seq after an answer that is not OK (the cache would repeat BUSY for ever) and on a new link. After the ACK no KILL is written any more, and while it is active no ARM, TAKEOFF, LAUNCH, FLIP or MOTOR_TEST is. The link keeps the order of the writes, so a late KILL cannot stop a drone armed again.
  - **Firmware, H7, done** (`bridge_fc.c`): the bridge repeats a KILL until `KILL_ACK`; a generation already taken is acknowledged but not latched again, so a lost `KILL_ACK` cannot stop a drone armed again.
- **A6 – KILL button.** Always visible in flight, at least 64 × 64 px, reachable with the left and the right thumb, never under a dialog: two buttons, one beside each stick. Indoors (`flightArea`, F11): 0.5 s hold, no confirmation. Outdoors today's rule.
  - **Done** (`src/ui/KillOverlay.tsx`, `KillButton.tsx`; rule in `src/link/killRule.ts`): in a bar at the bottom on the other pages and with the phone upright.
- **A7 – Pre-flight page, indoor.** Phone battery above 20 % (ARM refused below 10 %, LAND at 5 %); 5 s link test with no gap above 0.25 s; reminder to switch on Do Not Disturb; `fsAppShort` and `fsAppLong` equal to *land*.
  - **Done** (`src/preflight/`). Below 20 % the pilot may accept a short flight. The native apps read it with `@capacitor/device`. Where the browser does not tell its battery (Safari, Firefox) the pilot confirms it, and there is no LAND at 5 %. LAND at 5 % is not sent while charging, with the ELRS radio in control or during a KILL.
- **A8 – Link quality in flight.** Longest gap between FLIGHT frames in the last 5 s. Orange (the warning colour of the palette) above 0.25 s, red above 0.5 s with sound and vibration.
  - **Done** (`src/link/linkQuality.ts`, `src/ui/LinkBadge.tsx`), indoor drones only. A state ends 2 s after its gap has left the 5 s window.
- **A9 – Browser.** A browser tab gives fewer guarantees than the native app. Indoor flight with propellers is for the native app; in the browser the page says so and asks for a confirmation.
  - **Done** as a confirmation, once for each connection. **Open, for the owner:** confirmation or block.

A background Bluetooth mode is **not** the answer: it would keep a link that nobody is watching.

## 5. Requirements for the firmware

- **F1 – Silence timers**, H7 control loop, hardware time base: 0.25 s neutral sticks, 1 s `fsAppShort`, `fsHoverTime` (5 s, was 3 s) `fsAppLong`. Only frames that come **from the phone** restart them.
  - **Done, indoors** (`control/land_lock.c`, firmware 0.20.0): in the air, after 1 s without a command frame the drone lands, whatever `fsAppShort` and `fsAppLong` say and whatever it was doing. These two parameters count outdoors only. A Bluetooth disconnection counts as 1 s, as before. With an ELRS radio in control the app link does not count: `fsRadio` decides, as before.
- **F2 – Defaults for `model` = INDOOR.** `fsAppShort` = 1 (land), `fsAppLong` = 1 (land), `gfCeiling` = 2.0 m. `fsAppShort` = 0 is refused until the flow hold is proven in flight.
  - The two failsafe parameters are not needed indoors any more (F1). The 2 m/s and `gfCeiling` limits follow `flightArea` (0.20.0). The default of `gfCeiling` is 2.0 m since firmware 0.24.1; a board with saved settings keeps its own value (2.5 m if it was never changed): set it once in the app. The pre-flight page (A7) asks for them only with an older firmware, because changing them there changed the outdoor hover (`src/link/landsAlone.ts`, version from CAPS).
- **F3 – Bridge STM32WB5MMG ↔ H7** (USART3).
  - The bridge never creates or repeats RC or HEARTBEAT.
  - RC is not queued: a new frame replaces the old one, and a frame older than 100 ms is dropped.
  - A frame held before the bridge can take its time (phone, radio) is found by the flight MCU from the time that the app
    writes in it: dropped above 250 ms (firmware 0.26.0, `HANDOVER_FW.md` §6).
  - KILL goes to the H7 ahead of everything else.
  - A CRC and a counter on every serial frame.
  - **Bridge written** (`05 - BRIDGE_FW`), not run on hardware. The serial port of the H7 is still to do.
- **F4 – Bridge supervision.** The bridge sends its own heartbeat at 10 Hz, which does **not** count for F1. Missing for 0.5 s: the H7 resets it with `WB_NRST`, at most once every 3 s, while the landing goes on. Arming needs a healthy bridge.
  - **Done in code, not on hardware** (`04 - FC_H7_FW/app/bridge_app.c`, firmware 0.25.0): refusal `25` NO_BRIDGE, EVENT 49 `BRIDGE_RESET`. The H7 cannot arm at all yet, so today it answers MOTORS_DISABLED.
- **F5 – Crash and grab detection** (firmware 0.19.0, done; thresholds from simulation, to be tuned from logs). Motors off and disarm when one of these holds without a break: tilt above 70° for 0.4 s; the drone does not turn back although the control pushes, 15° or more from the wanted attitude, for 0.5 s; yaw rate above 15 rad/s for 0.5 s. Outdoors 1.5 s for each; less than 0.5 m above the floor the short times (firmware 0.31.0). On the floor after a flight, pushing without leaving it: 0.5 s (firmware 0.31.0). Off during ACRO, LAUNCH and FLIP. A drone held level by hand is not detected: use KILL.
- **F6 – Motors.** The ESC must stop when DShot frames stop. Measure the time on the bench; required: 0.5 s at most, the time-out of the stock AM32 firmware (it was 0.3 s; changed by the owner on 2026-12-25).
- **F7 – LAND without height sensor.** Open-loop descent as today; limit it to 8 s indoors, then motors off.
  - **Done** (0.20.0; hover thrust corrected with the accelerometer in 0.23.0). In simulation, from 2.5 m, the drone is on the floor after 2.4 s at 2.6 m/s with the right hover thrust, and after 4.7 s at 3.4 m/s with a true hover 30 % below the estimate. Up to 0.21 it climbed to the ceiling when the true hover was 14 % or more below the estimate, and fell from there. Not yet checked on hardware.
- **F8 – Control given back.** After a LAND caused by silence or by the app, only SET_MODE, TAKEOFF or KILL change the state. RC alone does not.
  - **Done, indoors** (0.20.0). HOLD and RTH get `REJECTED / NONE`, the sticks do nothing. DISARM as before: refused in the air, accepted on the floor. The rule holds after the touchdown too: the sticks do not start the motors again.
- **F9 – Heading.** Indoors the magnetometer is not fused in flight.
  - **Done** (firmware 0.21.0), from ARM to DISARM with the indoor rules of the arming. The heading then runs on the gyro and drifts, some degrees in 5 to 10 minutes. The position hold and the sticks do not need a right heading, only one that does not swing. ARM with the drone at rest for at least 1 s: the gyro bias is measured there.
- **F11 – Indoor rules** (`flightArea`, firmware 0.18.0, done). Indoors the drone refuses ACRO, hand launch and flip, and arms only when the ToF answers. Automatic setting: indoor when no GNSS board is found. The rules of the arming stay until the disarm.
- **F10 – Record** for each flight: longest app gap, number of gaps above 0.25 s, bridge resets, reason of the last landing.
  - **Done** (`control/flight_rec.c`, firmware 0.24.0): EVENT 48 `FLIGHT_RECORD` at every disarm, in the app and in the flight log. The bridge resets are counted on the H7 (firmware 0.25.0), 0 on the WB55. Test 1 can be read from it.
- **F13 – Nobody at the sticks, or no height** (firmware 0.28.0, done). The app sends HEARTBEAT but no RC in the air for 0.5 s: hover, and LAND after `fsHoverTime`; the sticks give control back during the hover. The ToF without a reading for 2 s: LAND, and `gfCeiling` holds from the floor seen last. When the cockpit closes in flight the app sends one neutral RC frame.

- **F12 – Motor output limit, Mech B1** (owner, 2026-12-25). Indoors and outdoors: **`motorMax` = 0.90** of the ESC throttle; **0.80 for the first flights**, until step 9 of `ACwing_B1_electronics_reply_and_plan.md` has passed (10 hovers of 60 s). New parameter, free id for the firmware owner; default 0.80, so that a reset of the settings is safe. Brushed frames keep 1.0.
  - **Done** (firmware 0.30.0, parameter 82), with the frame profile that sets it (parameter 110). In simulation the command never exceeds the limit from 3.3 to 4.35 V per cell, and the roll torque is kept. The current on the bench is still to be measured.
  - Reason: the XT30 battery plug is rated 15 A continuous and 30 A peak. Four motors take 34 A at full throttle, 27.6 A at 0.90, 21.9 A at 0.80 (maker's table, 4S, 16.8 V; nothing measured).
  - **Limit inside the mixer, not by clipping its result:** the ceiling of the thrust per motor replaces the 1.0 in `mixer_quadx()` (`room` and `hi`), so that roll and pitch keep their priority at full throttle. Ceiling = thrust curve at `motorMax / max(1, batt_k)`. That holds the limit on a sagging pack and on a LiHV pack above 4.2 V per cell. `mixer_direct()` needs the same limit.
  - Idle: `P_MOTOR_IDLE` = 0.05 is right for this frame, about 17 g and 6000 rpm per motor [calculated]. Do not go lower: at 4200 rpm the motors excite the GPS arches (about 70 Hz). Check it with the eRPM.
  - Frame data for the model, which assumes 3" propellers today: 3.5" propellers, 243 g, 3.43 N per motor, hover thrust 0.17, lever per axis 60 mm, `thrCurve` 0.3–0.4 to start with (from the same table), rotation 188 Hz in hover and up to 430 Hz at 0.90.
  - Accepted when, on the bench with the drone tied down: pack current ≤ 28 A at 0.90 and ≤ 22 A at 0.80 with a full pack; host test: full collective plus full roll never exceeds the limit and keeps the roll torque.

Event codes: `CRASH_STOP` = 47 (CRITICAL, rule and value). To assign (free number, firmware owner): `BRIDGE_RESET` (ERROR, count).

## 6. Acceptance tests

Propellers off, except test 12. Each test 10 times, all must pass.

| # | Test | Pass |
|---|---|---|
| 1 | Armed for 10 min without touching the screen | screen on, no gap above 0.25 s |
| 2 | Lock button | LAND starts within 0.3 s |
| 3 | Incoming call, not answered; notifications or control centre pulled down | HOLD within 0.3 s and Resume works; if a call banner does not take the touches: nothing changes, sticks and KILL work |
| 4 | Incoming call, answered | LAND within 0.3 s |
| 5 | Home gesture, app switcher, then back after 2 s | LAND goes on, RC does not restart by itself |
| 6 | App killed by the system; phone switched off | neutral at 0.25 s, LAND at 1 s ± 0.1 s |
| 7 | KILL during a reconnection | motors off within 0.2 s of the link coming back |
| 8 | KILL with the telemetry at 50 Hz | motors off within 0.15 s of the end of the hold |
| 9 | Bluetooth task of the bridge blocked; bridge held in reset | as 6, bridge recovered |
| 10 | Old RC frames held in the bridge for 1 s, then released | those more than 0.25 s old dropped, sticks stay neutral until a fresh one |
| 11 | Drone tilted by hand above 70° | motors off within 0.5 s |
| 12 | Tethered or netted, phone locked at 1 m height | lands and disarms, drift below 1 m |

Phones: at least one iPhone and two Android phones of different makers, because battery savers behave differently.

**Gate:** no free indoor flight before tests 1–11 pass.
