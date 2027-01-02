# Flight core

`App/control/fc_core.c` owns the flight state: arming, modes, automatic
actions (TAKEOFF, LAND, HOLD) and failsafes. It runs **only in the ImuTask**,
at about 250 Hz (`fc_service()`), with the attitude and the
[altitude estimate](../theory/altitude-kf.md) as inputs. It produces the
setpoints for the control loops of phase 3 (`fc_setpoint()`) and a state
snapshot for the AppTask. The module has no HAL and no RTOS, and is
host-tested against a vertical plant ([Testing](testing.md)).

The code is in nine files with one state, `fc` (`fc_int.h`, only for these files):

| File | Content |
|---|---|
| `fc_core.c` | queues, one step (`fc_service()`), snapshot for the other tasks |
| `fc_cmd.c` | commands of the app and of the radio switches, one function each; KILL |
| `fc_arm.c` | conditions to arm, arming, disarming, motor test |
| `fc_sticks.c` | who flies and with which sticks, HOLD cancelled by them |
| `fc_failsafe.c` | app link, sticks, radio, battery, ToF, flow |
| `fc_gnss.c` | home, loss of the GNSS position |
| `fc_home.c` | return to home (`rth.c`), largest distance from it (`dist_fence.c`) |
| `fc_air.c` | lift-off, touchdown, aborted take-off, when the hover thrust can be learned |
| `fc_ref.c` | geofence and reference of the control law |
| `fc_stand.c` | one axis on the tuning stand ([ADR 0030](../decisions/0030-attitude-autotune.md#the-mode-for-the-stand)) |
| `fc_guided.c` | guided mode: moves and turns asked by a program ([ADR 0033](../decisions/0033-guided-mode.md)) |
| `fc_manoeuvre.c` | hand launch, flip, crash detection |

The order of the calls in `fc_service()` is part of the behaviour: a later failsafe sees what an earlier one decided.

```mermaid
flowchart LR
  RC["app_link<br/>RC latest value, silence"] --> CORE
  CMD["core commands<br/>(SPSC from AppTask)"] --> CORE
  VERT["fc_vert_t<br/>h, vz, ToF, flow usable,<br/>flow velocity, yaw"] --> CORE
  GROUND["ground info<br/>(CHECKS ready, calibrating)"] --> CORE
  CORE["fc_core<br/>fc_service()"] --> SP["fc_setpoint()<br/>thrust, angles, rates,<br/>pos_hold"]
  CORE --> SNAP["snapshot (latest value)<br/>FLIGHT, MOTORS"]
  CORE --> EV["results, events<br/>(SPSC to AppTask)"]
  CORE --> HOOK["motors_arm(), motor_test()"]
```

## States

```mermaid
stateDiagram-v2
  [*] --> Disarmed
  Disarmed --> Armed_ground: ARM (rules of §7.1)
  Armed_ground --> Disarmed: DISARM · 10 s without take-off · 3 s of app silence
  Armed_ground --> Takeoff: TAKEOFF (baro or ToF)
  Armed_ground --> Flying: lift-off detected (ACRO, ANGLE)
  Takeoff --> Hold_mode: target reached → ALT_HOLD or POS_HOLD
  Takeoff --> Armed_ground: no lift-off in 6 s (EVENT 8)
  Flying --> Land: LAND, failsafe
  Hold_mode --> Land: LAND, failsafe
  Flying --> Hold: HOLD, short failsafe
  Hold_mode --> Hold: HOLD, short failsafe
  Hold --> Flying: stick > 30 %, link back
  Land --> Landed: touchdown (EVENT 4)
  Flying --> Landed: touchdown, throttle low
  Landed --> Disarmed: autoDisarm s (EVENT 2)
  Landed --> Takeoff: TAKEOFF
  note left of Disarmed
    KILL from any state:
    motors off at once, then disarm
  end note
```

`Takeoff`, `Land` and `Hold` are the `auto` field of FLIGHT; `Hold_mode` is
ALT_HOLD or POS_HOLD with `auto` = NONE; `Flying` is ACRO or ANGLE.

## Arming

ARM is accepted only if every rule of §7.1 of the handover holds:

- the magic `A5 5A` is present;
- the drone is not armed, no calibration is running, and it is on the ground;
- the throttle is low on the active input: ≤ −900 in ACRO/ANGLE, ≤ +100 in
  ALT_HOLD/POS_HOLD, checked only if RC arrived in the last 0.5 s;
- the battery is not in FAIL, and the battery monitor (if the board has one)
  reports a level below CRITICAL and is alive;
- indoors (parameter `flightArea`), a ToF that answers is fitted (`NO_TOF`) and the mode is not ACRO (`INDOOR`);
- CHECKS are `ready` when `armRequireChecks` = 1.

On top of the handover, the core **never arms without a running attitude
estimate**, whatever `armRequireChecks` says. KILL is always executed, in any
state: motors off first, then the ACK, the disarm and EVENT 70.

## Indoor rules

`App/control/indoor_rules.c`, firmware 0.18.0, requirement F11 of `HANDOVER_INDOOR.md`. Indoors the core refuses ACRO,
LAUNCH and FLIP with the reason `INDOOR`, from the app and from the radio, and ARM without a ToF that answers with
`NO_TOF`, also with `armRequireChecks` = 0. A ToF answers when it measures a height or sees the floor below its minimum
range.

| `flightArea` (34) | Rules |
|---|---|
| 0, auto (default) | indoor when no GNSS board is found |
| 1 | indoor |
| 2 | outdoor |

The setting is read at the arming and kept until the disarm. **A bench board without a ToF and without a GNSS board
does not arm until `flightArea` is 2.** The 2 m/s and `gfCeiling` limits follow it since firmware
0.20.0. Before, they applied to every drone with a ToF and no GNSS: such a drone set to outdoor has now only `gfMaxAlt`
and `maxHSpeed`. `gfCeiling` is measured from the floor that the ToF sees; without a reading, from the floor that it saw last, or
from the point of the arming (firmware 0.28.0; before, only `gfMaxAlt` was left).

### Heading indoors

Firmware 0.21.0, requirement F9. From ARM to DISARM with the indoor rules the estimator does not use the magnetometer
(`fc_mag_hold()`, `est_mag_hold()`): steel in floors and furniture turns the field, and a heading that swings in flight
moves the drone. Outdoors nothing changes.

| Moment | What happens |
|---|---|
| ARM, after 1 s or more at rest | the gyro bias is set to the mean gyro at rest. A drone set down on a steel table a short time before has up to 2.8 °/s of wrong bias from the compass, and in flight nothing would correct it |
| ARM, not at rest (held in the hand) | the bias of the filter is kept |
| armed | the heading runs on the gyro; its covariance grows |
| DISARM | the magnetometer counts again. No reset: with the grown covariance the first samples set the heading, tilt unchanged |

Simulated with the production configuration (`heading_test`, **assumed** noise, field turned by 75° by iron):

| Case | Heading |
|---|---|
| 10 min of manoeuvres without the magnetometer | 11° off (1 σ of the filter 8°), tilt within 0.12° |
| 1 min after a bias change of 0.05 °/s (temperature) | 3° off |
| 1 s after DISARM | the compass again within 1°, tilt error below 0.5° all the time |
| 75° wrong at ARM | constant within 1.1° for 60 s |
| before 0.21.0, 1 min above the iron | follows the iron to 75° |

- **A wrong heading does not matter to the position hold.** The flow measures in body axes, and the heading only turns
  the held point into them, so a constant error cancels: the same flight within 2 cm at 75°, 150° and 225°, also with
  0.1 °/s of drift. A heading that swings by 75° in 2 s moves the drone by 2.1 m in the same test.
- The compass rose of the app shows the drifting heading. There is no heading hold, so the drone does not turn.
- The heading uncertainty in CHECKS (item EKF) grows while armed; above 3° it is a warning only.
- The value of the magnetic disturbance keeps its last value from ARM to DISARM.

## Crash and grab detection

`App/control/crash_detect.c`, firmware 0.19.0, requirement F5 of `HANDOVER_INDOOR.md`. When one rule holds without a
break the core stops the motors, disarms (cause 8) and sends EVENT 47 `CRASH_STOP` (CRITICAL, `arg` = rule << 8 | value).

| Rule | Condition | Indoors, or near the floor | Outdoors, away from the floor |
|---|---|---|---|
| 1 tilt | tilt above 70° | 0.4 s | 1.5 s |
| 2 blocked | attitude more than 15° from the wanted one, roll / pitch torque above 0.10 towards it, and the drone turns back slower than 1 rad/s; **or** on the floor after a flight, collective above 1.05 × hover and torque above 0.10 | 0.5 s | 1.5 s |
| 3 spin | yaw rate above 15 rad/s (the fastest command is 6.3 rad/s) | 0.5 s | 1.5 s |

- **Indoors or outdoors** is the `flightArea` rule kept since the arming ([above](#indoor-rules)).
- **Exempt:** ACRO, LAUNCH and FLIP; the times start from zero after them, so a drone that leaves ACRO upside down has
  1.5 s to recover.
- **Rule 2** needs the drone in the air, a collective above 0.3 × hover, and thrust left in the battery: with the
  collective at its limit even a free drone turns back slowly. The torque alone is no criterion: an off-centre
  battery needs it all the time.
- **Near the floor** (`App/control/floor_near.c`, firmware 0.31.0): less than 0.5 m above it. The floor counts only where
  the ToF saw it from 0.15 m or more: dirt on the lens reads "on the floor" at any height and must not shorten the
  times up there. While the drone tumbles the height estimate carries the distance, for 3 s; then, or without a height,
  the long times are back.
- **On the floor, pushing** (firmware 0.31.0): a drone that fell with a propeller blocked may lie level, with the attitude
  asked for, and push for ever. Judged only after it has left the floor, so that a take-off with a `hoverThr` set too low
  is not stopped.
- **Bouncing near the floor** (firmware 0.50.0): a drone with a propeller blocked goes from tilted to pushing to spinning, and no
  condition lasts. After a flight, within 0.5 m of the floor, 0.5 s of any of the three is enough; a break counts back instead of
  starting again. In simulation, from 1.5 m, all motors are off 1.1 to 1.25 s after the propeller stops, 0.7 s of them falling.
  Without it 1.9 s for Mech B1 with its 3.5 inch propellers.
- **Why longer outdoors:** a stop high up is a fall. In simulation, stick reversals at the limits of `maxTilt` and
  `maxYawRate`, with 25 % more weight and 3.4 V per cell, keep the tilt above 70° for up to 0.9 s and recover.
- **Indoors the sticks ask at most 30° and 120°/s**, whatever `maxTilt` and `maxYawRate` say (`indr_limit()`). At 45° the
  same flight with a low battery passes 0.4 s and would be stopped.
- **Not detected:** a drone held level by hand. Without a ToF, one at rest on its feet with a broken propeller. Use KILL.
- **Not a rule:** low specific force with thrust commanded. With motors that give no thrust the drone is already
  falling, and a wrong `hoverThr` or a low battery comes close to the same reading.
- **On the bench**, props off, an armed drone "in the air" that is tilted by hand is stopped as well, and so is one that
  was lifted, put back on the table and given throttle. That is acceptance
  test 11.

The thresholds come from a simulation with the true attitude and an assumed plant for Mech B1 (`crash_test`,
[Tests](testing.md)). They must be checked on flight logs.

## App-link failsafe

The silence is measured from the arrival time of the last CMD frame, which
the BLE thread stores. Stamp and flight core use the same clock, the kernel tick
(`osKernelGetTickCount()`). Up to firmware 0.16.10 the stamp came from
`HAL_GetTick()`, which starts earlier, at `HAL_Init()`: every app-link failsafe
fired late by the start-up time. A stamp more than 20 ms ahead of the core now
counts as a lost link. A GAP disconnection counts as
at least the short silence, so it can only make the failsafe start earlier.

### Time of the app

`App/telemetry/app_time.c`, firmware 0.26.0. The time of arrival does not say how long a frame has waited in the phone or
in the radio. A phone that releases one second of old frames would restart the timers and move the drone with old
sticks. So the app writes its own time in RC and HEARTBEAT: one byte, steps of 10 ms, round again after 2.55 s.

The two clocks are never compared. Only differences count: `delay = previous delay + time between the arrivals - time
between the frames`. It never goes below zero: the fastest frame of the connection is the reference.

| Delay | Effect |
|---|---|
| up to 250 ms | the delay is taken off the arrival time. A link 150 ms late still flies, and the neutral sticks and the failsafes come at the true age of the sticks |
| more than 250 ms | the frame is dropped: no sticks, no timer restarted |
| no time in the frame (older app) | arrival time only, as before |

- **Commands are not touched**: their byte is the seq. A late KILL or LAND is always executed.
- The reference moves by 0.5 ms per second, for the drift of the two clocks.
- A new connection starts again. A clock of the app that stood still looks like a delay: in flight it is never
  forgiven (failsafe), and disarmed it is learned again after 3 s. The app moves its clock forward after the phone has slept.
- **Not seen:** a delay that is there from the first frame of the connection on; after a silence, a delay near a multiple
  of 2.55 s (15 % of the values in `app_time_test`). The failsafe has started by then.

```mermaid
gantt
  title Outdoors: app silent while in the air (fsAppShort = HOLD, fsAppLong = land without GNSS)
  dateFormat  x
  axisFormat  %S s
  tickInterval 1second
  section RC
  last RC values used        :done, 0, 250
  neutral sticks (RC stale)  :active, 250, 8000
  section Action
  flying normally            :done, 0, 1000
  HOLD (short failsafe)      :crit, 1000, 5000
  LAND + EVENT 20 (long)     :crit, 5000, 8000
```

| Silence | Effect |
|---|---|
| > 0.25 s | RC stale: neutral sticks (level, no yaw rate, hold the height in the hold modes; ACRO / ANGLE keep the last collective in the air and go to idle on the ground) |
| > 1 s | **short** failsafe (`fsAppShort`): HOLD (0) or LAND (1); FLIGHT.failsafe bit APP_LINK |
| > `fsHoverTime` (5 s) | **long** failsafe (`fsAppLong`): RTH (only with GNSS and home, else LAND) or LAND; EVENT 20, ERROR |
| < 0.5 s again | link back: the failsafe bit clears; a short HOLD gives control back, a long action is kept until the pilot changes mode |
| > 3 s on the ground, armed | disarm |

The table is the one of the outdoors. A long action was given only once until a SET_MODE or a disarm: after a second
loss of the link the drone hovered until the battery was low. Since firmware 0.20.0 every new loss has its long action.

### A failsafe hover is temporary

`App/control/hover_timeout.c`, firmware 0.22.0. The hover gives the link time to come back; after `fsHoverTime` (2 to 30 s,
counted from the last frame) the drone lands by itself, or returns if `fsAppLong` says so and it can.

| Hover because of | Ends with |
|---|---|
| app silent, outdoors (`fsAppShort` = 0) | `fsAppLong`: LAND or RTH |
| radio lost (`fsRadio` = 0), indoors too | LAND |
| app covered, link up | LAND ordered by the app (`flightGuard.ts`) |
| no sticks from the app, link up ([below](#no-sticks-with-the-link-up)) | LAND |
| pilot (HOLD), link up | no limit: the pilot has the controls |

A LAND or a return that runs is not replaced: before, outdoors, 1 s of silence turned a LAND of the pilot into a hover.

### No sticks with the link up

`App/control/rc_gone.c`, firmware 0.28.0. The app-link failsafe counts any frame. An app that sends HEARTBEAT but no RC
(cockpit left for another page, for instance) looked healthy, and in ACRO / ANGLE the drone kept the last collective
without end: in simulation it climbed or fell for as long as the page stayed there.

| Time from the last RC, in the air, app in control, no automatic action | Effect |
|---|---|
| 0.25 s | stale: neutral sticks, as above |
| 0.5 s | HOLD, EVENT 53 (`arg` = HOLD) |
| RC again during this hover | the pilot flies again |
| `fsHoverTime` (5 s) | LAND, EVENT 53 (`arg` = LAND) |

- A HOLD ordered by the pilot still has no limit. An automatic take-off is flown to its end, then the time starts.
- If the app falls silent altogether, its own failsafe acts and this one waits.
- The app sends one neutral RC frame when the cockpit closes (`Drone.closeSticks`), so the 0.5 s are flown with the
  collective at the hover. **Opening the settings in flight therefore starts a hover, and a landing after 5 s.**

### ToF lost indoors

`App/control/tof_watch.c`, firmware 0.28.0. Indoors the drone does not arm without a ToF, but until 0.27 nothing happened when
it was lost in flight: the ceiling became `gfMaxAlt` (above the real one) and the height was the one of the barometer alone.

- The floor stays where the ToF saw it last: `gfCeiling` still holds, with the drift of the barometer as its error. In
  simulation, stick up at 1 m/s: 2.56 m reached with `gfCeiling` = 2 m, 2.38 m with the ToF working.
- Without a reading for 2 s the drone lands, EVENT 54. A covered lens is "no reading" too, since firmware 0.50.5. Shorter gaps (dark or shiny floor) do nothing. Outdoors the
  barometer is enough.

### Indoors: the landing is not given back

`App/control/land_lock.c`, firmware 0.20.0, requirements F1, F7 and F8 of `HANDOVER_INDOOR.md`. It acts with the indoor
rules of the arming.

```mermaid
stateDiagram-v2
  Free --> Locked: LAND from the app
  Free --> Locked: 1 s without the app, in the air (LAND)
  Locked --> Free: SET_MODE accepted
  Locked --> Free: TAKEOFF accepted (on the floor)
  Locked --> Free: disarm (KILL, DISARM on the floor, automatic)
```

| Event while locked | Effect |
|---|---|
| link back, sticks | the landing goes on |
| HOLD, RTH | `REJECTED / NONE` |
| 1 s or 3 s of silence | still LAND; EVENT 20 at 3 s |
| radio in control and lost (`fsRadio`) | still LAND |
| touchdown | idle; the stick at the bottom does not free the motors; lifted off again, it lands again |

- `fsAppShort` and `fsAppLong` do not count indoors.
- A LAND of the battery, of the lost flow or of the radio is not locked by itself: it ends as before.
- With an ELRS radio in control the silence of the app does nothing and `fsRadio` decides, as outdoors.

The motor test stops on any other command, at its timeout, or when the
silence exceeds 1 s.

### Record of the flight

`App/control/flight_rec.c`, firmware 0.24.0, requirement F10. At every disarm, just before DISARMED, the core sends EVENT 48
`FLIGHT_RECORD` (INFO). It covers the time from ARM to DISARM:

| Bits of `arg` | Value |
|---|---|
| 0–15 | longest silence of the phone, ms (saturates at 65535) |
| 16–23 | number of silences above 0.25 s |
| 24–27 | why the last landing began: 0 none, 1 put down with the stick, 2 LAND or RTH ordered, 3 app silent, 4 radio failsafe, 5 battery, 6 optical flow lost, 7 launch or flip not recovered, 8 ToF lost indoors, 9 no sticks from the app, 10 ESC lost, 11 motor lost, 12 GPS lost, 13 largest distance (return) |
| 28–30 | resets of the Bluetooth bridge in this flight |

- The first cause counts: a LAND ordered by the pilot stays "ordered" when the phone falls silent after it.
- With the radio in control the silence of the phone does not count.
- Between two frames at 25 Hz the silence is 40 ms, so a perfect link gives about 40 ms. With the app closed on
  purpose outdoors, that silence is in the record too.
- The event is in the [flight log](logging.md), also when the phone was gone at the disarm. The app lists it under Telemetry
  and in the log viewer; it shows a message only after a flight with a gap.

### Bluetooth bridge

Firmware 0.25.0, for boards where Bluetooth is on a [second MCU](bridge-link.md). The board gives the core three things.

| Given | Effect |
|---|---|
| `board_refusal(op)` | a reason other than 0 refuses ARM, LAUNCH, TAKEOFF and MOTOR_TEST. `25` NO_BRIDGE: the bridge does not answer. On the H7 also `CHECKS_FAILING`: the ESCs are not ready. It never disarms: in flight only the silence of the phone counts |
| `kill_take()` | a KILL seen where the frame arrives (receive interrupt of the link) is executed at this step (≤ 4 ms), without waiting for the command queue |
| `fc_bridge_resets()` | EVENT 49 `BRIDGE_RESET` (ERROR) at every change, and the record above |

A KILL that overtakes the queue leaves older commands in it. So ARM, TAKEOFF, LAUNCH, FLIP and MOTOR_TEST are refused until the
same KILL comes out of the queue, or for 1 s if it was lost there. The app repeats an unacknowledged KILL: within 1 s, with
nothing armed since, it is not a new event.

## Manual collective (ACRO / ANGLE)

The throttle stick is the collective: bottom 0, **centre = hover**, top 1. The
hover is learned in steady flight (`learn_hover()`, |vz| < 0.15 m/s, 3 s) and
used wherever the core changes who flies the collective, so there is no thrust
jump: entering the altitude loop resets its integrator to the learned hover,
and the app centres the stick when it switches to ACRO / ANGLE in the air.

| Situation | Collective |
|---|---|
| ACRO / ANGLE, pilot | stick → 0 … hover … 1; above the ceiling limited by the vertical loop (climb ≤ √(2·2.5·d)), EVENT 23 |
| touched down (any mode) | idle until disarm or until the stick has been at the bottom |
| no altitude estimate, HOLD / failsafe hover | learned hover, open loop |
| no altitude estimate, LAND / RTH | ramp to 0.85 × hover in 1 s (indoors a hover corrected with the accelerometer), then LANDED and motors off after 20 s (8 s indoors) |
| no altitude estimate, ALT_HOLD / POS_HOLD, pilot | hover × (1 ± 0.15 · stick) |
| height lost in TAKEOFF before the lift-off (less than 0.15 m up) | aborted, EVENT 8, idle: from a few cm up the drone drops (simulated: at most 0.18 m, 1.6 m/s). Idle until the stick has been at the bottom, also in ACRO / ANGLE (firmware 0.23.1) |

Without an altitude estimate, *in air* comes from the collective (> 0.8 ×
hover for 0.3 s) and *touchdown* from the stick at the bottom for 1 s (20 s in the
hold modes, where the stick down is only a descent), so the
in-air failsafes work and the 10 s no-take-off auto-disarm cannot stop the
motors in flight. At the end of an open-loop LAND nothing tells whether
the drone is on the floor, so the core disarms instead of idling on. The time
is 20 s outdoors, where the drone may be high above a field, and 8 s with the
indoor rules (firmware 0.20.0).

Indoors the hover thrust of this descent is corrected with the accelerometer (firmware 0.23.0,
`hover_track_descent()`): the collective over the specific force it gives is the true hover thrust, low-passed with
0.25 s. The value starts at the estimate, never goes above it and never below 0.65 × of it. So the drone never gets more
thrust than before, and a hover estimate that is too high does not make it climb. Against the ceiling the measured
force is the weight, the value falls and the drone comes down.

Landing without a height, `land_test -v`, simulated at a hover of 0.195 (Mech B1, **assumed** plant; the bench vehicle
gives the same within 0.02 s and 0.02 m/s), time to the floor and speed there. "Before" is 0.20.0, no ceiling in the plant:

| True hover / estimate | from 1.0 m | before | from 2.5 m | before |
|---|---|---|---|---|
| 1.30 | 0.9 s, 2.2 m/s | the same | 1.4 s, 3.5 m/s | the same |
| 1.00 | 1.7 s, 1.6 m/s | 1.7 s, 1.5 m/s | 2.4 s, 2.6 m/s | 2.5 s, 2.2 m/s |
| 0.90 | 2.2 s, 1.8 m/s | 3.9 s, 0.9 m/s | 2.9 s, 2.7 m/s | 5.3 s, 1.2 m/s |
| 0.85 | 2.6 s, 1.9 m/s | motors stop at 3.9 m | 3.2 s, 2.8 m/s | motors stop at 5.5 m |
| 0.80 | 3.0 s, 2.2 m/s | climbs | 3.6 s, 3.0 m/s | climbs |
| 0.70 | 4.2 s, 2.8 m/s | climbs | 4.7 s, 3.4 m/s | climbs |

The price is a faster contact when the estimate is right or up to 13 % too high; a drone that climbs to a ceiling of
2.5 m falls from there at 7 m/s. An accelerometer that is wrong by 1 m/s² still gives a landing (at most 3.5 m/s from
2.5 m). A softer factor for the corrected value (0.88 or 0.90) lands 0.2 … 0.3 m/s slower, but with an accelerometer that
reads 1 m/s² too low the drone goes to the ceiling again. Outdoors nothing is corrected.

Outdoors an open-loop descent needs a good hover thrust. In the host plant it reaches
the floor from 1.75 m with a hover value from 30 % too low (3.2 m/s) to 15 %
too high (0.6 m/s); at 20 % too high it climbs. In the host flights that
had a height the estimate is within 1 %; without any height sensor it is the parameter
`hoverThr`, which must be right.

The estimate stops being valid when neither the baro nor the ToF gave a
sample for 300 ms ([Altitude Kalman filter](../theory/altitude-kf.md#validity)). When
it comes back in a hold mode the drone holds the height where it is then.
HOLD is cancelled by yaw / pitch / roll beyond 30 % or by the
throttle moved 30 % from where it was when HOLD began.

## Battery failsafe

The BattTask signals every change of the battery level; the core decides.
CRITICAL in the air → LAND (RTH with `battCritAct` = 2, GNSS and home), FLIGHT.failsafe bit 2,
EVENT 31 then 22, the pilot can take over; EMERGENCY → LAND locked until
disarm, only KILL overrides; a silent BattTask → EVENT 33 and no arming. While
the battery failsafe lands the drone, an app-link loss is only flagged. The
details are in [Battery and failsafes](battery.md#failsafes).

## ESC failsafe

Firmware 0.33.0, X8 and octo X only: one of the two ESCs stops, the drone lands at once on the other. No hover before it, owner decision:
half the motors carry the whole weight and heat up. SET_MODE, HOLD, RTH and TAKEOFF are refused; KILL and DISARM work. The
detection and the mixer are in [Control](control.md#loss-of-one-esc). It does not act on the ground, in a hand launch or in a flip.

## TAKEOFF, LAND, HOLD

- **TAKEOFF** needs `BARO` or `TOF` in CAPS (else `UNSUPPORTED/SENSOR_MISSING`),
  an altitude estimate that is ready, and the drone armed and on the ground.
  - The target is `alt` (0 = `takeoffAlt`), clamped to 0.5…3 m and below the
    ceiling.
  - The drone counts as in the air from the ACK on, as in the simulator.
  - Thrust ramps up from idle until lift-off (0.15 m above the ground level).
    The climb is then limited to 0.6 m/s.
  - **From a slope** (firmware 0.50.5): until the lift-off the drone keeps the roll and pitch that the ground gives it, up to
    20°. Before, the rate loops asked for a level drone that could not move, wound up, and threw it to the other side: 27° from
    a slope of 5° in simulation.
  - HOLD, or the short failsafe, before the lift-off does not stop the take-off: it ends in a hover, or is aborted after 6 s.
- **Lift-off without TAKEOFF** is seen from the height only in ACRO and ANGLE, where the stick gives the thrust. In a hold mode
  the motors stay at idle, also if a hand lifts the armed drone or the barometer drifts (firmware 0.50.5). Before, the height
  loop then ran the motors at hover thrust in the hand.
- **SET_MODE** is refused while LAUNCH waits or throws and during a FLIP (firmware 0.50.5). HOLD, LAND, DISARM and KILL work.
  - At the target: `auto` = NONE and mode = POS_HOLD or ALT_HOLD, with
    EVENT 5. The throttle stick is ignored; pitch, roll and yaw are honoured.
  - **No lift-off within 6 s** (props off, motors not built, a stuck drone):
    the takeoff is aborted with EVENT 8 "Takeoff aborted: no lift-off" (WARN, a
    firmware extension). The drone stays armed at idle on the ground, and the
    10 s no-takeoff auto-disarm restarts.
- **A floor that is not the one of the take-off** (firmware 0.28.0): after a touchdown the ground level follows the height
  estimate for 2 s, motors at idle. Before, a landing without a height sensor on a surface 0.5 m higher counted as
  in the air again at once, and the drone kept its motors on.
- **LAND** descends at `landSpeed`, slowing to 0.3 m/s below 1 m when the ToF
  is valid. Touchdown is detected when a descent is commanded and the vertical
  speed stays below 0.12 m/s for 0.7 s close to the floor (ToF). Since firmware
  0.23.0 it is also detected, whatever the vertical speed, when the ToF says
  "on the floor" and the collective stays below 0.5 × the hover thrust for
  0.7 s: a contact at 1 m/s or more can saturate the accelerometer (16 g), and
  the estimated speed is then wrong for seconds (landed 5.9 s after a contact at
  2 m/s in simulation, now 1.3 s). In the air that thrust for that time is a
  fall at 3.4 m/s. Since 0.23.2 the altitude filter corrects that speed at once
  ([impacts](../theory/altitude-kf.md#impacts)). Before, a stick put back to the
  centre, LAND or HOLD just after the contact braked a descent that was over, and
  the drone jumped: 3.5 m after 2 m/s in simulation. Without ToF
  there is no height above the floor, so for 1 s the drone must also stay put
  with the collective below 0.706 × the hover thrust, after having sunk
  (vz < −0.2 m/s for 0.2 s) since the descent was commanded, or after 5 s of
  descent commanded without sinking (it was already down). Before FW 0.16.7
  (#98) 1 s of no vertical motion was enough at any height: a board held by
  hand on the bench reported "Landed" 1 s after LAND.
  Then come EVENT 4, `flags.LANDED`, and the auto-disarm after `autoDisarm`
  seconds.
- **EVENT 2 DISARMED** carries the cause in `arg` (firmware 0.16.3): 0 a
  DISARM command, 1 no take-off within 10 s, 2 `autoDisarm` after a landing,
  3 app silent for 3 s on the ground, 4 radio failsafe, 5 KILL, 6 hand launch
  cancelled, 7 IMU lost, 8 crash or grab, 9 the control gave a number that is
  not one (`PV2_DISARM_*` in `proto_v2.h`). The app says it in the toast.
- **HOLD** holds the current height. Moving a stick by more than 30 % gives
  control back.
- **ALT_HOLD / POS_HOLD**: the stick commands the climb rate (`maxClimb`), and
  the centre holds the height. In POS_HOLD, and in the automatic actions, the
  horizontal position loop (`pos_ctrl.c`, firmware 0.8) gives roll and pitch
  while the optical flow or, outdoors, the GNSS position is usable: the roll/pitch sticks command a velocity,
  centred they hold the point where the drone stopped
  ([Control loops](../theory/control-loops.md#pos_hold)).
- **Setpoints** (`fc_setpoint()`): thrust, roll and pitch angles, rates and
  yaw rate for the attitude and rate loops ([Attitude control and mixer](control.md)), and two flags:
  `alt_ctrl` (collective from the vertical loop) and `pos_hold` (angles from
  the position loop; it implies `alt_ctrl`). `MOTORS_ENABLE = 0` keeps the
  PWM off on the bench.

## Height loop

```mermaid
flowchart LR
  HSP["h setpoint<br/>(hold / target)"] --> E1(("−"))
  H["h (altitude KF)"] --> E1
  E1 --> KP["kp_h = 1.2<br/>clamp −landSpeed … +maxClimb<br/>(0.6 m/s in TAKEOFF)"]
  KP --> VSP["vz setpoint"]
  STICK["stick × maxClimb<br/>(hold modes, off-centre)"] -.-> VSP
  LANDV["−landSpeed / −0.3 m/s<br/>(LAND)"] -.-> VSP
  VSP --> E2(("−"))
  VZ["vz (altitude KF)"] --> E2
  E2 --> PI["hover + kp_v·e + ∫ki_v·e<br/>kp_v = 0.490·hover, ki_v = 0.294·hover"]
  PI --> TILT["÷ cos(tilt)<br/>clamp 0.098·hover … 0.95"]
  TILT --> THR["collective thrust"]
```

`App/control/alt_ctrl.c`. The integrator covers the error of the live
hover estimate, up to 0.294 × hover. It integrates only when the output is not saturated in
the direction of the error, so it does not wind up. During the take-off
spool-up the ramp (hover × (0.196 + 0.784·t)) is the upper limit of the controller itself,
so the integrator does not wind up against the ramp either. Near the ceiling
the climb is stopped and the height setpoint clamped (EVENT 23, arg 0 =
altitude, 1 = ToF ceiling).

## Testing on the bench

With the bench image and no ESC connected (NUCLEO-H753ZI with IMU, barometer and a frame profile). **Today the app reaches the drone only
through the Bluetooth module of the flight board**, and USB refuses the arming: these tests wait for that board. Arm from the app (set `armRequireChecks` = 0, or calibrate the
accelerometer first), then send TAKEOFF:

- after TAKEOFF **lift the board by hand** more than 15 cm: lift-off is detected (without TAKEOFF only in ACRO and ANGLE);
- at the target height `auto` goes back to NONE in ALT_HOLD;
- LAND, then **put the board down**: touchdown is detected and the board
  disarms after 2 s;
- leave it on the table instead: after 6 s you get EVENT 8.

Without any altitude sensor, `g_fc_dbg_in_air` (debugger) still forces
"in the air" for the failsafe tests.

To run the rules for a missing altitude estimate without
removing the barometer, set `g_fc_dbg_no_alt` = 1 **before arming**
(FW 0.16.10). The core then treats the vertical estimate as not valid:
in air from the collective (> 0.8 × hover for 0.3 s), no 10 s auto-disarm,
open-loop HOLD and LAND (ramp to 0.85 × hover, LANDED and motors off after 20 s, 8 s indoors).
Host test: `test_dbg_no_alt`.
