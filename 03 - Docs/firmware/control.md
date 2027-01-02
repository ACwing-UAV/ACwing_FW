# Attitude control and mixer

Firmware 0.12. The flight core ([Flight core](flight-core.md)) decides *what* the drone should do and publishes a
**reference**; the **control law** decides how; the **actuator layer** drives the motors. The law is swappable
behind `App/control/ctl_api.h` ([Writing a control law](control-api.md), ADR 0013). Everything runs in the ImuTask,
the same task as the estimator and the flight core, so there are no locks between them.

| File | Layer | Rate | What |
|---|---|---|---|
| `App/control/ctl_api.h` | interface | – | reference, getters, setters, the law's hooks |
| `App/control/ctl_io.c` | interface | – | vehicle state, reference, command, registry (`ctlLaw`) |
| `App/control/ctl_law_cascade.c` | default law | 250 / 240 / 960 Hz | maps the reference onto the loops below |
| `App/control/alt_ctrl.c` | default law | 250 Hz | vertical: height P, climb-rate PI around the hover thrust |
| `App/control/pos_ctrl.c` | default law | 250 Hz | horizontal position hold from the optical flow |
| `App/control/att_ctrl.c` | default law | 240 Hz / 960 Hz | tilt loop (P) and body-rate loops (PID), gyro filters |
| `App/control/tune*.c`, `stand.c`, `fc_stand.c` | tool, only on the tuning stand | 960 Hz, 250 Hz | autotuning: test signal, model of one axis; the gains in use do not change ([ADR 0030](../decisions/0030-attitude-autotune.md)) |
| `App/control/guided.c`, `fc_guided.c` | outer, only in guided mode | 250 Hz | moving point of an order: velocity, its acceleration, yaw rate ([ADR 0033](../decisions/0033-guided-mode.md)) |
| `App/control/mixer.c` | actuators | 960 Hz | mixer of the motor layout: priorities, airmode, thrust curve, battery compensation |
| `App/app/ctrl_loop.c` | actuators | 240 / 960 Hz | hooks, allocation, `motors_set()`, motors_off, stall watchdog |

The theory, the design numbers and the block diagrams of every loop and flight condition are in
[Control loops](../theory/control-loops.md).

```mermaid
flowchart LR
  FC["fc_core<br/>setpoints<br/>(sticks, modes, alt loop)"] -->|roll, pitch, yaw rate,<br/>collective| ATT
  IEKF["IEKF q"] --> ATT["tilt loop<br/>240 Hz"]
  ATT -->|rate setpoint| RATE["rate PID<br/>960 Hz"]
  GYRO["gyro − bias"] --> F["notch + LPF"] --> RATE
  RATE -->|torques| MIX["mixer"]
  BATT["V per cell<br/>(BattTask)"] --> MIX
  MIX -->|duty| MOT["motors_set()"]
```

## Conventions

Body FLU, world NWU ([Vehicle model](../theory/vehicle-model.md)). Every setpoint of `fc_setpoint_t` is in FLU:

| Signal | + means |
|---|---|
| roll | right wing down |
| pitch | nose down (forward) |
| yaw rate | counter-clockwise seen from above; **the yaw stick to the right gives a negative rate** |

## Tilt loop (240 Hz)

The desired attitude is built from the roll and pitch setpoints around the **current** heading,
$R_d = R_z(\psi)R_y(\theta_{sp})R_x(\phi_{sp})$. The error is the rotation that brings the body $z$ axis onto the
desired one (reduced attitude): axis $z_b \times z_d$, angle $\mathrm{atan2}(\lvert z_b\times z_d\rvert,
z_b\cdot z_d)$, expressed in the body frame. The heading therefore never enters roll and pitch, and the loop is
well defined at any tilt.

$$\omega_{sp,xy} = k_{att}\,e_{xy},\qquad \lvert\omega_{sp,xy}\rvert \le 6\ \text{rad/s},\qquad \omega_{sp,z} = r_{sp}$$

Yaw is a rate command in every mode (no heading hold). In ACRO the stick rates go to the rate loop directly. The
LEVEL calibration trim is subtracted from the angle setpoints.

## Rate loop (960 Hz)

Per axis: gyro → notch (`gyroNotch`, off by default) → 2nd-order Butterworth low-pass (`gyroLpf`) → PID.

- P and I on the error, **D on the measurement** (no kick on setpoint steps), D low-passed (`dtermLpf`).
- The integrator runs only in the air, is clamped to ±0.15, and stops when the output is saturated in the direction
  of the error.
- I and D use the **measured** time between two samples (firmware 0.50.2), limited to 0.5 … 2 nominal steps: the sensor has its own
  oscillator, 916 Hz instead of 960 on the only one measured. Before, I and D were 5 % off on it. In the simulation of the Mech B1 the
  roll differs from the design by at most 0.1° on a 20° step, so the gains stay as they are (`rate_dt_test -v`).
- Samples read late are not a problem: they wait in the FIFO, evenly spaced. The filters are still computed for 960 Hz.
- Output: torque in **normalised thrust per motor**, clamped to ±0.5.

On the ground at idle (collective ≤ idle + 2 %) the torques are zero and the loops are reset: a drone armed on a
slope does not spin up one side.

## Mixer

The number of motors and their factors come from the [motor layout](#motor-layout). The quad X, numbered as in the app (HANDOVER_FW §10.7): M1 rear right CW, M2 front right CCW, M3 rear left CCW, M4 front
left CW.

| | roll | pitch | yaw |
|---|---|---|---|
| M1 RR | −1 | +1 | +1 |
| M2 FR | −1 | −1 | −1 |
| M3 RL | +1 | +1 | −1 |
| M4 FL | +1 | −1 | +1 |

Saturation keeps the attitude first: roll/pitch are scaled only if they alone do not fit in the span
$[t_{idle}, t_{top}]$, then yaw gets the room left, then the collective is moved down at full throttle or up at low
throttle (airmode), so every motor keeps its share of the torque.

Each motor thrust $t_i$ (normalised, 0…1) becomes a duty through the inverse thrust curve and the battery
(ADR 0010 §1):

$$u_i = f^{-1}(t_i)\cdot\frac{4.2\ \text{V}}{V_{cell}},\qquad f(u) = \theta u^2 + (1-\theta)u$$

$V_{cell}$ is the sagged cell voltage of the BattTask (filtered 0.5 s). Without a battery monitor the factor is 1.
$\theta$ is `thrCurve` (1 = quadratic, 0.35 on the Mech B1).

**Motor limit** (firmware 0.30.0, requirement F12). `motorMax` is the highest ESC throttle. The mixer turns it into a
ceiling of the thrust per motor, which takes the place of the full thrust in every step above:

$$t_{top} = f\!\left(\frac{u_{max}}{\max(1,\ 4.2\ \text{V}/V_{cell})}\right)$$

- The limit is applied before the priorities, not by clipping the result: roll and pitch keep their torque at full throttle.
- It holds on a sagging pack too, where the battery factor would raise the command above it.
- The vertical loop stops at the same ceiling (at most 0.95): no wind-up, and no hover estimate read from a thrust that the
  motors did not give. The thrust-to-weight of launch and flip, CHECKS item 13 and the crash detection use it as well.
- `MOTOR_TEST` does not pass through the mixer; it has its own limit of 20 %.

## Motor layout

`App/control/motor_layout.c` (tables, output maps) and `motor_select.c` (the choice of the user), firmware 0.30.0, from
[`HANDOVER_FRAMES.md`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/02%20-%20Tools/02%20-%20App/HANDOVER_FRAMES.md).
One firmware for every frame:

| `motorLayout` (111), `CAPS.frame` | Motors | Numbers, seen from above | Default outputs of M1, M2, … |
|---|---|---|---|
| 0 quad X | 4 | Betaflight | 1 2 3 4 |
| 1 hexa X | 6 | Betaflight: rear right, front right, rear left, front left, right, left | 1 2 3 4 5 6 |
| 2 octo X, flat | 8 | clockwise round the ring from the front right arm, M1 clockwise. **Not** the Betaflight order | 1 2 5 6 3 4 7 8 |
| 3 Y6 | 6 | Betaflight: rear, front right, front left; M4–M6 below them | 1 2 3 4 5 6 |
| 4 X8 | 8 | Betaflight: M1–M4 above as the quad, M5–M8 below them | 1 2 3 4 5 6 7 8 |

- Outputs 1–4 are ESC A, 5–8 ESC B. `motorOut1..8` (112–119) say on which output each motor is; all 0 = the default. If one is set, all
  the motors of the layout must be.
- **Read at start-up.** After a change: PARAM_SAVE, then restart. Until then, and with an output missing, used twice or not on the
  board, ARM and MOTOR_TEST are refused with reason `27` MOTOR_LAYOUT, and CHECKS item 13 is FAIL with value −1 (not possible)
  or −2 (restart). A layout with more motors than the board has outputs is refused at the PARAM_SET.
- An output without a motor always gets a stop. With 6 motors DShot runs with 8 outputs.
- The factors are √2 times the position of the motor on a circle of radius 1. One unit of roll, pitch or yaw is then the same share of the
  total thrust on every layout; the gains still have to be tuned on each frame.
- The default outputs of octo X and X8 leave a controllable aircraft without one ESC: [below](#loss-of-one-esc).
- A control law that sets the thrust of each motor by itself (`ctl_set_motor_thrust()`) works on the quad X only. On another
  layout the motors stop and the drone disarms.
- The STM32H743 has 8 outputs, driven only in a [bench image](dshot.md).

### Loss of one ESC

Firmware 0.33.0, requirement FR6. **Simulation only, never tried on hardware.** On X8 and octo X the drone goes on with the four motors of
the other ESC and [lands at once](flight-core.md#esc-failsafe).

```mermaid
flowchart LR
  A["current of each ESC<br>50 Hz"] --> W["esc_watch.c"]
  B["IMU: specific force"] --> W
  C["commanded thrust"] --> W
  W -- lost --> F["fc_failsafe.c<br>LAND, EVENT 55"]
  W -- lost --> M["motor_select.c<br>table of the 4 motors left"]
  M --> X["mixer, outputs"]
```

**When it is lost** (`App/control/esc_watch.c`). All of these together:

| Condition | Why |
|---|---|
| in the last 0.5 s the ESC drew at least 50 % of the current of the other | a sensor that never worked is not a loss |
| two samples (20 ms apart) under 15 % of the other, which draws at least 2 A | the sign of the loss |
| for 40 ms the specific force is under 75 % of the commanded thrust (one ESC gives 50 %) | a broken current wire leaves the thrust as it was |

- A wire that breaks in flight therefore does nothing. After 0.5 s that ESC is no longer watched, until its current is back.
- An unknown current (no zero learned, sensor missing, ADC silent) never decides.

**The mixer.** `ml_without_esc()` computes, for the motors left, the table that gives the same thrust and torques as before for the same
command:

$$E\,t = n\,c, \qquad E = \begin{bmatrix} 1 & 1 & 1 & 1\\ r_1 & r_2 & r_3 & r_4\\ p_1 & p_2 & p_3 & p_4\\ y_1 & y_2 & y_3 & y_4\end{bmatrix}$$

with $n$ = 8, $c$ = collective, roll, pitch, yaw, and $t$ the thrust of the four motors. So the loop gains and the hover thrust do not
change. The ceiling of the collective is halved. The other four outputs get a stop until the disarm.

- It is computed from the outputs in use, not from the name of the layout. If the four motors cannot hover with equal thrust and control
  every axis, the loss is not looked for: quad, hexa, Y6, and an octo or X8 wired in another way.
- On the flat octo one axis has 2.4 times less leverage: it saturates earlier.
- **After it the drone does not arm until a restart**: reason `27` MOTOR_LAYOUT, CHECKS item 13 FAIL with value −3.

**In the simulation** (`esc_test`, 6-DOF plant with eight motors, **assumed** numbers): seen after 66–84 ms, about 0.4 m/s of extra fall, no
change of tilt in a hover, at most 25° when the pilot was asking for 14 to 20°, touchdown at 0.3 m/s. With a thrust-to-weight of 1.9 it stays level and falls at 2.4 m/s after 1.5 s: it takes
**at least 3**.

**What it does not do**

- ESC A supplies the flight controller. A fault that takes the supply away is the end of the flight.
- A short circuit is not seen as a loss: the current goes up.
- One motor alone that stops is not seen here, where the current is the one of the four together: [Loss of one motor](#loss-of-one-motor).
- The sag of the battery and the heat of four motors at double thrust are not in the simulation.
- No ESC may draw less than 2 A at a hover, or it is not watched. **Better 3 A or more:** if the flight controller draws 50 mA less than when the zero
  was taken, ESC A reads 0.3 A too much (10 mV/A), and at 2 A that is the whole 15 %: its stop would not be seen. To be measured on the frame.

### Loss of one motor

Firmware 0.41.0, requirement FR6. **Simulation only, never tried on hardware.** One motor stops in the air: with 6 or 8 motors the drone
flies on with the others and the pilot keeps the control. It needs the [telemetry of the ESCs](dshot.md#telemetry-of-the-escs), so the
STM32H743.

| Layout | Without one motor | Hardest motor left, in a hover |
|---|---|---|
| Quad X | **nothing can be done**: it falls, and the [crash detection](flight-core.md#crash-and-grab-detection) stops the motors | – |
| Hexa X | height, roll and pitch. **The heading is not controlled**: the opposite motor stops too, and only brakes the turn one way | 1.5 × |
| Y6 | every axis; the yaw is weak one way | 2 × (the motor alone on its arm) |
| Octo X, X8 | every axis | 1.5 × |

```mermaid
flowchart LR
  T["telemetry of the ESCs<br>spin_watch.c"] -- suspected --> G["motor_fault.c"]
  C["torque commanded,<br>angular rate"] --> G
  G -- gone --> F["fc_motors.c<br>EVENT 58, limits"]
  G -- gone --> M["motor_select.c, motor_layout.c<br>table without the motor"]
  M --> X["mixer_left.c, outputs"]
```

**When it is gone.** Two witnesses together, because to give up a good motor is worse than the fault:

| Witness | Rule |
|---|---|
| telemetry (`spin_watch.c`) | 3 answers in a row with the motor stopped, or its ESC silent for 90 ms while another one on the wire answers |
| torque (`motor_fault.c`) | for 20 ms at least half of the thrust of that motor is missing on its arm: the control asks for a torque and the drone does not turn as much as it should |

- The missing torque is $\tau - \dot\omega / b$: commanded torque less the one that the angular acceleration shows. The gain $b$ is learned in
  flight. What was missing before (battery out of the centre, steady wind) is taken away.
- The torque must confirm within 0.5 s of the suspicion. An ESC that has lost only its telemetry is then left alone.
- Not looked for during a flip or a hand launch, nor after the loss of a whole ESC.

**The mixer.** `ml_without()` computes the table of the motors left, as for one ESC, but each motor has its own share of the collective.
`mixer_left.c` uses the exact limits of each motor. When there is not thrust enough, roll and pitch come first, then yaw, then the collective.

**What changes for the pilot**

- Tilt limited to 20°, no ACRO (back to ALT_HOLD), no flip, no TAKEOFF. The other modes, LAND and the failsafes work as before.
- Hexa: the drone can turn by itself. "Forward" on the stick stays the direction that the nose had when the motor stopped.
- **It lands by itself** when the hover takes more than 80 % of the thrust left, when a second motor stops, or when a drone without heading turns faster
  than 5 rad/s for 0.5 s.
- After the touchdown the motors stop at once. **No arming until a restart**: reason `27`, CHECKS item 13 FAIL with value −4.
- On the ground a motor that does not turn disarms the drone (cause 10).

**In the simulation** (`motor_out_test`, 6-DOF plant, **assumed** numbers, thrust-to-weight 3 and 4, every motor of every layout):

| | Hexa X | Y6 | Octo X | X8 |
|---|---|---|---|---|
| seen after | 112 ms | 112 ms | 112 ms | 112 ms |
| largest tilt, from a hover: motor stopped, ESC silent (T/W 3) | 17°, 22° | 20°, 30° | 12°, 16° | 12°, 17° |
| height lost | 3 cm | 8 cm | 2 cm | 2 cm |

- Stopped at full stick in hard flight: found 48 times out of 48, level again within 1.5 s. Only the telemetry lost in the same flight: 1 good motor out of 48
  given up (Y6), and the drone went on flying.

**Limits**

- **Hexa: the battery must be centred.** In the model, 1 cm out of the centre gives a turn of 1 to 4 rad/s, 2 cm up to the automatic landing; above about
  7 rad/s the attitude is no longer steady. It depends on how much the air brakes the turn, which is not measured.
- The motors of the simulation follow with a time constant of 20 to 40 ms. At 50 ms the attitude loop is already poor with every motor, and a
  good motor can be given up in hard flight: to be measured on the frame.
- The hardest motor works at up to twice its thrust: heat and sag of the battery are not in the simulation. **Land as soon as possible.**
- A propeller that comes off is not seen: its motor turns, and faster. A broken blade neither.
- Low in the air there is no room for the 0.1 s of the detection.
- Without the telemetry of the ESCs nothing of this works.

## Frame profile

`App/control/frame.c`, firmware 0.30.0. These numbers belong to the airframe and no sensor finds them. The parameter `frame` (110)
writes them together:

| `frame` | hoverThr | thrCurve | motorMax | battCells | fsAppLong, fsRadio |
|---|---|---|---|---|---|
| 0 not chosen (default) | – | – | – | – | – |
| 1 Mech B1 (brushless, 4S) | 0.17 | 0.35 | 0.80 | 4 | 1, land (0.50.0) |
| 3 custom | kept | kept | kept | kept | kept |

- Value 2 was the brushed bench frame, removed in 0.50.1. It is refused, and a drone that has it saved starts with 0.
- **Without a profile, or with `battCells` 0, the drone does not arm**: reason `26` NO_FRAME, CHECKS item 13 FAIL with value 0. It
  does not depend on `armRequireChecks`. The same above 4.5 V per cell, which means that the number of cells is too low.
- Each value can be changed after the choice. PARAM_SAVE stores them; a reset of the settings goes back to "not chosen".
- The frame is not changed while armed (`REJECTED / ARMED`).
- Why: with the values of another frame (hover 0.51, the default) a Mech B1 starts from three times its hover thrust. With the cells counted from the voltage, a
  4S at 3.20 V per cell is a full 3S at 4.27 V, and the battery warnings never come.
- **Mech B1 lands when the link is lost.** The factory value is a return home, which first climbs to `rthAlt`, 30 m: not for a drone
  that has never flown. After the first flights set `fsAppLong` and `fsRadio` to 2 again. A return ordered from the app still climbs.
- The values of Mech B1 come from the maker's table and the calculated mass. Nothing is measured yet.
- Not found by the firmware: too many cells set for the pack. It reads as an empty battery, and the arming is refused for that.

## Hover thrust

The collective of the vertical loop and of the manual modes is built around the **hover thrust** $\hat t_h$
(ADR 0010): the stick centre in ACRO/ANGLE, the base of `alt_ctrl` (its integrator only covers ±29 % of model
error), the airborne test and the open-loop LAND.

- At every arm it starts from the parameter `hoverThr` (80), or from the estimate of an earlier flight of at least
  20 s in the same power cycle.
- In flight `hover_track.c` runs a 1-state Kalman filter (`hover_est.c`) at 50 Hz on the vertical acceleration
  (accelerometer bias removed, 10 Hz low-pass) and the collective of 36 ms earlier (motor lag), only while the model
  holds: airborne past the spool-up, ≥ 0.15 m above the floor, tilt < 30°, $\lvert v_z\rvert$ < 0.5 m/s, collective
  not saturated, below the ceiling. Impacts are rejected by an innovation gate.
- Outside 0.69…1.47 × `hoverThr`, or above 0.75, it sends EVENT 44 once; CHECKS item 13 warns when hovering needs more than 80 % of the thrust at
  the present voltage.

`make hover_test`: a ±30 % seed converges within 3 % in 0.6–0.7 s; a +15 g step in 2.0 s; a 4.2 → 3.5 V sag moves it
by at most 2.8 %; a 1 m/s climb by 0.3 %.

## Safety

- The motors are written **only while armed**. Disarmed, `motors_arm(0)` has stopped them, and a MOTOR_TEST owns
  the outputs.
- **Stall watchdog:** if the rate loop has not run for 50 ms while armed (IMU or estimator stopped), the motors are
  set to 0. A command frozen at its last value would fly the drone away. The IWDG (fed by the same task) resets the
  MCU if the whole task stops. Since FW 0.16.9 the IMU watch also disarms (cause `IMU`) and tries to bring the
  sensor back ([architecture](architecture.md), #106).
- **Numbers that are not one** (NaN, infinite; FW 0.27.0). In the gyro, the attitude or the output of the law: motors at
  0 at that step. After 20 steps in a row (21 ms) disarm, cause 9 `CONTROL`, because it is in an integrator and does not
  go away. Disarmed, the attitude and the height filter then start again (FW 0.50.5). The inputs are checked too: a limit in the law can turn such a number into a normal one.
- `MOTORS_ENABLE` = 0, the normal image, has no motor outputs. With 1 they are DShot, in `app/motor_out.c` and `bsp/dshot_tim.c`
  of `04 - FC_H7_FW` ([DShot](dshot.md)).

## Tuning

The starting gains come from the model of the 75 g bench frame, which is not flown any more: one unit of roll torque is about 1100 rad/s² there, and
the rate loop crosses over near 20 rad/s, below the motor pole. On the Mech B1 it is about 3000 rad/s² and 45 rad/s, above the motor pole: a usable start, with
little margin on some builds ([ADR 0030](../decisions/0030-attitude-autotune.md), assumed numbers). They are parameters 90–99 (HANDOVER_FW §8), applied
at once, armed too, and shown in the app under Settings › Controls › Flight tuning.

1. Props off, armed on the bench: the motor outputs (MOTORS frame) react to the tilt with the right signs.
2. Tethered hover: raise `rateP` until a slight oscillation, then back by 30 %; `rateD` against the overshoot.
3. Set `gyroNotch` to the motor-noise peak if the gyro is noisy. Take it from the [raw record](logging.md#raw-record-of-the-imus): the flight log
   has 50 Hz and cannot show it.

## Tests

`make ctrl_test` (Tests/host) runs the loops and the mixer in closed loop with a rotational model of the quad
(inertia, four rotors with a 35 ms lag, thrust quadratic in the voltage, gyro noise):

- 20° roll and pitch steps settle within 1° in 0.54 s, 0.7° overshoot, at 4.2 V and at 3.6 V;
- pitch about the body axis at any heading; yaw rate and sign; ACRO without self-levelling;
- a constant disturbance torque removed by the integrator;
- mixer signs, airmode at both ends, roll/pitch priority over yaw, thrust curve, battery compensation;
- filters: 400 Hz attenuated by the 90 Hz low-pass, a 200 Hz notch.

`host_test` (`test_ctrl_loop`) runs `ctrl_loop.c` with the flight core: no output disarmed, idle armed on the
ground and on a slope, the stall watchdog, the yaw sign from the stick.
