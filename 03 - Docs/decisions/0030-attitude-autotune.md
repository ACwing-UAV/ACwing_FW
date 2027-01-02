# 0030. Autotuning of the attitude control

- **Status:** Proposed. Steps 1 and 2, the calculations and the mode for the stand (firmware 0.57.0), are written and tested in simulation. The gains do not change yet and nothing is measured
- **Date:** 2027-01-02
- **Scope:** rate loops and tilt loop (`rateP/I/D`, `yawP/I`, `attP`) of [issue #42](https://github.com/ACwing-UAV/ACwing_FW/issues/42)

## Context

The factory gains were calculated for the 1S micro quad, which is not flown any more. The profile of the Mech B1 does not change them.
One unit of roll torque gives about 1100 rad/s² on the micro quad and about 3000 on the Mech B1.

All of this is uncertain on the Mech B1: inertia 2 to 4·10⁻⁴ kg m², motor lag 20 to 40 ms, yaw factor, delay. With 300 random vehicles in these ranges:

| Factory gains | median | 95 % | worst |
|---|---|---|---|
| Peak of the sensitivity $M_s$, roll and pitch (under 1.6 good, over 2 little margin) | 1.66 | 2.43 | 3.63 |

So they are **a usable start for the Mech B1, not a safe setting for every build of it**. On frames from 4 times less to 2.5 times more
reactive, 10 of 300 are unstable.

**The inertia of the CAD model** (2027-01-02, calculated masses, without battery cable and screws) is higher than the 2.8·10⁻⁴ that the simulations assume:

| | Roll, pitch | Yaw | Factory gains, $M_s$ median / worst | Autotuning accepted |
|---|---|---|---|---|
| Outdoor | 4.3·10⁻⁴ kg m² | 4.75·10⁻⁴ | 1.43 / 1.63 | 30 of 30 |
| Indoor, guard B | 5.9 and 5.7·10⁻⁴ | 10.5·10⁻⁴ | 1.33 / 1.55 | 27 of 30 |

If it is right, one unit of roll torque gives about 1900 rad/s² outdoors and 1400 with guard B, not 3000: the factory gains have more margin than the first table says, and answer more slowly.
With guard B the first version refused 17 of 30, because the yaw signal was too weak: its limit is now 0.08 instead of 0.04. The plant of the other tests (`plant6.h`) still has the assumed value.

What the loop must know is one small model for each axis, from torque command to body rate:

$$
G(s) = \frac{b\,e^{-sT_d}}{s(\tau s+1)}
$$

## Proposal

**Measure the model in a hover, calculate the gains from it, apply them on the ground.**

```mermaid
flowchart LR
  A["hover, POS_HOLD<br/>calm air"] --> B["weak test, 2 periods:<br/>how reactive it is"]
  B --> C["multi-sine on the torques<br/>5 periods, three axes together"]
  C --> D["response at 9 frequencies<br/>per axis"]
  D --> E{"fit, tilt,<br/>saturation good?"}
  E -- no --> X["gains unchanged,<br/>reason in the app"]
  E -- yes --> F["gains calculated<br/>M_s at most 1.6"]
  F --> G["land, disarm, compare,<br/>confirm, save"]
```

1. **Excitation:** a sum of 9 sines per axis, 1 to 34 Hz, whole numbers of periods in 1 s, added to the torque command. The loops stay closed
   with the gains in use. Each axis has its own frequencies, so the three are measured together. 9 s in all.
2. **Identification:** the ratio between the Fourier coefficients of rate and torque at the excited frequencies. The noise of the others does not
   enter, and the average over whole periods does not favour any gain. $b$, $\tau$ and $T_d$ are then fitted to the 9 points.
3. **Design:** the highest P with $M_s \le 1.6$ on a model made 10 % more reactive and 0.5 ms slower; I from the crossover, D up to the motor lag; no
   more amplification of the noise than the factory gains (yaw: up to twice). Roll and pitch share their gains, so both models must hold. The yaw has no D.
   Then `attP` on the closed rate loop, $M_s \le 1.35$.
4. **Gates.** Nothing is changed when one fails: tilt over 12°, motors at a limit in more than 10 % of the steps, error of the fit over 10 %
   (yaw 20 %), no gains found.
5. **The gains never change in flight.** The result waits until disarm; the app shows old and new; the pilot confirms; the old set stays for a way back.

## Comparison

Simulated with the real `att_ctrl.c` and `mixer.c` on the 6-DOF plant of the Mech B1, with random inertia, lag, delay, thrust error, gyro
noise, vibration at 188 Hz and wind. 60 vehicles each. All but the last use the same design rule.

| Strategy | Used by | Error of $b$, 95 % | $M_s$ median / worst | Time | Largest tilt | Drift, worst |
|---|---|---|---|---|---|---|
| **Multi-sine, with gates** | proposed | 5 % | **1.51 / 1.54** | **9 s** | 3° | 0.08 m |
| Relay | process control | 8 % | 1.50 / 1.57 | 16 s | 15° | 0.94 m |
| Steps and recursive least squares | the way of PX4 | 42 % | 1.80 / 2.49 | 24 s | 5° | 2.9 m |
| Gains raised until an oscillation | the way of ArduPilot Quicktune | no model | 2.58 / 2.74 | 118 s | 3° | 0.41 m |

- **The relay is the real competitor**, and simpler. But it gives one frequency: the delay must be assumed, and a bad result cannot be recognised.
- **Least squares:** these are our versions of the methods, not the code of the other projects. Without noise the same program is within 3 %: the error is the bias that
  the noise gives to this method, known in theory. The drift is not its fault alone, the steps were not symmetric.
- **Raised gains** reject disturbances best (tilt of 4° for a torque of 100 rad/s², against 11°), but the gain margin that is left is 1.9.
  Each ramp goes up to an oscillation, near the floor or indoors too.

Where the proposal is weak, same simulation:

| Case | Accepted | Worst $M_s$ of the accepted, roll and pitch / yaw |
|---|---|---|
| Mech B1, light wind | 60 of 60 | 1.54 / 1.59 |
| Starting gains 1.8 times too high | 25 of 30 | 1.55 / 1.56 |
| Starting gains 0.4 times | 29 of 30 | 1.55 / 1.58 |
| Frames from 4 times less to 2.5 times more reactive | 42 of 60 | 1.55 / 1.69 |
| Strong gusts | 1 of 30 | 1.51 / 1.60 |

`tune_test -v` prints these numbers.

**Without the gates and the weak test first, an earlier version of the method tilted a very reactive frame by 86°** and once gave unstable gains. They are part of the method.

## What the numbers do not say

- **The simulated drone has exactly the form of the model that is fitted.** A real one also has a frame that bends, the reaction of the rotors on the yaw and
  the air near the floor. The real error will be larger; that is why the error of the fit is a gate.
- **The new gains are not "better" in everything.** With the factory gains a torque of 100 rad/s² tilts the median Mech B1 by 7.4°, with the new ones by 10.7°. What is
  gained is the same margin on every vehicle. For more strength: $M_s$ 1.8, after flights.
- It does not find the filters. `gyroLpf`, `dtermLpf` and `gyroNotch` come first, from the [raw record](../firmware/logging.md#raw-record-of-the-imus): the gains depend on them.
- It needs a drone that already hovers. The first flight is with the factory gains.

## A stand that leaves one axis free

Idea of the owner: a printed structure that holds the drone during the tuning. It closes a real gap: **the test in flight needs a drone that already hovers**, and the first hover needs
gains that nobody has checked. On the stand lag, delay and effectiveness of roll and pitch are measured before the first flight, and the signs of the
motors and every abort are tried with the drone unable to fly away.

What matters is how the drone is held. Same simulation, 30 vehicles, one axis:

| Stand | Error of the gain, 95 % (median) | Error of the lag, 95 % | Accepted |
|---|---|---|---|
| Axis through the centre of mass, friction 0.2 mNm | 4 % (−2 %) | 2 ms | 30 |
| Friction 1 mNm | 21 % (−15 %) | 9 ms | **30** |
| Friction 1 mNm, twice the signal | 11 % (−7 %) | 5 ms | 30 |
| Friction 3 mNm | 65 % (−49 %) | 26 ms | 0 |
| Centre of mass 5 mm under the axis | 2 % | 2 ms | 30 |
| Centre of mass 5 mm over the axis | 10 % (−6 %) | 4 ms | 30 |
| **Printed stand, outdoor** (spring 27 mNm/rad with gravity) | 8 % (+6 %) | 2 ms | 30 |
| **Printed stand, guard B** (48 mNm/rad) | 12 % (+9 %) | 4 ms | 30 |
| Ball joint 50 mm below the drone | falls over, 45° in the test | – | – |
| Yaw, friction 0.2 mNm, twice the signal | 6 % (−2 %) | 5 ms | 30 |
| Yaw, friction 1 mNm, twice the signal | 33 % (−18 %) | 19 ms | 3 |

- **Friction is the dangerous one.** It makes the drone look less reactive than it is, so the gains come out too high, and at 1 mNm the error of the fit does not show it.
  Before each session the drone must swing freely, motors off: many swings, even to both sides. A swing that dies at once means that something rubs.
- **One axis, two positions:** drone along the axis for roll, turned by 90° for pitch. A gimbal with three axes adds the inertia of its rings, different on each
  axis. A ball joint under the drone makes it a pendulum upside down.
- **The axis goes between the propellers**, where the Mech B1 leaves 32 mm in both directions, through the centre of mass or up to 5 mm over it. Parts close to the axis add almost no inertia.
- **No bearing and no steel axis: a hinge of two thin printed strips that cross** ([tuning stand, ACwing_Mechs](https://github.com/ACwing-UAV/ACwing_Mechs/pull/27)).
  It bends instead of sliding, so the friction is gone and a spring takes its place. The spring hides less and can be measured, and its error goes the harmless way:
  the drone looks more reactive than it is, the gains come out lower. This replaces the steel axis with ball bearings of the first version of this text.
- Stops at ±25°, base clamped to the table, the axis 200 mm above it (more than four propeller radii), nobody in the plane of the propellers.
- **The gain must be corrected for the inertia that the stand adds**, lag and delay must not. Both inertias come from the stand itself with the motors off: a known weight
  on a known arm below the axis, and the period of the swing read from the gyro.
- The yaw has little torque and the friction weighs more. It stays for the flight.

What the stand cannot say: effect of the floor and of the stand on the air, coupling between the axes, the frame that bends when it is not held. **Gains from the stand are the
start for the first hover, and the test in flight confirms them.** A rope or a loose tether stays wrong for the test: it pulls in a way that nobody knows.

The flight modes cannot be used, they wait for a height. So the firmware has a mode for it.

### The mode for the stand

Command `STAND` (0x1D) with the axis, firmware 0.57.0. It arms the drone by itself, with all the checks of ARM, and only if the drone hangs still and within 10° of level.
Not from the radio, not over USB.

```mermaid
flowchart LR
  A["3 s, motors at idle"] --> B["2 s, thrust rises<br/>to the hover"]
  B --> C["3 s, held level:<br/>does it oscillate?"]
  C --> D["6 s, test signal"]
  D --> E["motors off,<br/>result in the app"]
  A & B & C & D -- "anything wrong" --> X["motors off at once,<br/>reason in the app"]
```

The collective is the hover thrust, never above half of the highest one. One axis is controlled, the others get no torque and their integrators stay at zero.
The drone cannot fall, so every abort is the same: motors off.

| What ends it | Motors off after, worst in the simulation |
|---|---|
| DISARM, KILL, LAND, HOLD, RTH, TAKEOFF, another mode, USB cable, gyro at its limit | 4 ms |
| Battery critical | 8 ms |
| A stick of the app moved | 40 ms |
| Free axis over 15° | 60 ms after a strong push |
| A motor that does not turn, seen by DShot | 0.2 s |
| Link lost, or the radio takes control | 0.5 s |
| Axis that should be held moves: over 6° or 1.5 rad/s, the stand is turned the wrong way | – |
| More than 1.5 rad/s before the signal: the gains oscillate | – |

On the simulated stand (`stand_test`) the whole firmware finds the gain of roll within 4 % and of pitch within 2 %, the lag within 0.1 ms, and the drone tilts by less than 2°.
That plant has the form of the model that is fitted, so the real error will be larger.

The result goes to the app as two messages and to the flight log: gain, error of the fit, lag and delay. The page of the app puts the tests of each axis side by side: three should agree within 10 %. **It is the gain with the inertia of the stand**, and the gains in use do not change.

## Integration in the firmware

| Part | Where | Cost |
|---|---|---|
| Multi-sine and Fourier sums, **written** | `tune_signal.c` and `tune_run.c`, called after `att_ctrl_rate()` in the cascade law | 54 complex sums per step of 960 Hz, only during the test. 2.8 kB, no record of the samples. Time to be measured with `perf_fw.py` |
| Fit, design and gates, **written** | `tune_fit.c`, `tune_design.c`, `tune.c`. The model is calculated in the AppTask after the test, the gains not yet | not in the flight loop, 3.2 kB of work memory |
| Mode for the stand, **written** | `stand.c` decides, `fc_stand.c` connects it to the flight core | – |
| Action AUTOTUNE, entry rules, abort | flight core, like FLIP | abort on a stick, a lost link, tilt, a failsafe, a mode change |
| Start, result, confirmation | new command and frame, page in the app | – |

Entry rules: POS_HOLD, height of 1.5 m or more, battery good, all motors working, the default control law. Landing, KILL and failsafes keep their priority.

Order of the work:

1. Identification and design as pure logic, with this comparison as a host test. **Done.**
2. Excitation and the mode for the stand, with aborts at every moment in the simulation. **Done.**
3. The stand ([design](https://github.com/ACwing-UAV/ACwing_Mechs/pull/29), not printed yet): free swing, spring, inertia, then roll and pitch. The app starts it and shows the results (page `#/stand`). Missing in the software:
   the correction for the inertia of the stand, the gains and their confirmation.
4. The action in flight, protocol and app.
5. Flight: after the first hovers and the filters. The test repeated three times: the results should agree within 10 %.

## Alternatives considered

- **Gains that adapt in flight all the time:** in a steady hover there is nothing to learn from and the estimate drifts; a wrong one acts at once. No.
- **Calculation on the PC from a log:** same mathematics without on-board code. Good for the first flights, but the log has 50 Hz and the raw record has no
  torque. The pure logic of step 1 can be used for it too.
- **Another control law (INDI):** less sensitive to inertia, but it needs the effectiveness $b$ and the speed of the motors at each step, so bidirectional DShot.
  It can come later as a second law ([ADR 0013](0013-control-law-interface.md)), with the $b$ found here.
- **Code of other projects:** ArduPilot and dRonin are GPL like this firmware, so it would be allowed. Not needed: the method is short, and ours has to fit our units and tests.

Sources read on 2027-01-02: [PX4 `mc_autotune_attitude_control`](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/mc_autotune_attitude_control),
[ArduPilot `AP_Quicktune`](https://github.com/ArduPilot/ardupilot/tree/master/libraries/AP_Quicktune) and [`AC_AutoTune`](https://github.com/ArduPilot/ardupilot/tree/master/libraries/AC_AutoTune),
[dRonin `Autotune`](https://github.com/d-ronin/dRonin/tree/next/flight/Modules/Autotune), which also measures gain and lag and calculates the gains on the ground.
