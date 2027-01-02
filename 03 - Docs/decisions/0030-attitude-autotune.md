# 0030. Autotuning of the attitude control

- **Status:** Proposed: analysis and simulation, no firmware written, nothing measured
- **Date:** 2027-01-02
- **Scope:** rate loops and tilt loop (`rateP/I/D`, `yawP/I`, `attP`) of [issue #42](https://github.com/ACwing-UAV/ACwing_FW/issues/42)

## Context

The factory gains were calculated for the 1S micro quad, which is not flown any more. The profile of the Mech B1 does not change them.
One unit of roll torque gives about 1100 rad/s² on the micro quad and about 3000 on the Mech B1.

All of this is uncertain on the Mech B1: inertia 2 to 4·10⁻⁴ kg m², motor lag 20 to 40 ms, yaw factor, delay. With 100 random vehicles in these ranges:

| Factory gains | median | 95 % | worst |
|---|---|---|---|
| Peak of the sensitivity $M_s$, roll and pitch (under 1.6 good, over 2 little margin) | 1.67 | 2.24 | 3.63 |

So they are **a usable start for the Mech B1, not a safe setting for every build of it**. On frames from 4 times less to 2.5 times more
reactive, 3 of 100 are unstable.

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

1. **Excitation:** a sum of 9 sines per axis, 1 to 33 Hz, whole numbers of periods in 1 s, added to the torque command. The loops stay closed
   with the gains in use. Each axis has its own frequencies, so the three are measured together. 9 s in all.
2. **Identification:** the ratio between the Fourier coefficients of rate and torque at the excited frequencies. The noise of the others does not
   enter, and the average over whole periods does not favour any gain. $b$, $\tau$ and $T_d$ are then fitted to the 9 points.
3. **Design:** the highest P with $M_s \le 1.6$ on a model made 10 % more reactive and 0.5 ms slower; I from the crossover, D up to the motor lag; no
   more amplification of the noise than the factory gains (yaw: up to twice). Then `attP` on the closed rate loop.
4. **Gates.** Nothing is changed when one fails: tilt over 12°, motors at a limit in more than 10 % of the steps, error of the fit over 10 %
   (yaw 20 %), no gains found.
5. **The gains never change in flight.** The result waits until disarm; the app shows old and new; the pilot confirms; the old set stays for a way back.

## Comparison

Simulated with the real `att_ctrl.c` and `mixer.c` on the 6-DOF plant of the Mech B1, with random inertia, lag, delay, thrust error, gyro
noise, vibration at 188 Hz and wind. 60 to 100 vehicles each. All but the last use the same design rule.

| Strategy | Used by | Error of $b$, 95 % | $M_s$ median / worst | Time | Largest tilt | Drift, worst |
|---|---|---|---|---|---|---|
| **Multi-sine, with gates** | proposed | 5 % | **1.51 / 1.56** | **9 s** | 6° | 0.13 m |
| Relay | process control | 8 % | 1.51 / 1.57 | 16 s | 15° | 0.94 m |
| Steps and recursive least squares | the way of PX4 | 42 % | 1.82 / 2.49 | 24 s | 5° | 2.9 m |
| Gains raised until an oscillation | the way of ArduPilot Quicktune | no model | 2.58 / 2.74 | 118 s | 3° | 0.41 m |

- **The relay is the real competitor**, and simpler. But it gives one frequency: the delay must be assumed, and a bad result cannot be recognised.
- **Least squares:** these are our versions of the methods, not the code of the other projects. Without noise the same program is within 3 %: the error is the bias that
  the noise gives to this method, known in theory. The drift is not its fault alone, the steps were not symmetric.
- **Raised gains** reject disturbances best (tilt of 4° for a torque of 100 rad/s², against 9.5°), but the gain margin that is left is 1.9.
  Each ramp goes up to an oscillation, near the floor or indoors too.

Where the proposal is weak, same simulation:

| Case | Accepted | Worst $M_s$ of the accepted |
|---|---|---|
| Mech B1, light wind | 97 of 100 | 1.56 |
| Starting gains 1.8 times too high | 54 of 60 | 1.57 |
| Frames from 4 times less to 2.5 times more reactive | 100 of 150 | 1.60 |
| Strong gusts | 6 of 60 | 1.53 |

**Without the gates and the weak test first, the same method tilted a very reactive frame by 86°** and once gave unstable gains. They are part of the method.

## What the numbers do not say

- **The simulated drone has exactly the form of the model that is fitted.** A real one also has a frame that bends, the reaction of the rotors on the yaw and
  the air near the floor. The real error will be larger; that is why the error of the fit is a gate.
- **The new gains are not "better" in everything.** With the factory gains a torque of 100 rad/s² tilts the median Mech B1 by 7.4°, with the new ones by 9.6°. What is
  gained is the same margin on every vehicle. For more strength: $M_s$ 1.8, after flights.
- It does not find the filters. `gyroLpf`, `dtermLpf` and `gyroNotch` come first, from the [raw record](../firmware/logging.md#raw-record-of-the-imus): the gains depend on them.
- It needs a drone that already hovers. The first flight is with the factory gains.
- In the simulation roll and pitch have gains of their own; the firmware has one set for both. The lower of the two would be used: to be simulated.
- The tilt limit was checked at the end of each test, not at every step.

## Integration in the firmware

| Part | Where | Cost |
|---|---|---|
| Multi-sine and Fourier sums | new module, called after `att_ctrl_rate()` in the cascade law | 54 complex sums per step of 960 Hz, only during the test. No record of the samples. To be measured with `perf_fw.py` |
| Fit and design | AppTask, after the test | not in the flight loop |
| Action AUTOTUNE, entry rules, abort | flight core, like FLIP | abort on a stick, a lost link, tilt, a failsafe, a mode change |
| Start, result, confirmation | new command and frame, page in the app | – |

Entry rules: POS_HOLD, height of 1.5 m or more, battery good, all motors working, the default control law. Landing, KILL and failsafes keep their priority.

**No tether and no stand for this test:** both change the dynamics that is measured. They stay right for the first hover.

Order of the work:

1. Identification and design as pure logic, with this comparison as a host test. Useful at once, no risk.
2. Excitation and action in the firmware, 6-DOF tests with aborts at every moment.
3. Protocol and app.
4. Flight: after the first hovers and the filters. Then the test repeated three times: the results should agree within 10 %.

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
