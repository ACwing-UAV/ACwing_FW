# Frames with 4, 6 and 8 motors: handover to the firmware

Owner decision, 2026-12-25: **no platform constraint**. The same stack (FC + one or two identical 4-in-1 ESCs) must fly quad, hexa and octo frames, flat or coaxial. The boards do not know the frame: it is a setting of the firmware. Hardware side: `ACwing_ESC4in1_A_spec.md` and `ACwing_ESC4in1_A_design_study.md` in ACwing_HW.

Status: **FR1–FR5 done** in firmware 0.30.0, host tests only ([Control](../../03%20-%20Docs/firmware/control.md#motor-layout)). FR7 in 0.32.1, FR6 in 0.33.0. Not needed for Mech B1 (quad X). STM32H743 board only.

| | State |
|---|---|
| FR1 | parameter 111 `motorLayout`; `CAPS.frame` 3 = Y6, 4 = X8. Until the restart after a change the drone does not arm |
| FR2 | `motor_layout.c`; the limit F12 holds on every motor |
| FR3, FR4 | parameters 112–119 `motorOut1..8`, all 0 = default map. Reason 27 MOTOR_LAYOUT |
| FR5 | outputs without a motor always at stop, in `ml_route()` |
| FR6 | firmware 0.33.0, simulation only, [Loss of one ESC](../../03%20-%20Docs/firmware/control.md#loss-of-one-esc). Seen from the current of each ESC (FR7), confirmed by the IMU, no eRPM needed. Owner decision: the drone lands at once |
| FR7 | done on the STM32H743 in firmware 0.32.1, host tests only: `app/cur_sum.c`, [Battery](../../03%20-%20Docs/firmware/battery.md#stm32h743) |
| Bench | to do. The motor outputs of the STM32H743 are in a bench image only |

The flat octo is numbered round the ring, as FR4 asks, not as Betaflight: M1 is the front right arm nearest to the nose, clockwise.

## State before (firmware 0.25.0)

- `mixer.c` is quad X only (`MIXER_MOTORS` = 4); `MOTORS_N` is a build constant.
- DShot drives 4 or 8 outputs; `dso_init()` refuses 6.
- `CAPS.frame` knows QUAD_X, HEXA_X and OCTO_X, not the coaxial frames.

## Requirements

- **FR1 – Frame as a parameter**, read at boot, one build for all frames: quad X, hexa X, Y6, octo X flat, X8. New values for `CAPS.frame`: Y6 and X8 (numbers: firmware owner, with the app).
- **FR2 – Mixer from a table** (roll, pitch, yaw factor per motor). Keep the priorities of `mixer_quadx()`: roll and pitch, then yaw, then collective. The yaw room of the quad (`2 * |yaw|`) does not hold for every frame: compute it from the table. The limit of F12 applies to every motor.
- **FR3 – Motor-to-output map** as a parameter: any motor on any of the 8 outputs (1–4 = ESC A, 5–8 = ESC B). Refuse to arm when an output is used twice or missing.
- **FR4 – Default maps.** They decide whether the aircraft survives the loss of one ESC (calculated):

| Frame | ESC A | ESC B | After the loss of one ESC |
|---|---|---|---|
| X8 | the four upper motors | the four lower motors | 50 % of the thrust, controllable |
| Octo X flat, motors 1–8 round the ring | 1, 2, 5, 6 | 3, 4, 7, 8 | 50 % of the thrust, controllable, weak on one axis |
| Hexa X, Y6 | 1–4 | 5, 6 | not guaranteed |

  Never use alternate motors (1, 3, 5, 7) or half a ring (1–4) on ESC A of a flat octo: it cannot be controlled after a loss.
- **FR5 – Six motors:** run DShot with 8 outputs, the two unused ones always at stop, never tested as missing.
- **FR6 – Loss of one ESC** (second step): when all four outputs of a link lose eRPM and telemetry in flight, change to the mixer table of the remaining motors and land. Needs a healthy thrust-to-weight ratio of at least 3.
- **FR7 – Current:** CUR A and CUR B are read apart and added; zero both before arming (offset up to about 2.1 A each, with the 10 mV/A of the ESC of 2027-01-01).

## Acceptance

- Host tests per frame: pure roll, pitch and yaw give no other torque; saturation keeps roll and pitch; wrong maps are refused.
- Bench, propellers off: motor test turns the right motor in the right direction on both links.
