# 0029. The axes of the compass are left-handed

- **Status:** Accepted; checked against data sheet, two other autopilots and simulation, not on a board
- **Date:** 2026-12-31
- **Corrects:** [ADR 0019](0019-two-compasses.md), mounting table of the GPS compass

## Context

The IIS2MDC and the LIS2MDL, the same chip, have a left-handed set of axes: seen from above, x, y and z do not follow the rule of the
right hand. So the matrix from sensor to body is a rotation **and a mirror**, with determinant −1. PX4 and ArduPilot do the same: their
drivers change the sign of z right after the read.

All our matrices were rotations. `calibMagAxes` tried only the 24 of them, and when none can be right the best one is the right matrix
with all the signs changed: it fits just as well, because the gyro cannot tell a field from its opposite. The offset changes sign too.

The field then points backward and up instead of forward and down. The estimator takes its reference from the first samples, so
nothing looked wrong: tilts and turns are right, only **the heading is off by 180°**. For position hold and return to home, that means
flying away.

## Decision

1. Every matrix of a compass has determinant −1. A host test checks it (`test_imu.c`).

    | Sensor | x | y | z | Matrix |
    |---|---|---|---|---|
    | flight board rev A (top) | right | backward | up | `BOARD_MAG_MAP` = `{0,-1,0, -1,0,0, 0,0,1}` |
    | GPS board rev A, rev C (bottom) | right | forward | down | `APP_GPS_MAG_MAP` = `{0,1,0, -1,0,0, 0,0,-1}`, default |
    | GPS board rev B (bottom) | left | backward | down | `{0,-1,0, 1,0,0, 0,0,-1}`, at build time |
    | X-NUCLEO-IKS4A1, bench | backward | left | up | `MAG_AXIS_MAP` = `{-1,0,0, 0,1,0, 0,0,1}` |

2. `MAG_HARD_IRON` of the bench changes sign with its matrix.
3. The driver gives the axes of the data sheet, as before: the mirror is in the matrix, in one place.

## Consequences

- **A compass calibration saved by firmware 0.49 or older is wrong: do it again.** With the old offsets the heading can be off by more
  than 100°.
- The bench matrix follows from the measurement of October 2026 and the mirror. Those of the two boards come from the layout. On
  the first board: nose to magnetic north, then to the east, then tilts of 20° ([axes of the board](../firmware/h7.md#axes-of-the-board)).
- `flight_loop_ref.txt` was written again: the simulated sensor follows the new matrix.

## Alternatives considered

- **Change the sign of z in the driver**, as PX4 does: the matrices would be ordinary rotations. But the raw values on the console
  and in the logs would no longer be those of the data sheet, and the hardware handover gives its tables in those axes.
