# 0019. Two compasses: one gives the heading, the other one checks it

- **Status:** Accepted (2026-12-26); in firmware 0.38.0, tested in simulation only
- **Date:** 2026-12-26
- **Extends:** [ADR 0014](0014-gnss-input.md), which chose the GPS compass as the primary one
- **Corrected by:** [ADR 0029](0029-left-handed-compass.md): the direction of the sensor z in the mounting table is wrong

## Context

The compass of the GPS board was read and not used. The one of the flight controller is close to the ESC currents: the
hardware specification of the flight board rev B expects errors of tens of µT under load, as large as the horizontal field of
the earth (about 25 µT). It cannot replace the other one blindly.

## Decision

1. **One compass at a time goes into the estimator**, never an average. The module `app/compass_sel.c` chooses it.
2. **On the ground:** a calibrated compass before one that is not, then the parameter `compassPrimary` (1 = GPS). A compass is
   chosen after 1 s of samples. The change restarts the estimator, as after a calibration.
3. **In flight the compass never changes while it measures.** After 0.5 s without samples:

    | The other compass | Heading from | EVENT 56 |
    |---|---|---|
    | calibrated, compared, and it agreed | the other one | `1`, WARN |
    | anything else | the gyro alone: it drifts, about 6° (1 σ) in a minute | `2`, ERROR |
    | – (the first one comes back after `2`) | the first one again, after 1 s of samples | `3`, INFO |

4. **They agree** when the directions differ by less than 12° and the strengths by less than 25 %. Above 15° they do not agree.
   They are compared all the time, also in flight, with a filter of about 1 s; not in a fast turn (above 1 rad/s).
5. **No jump at the change.** The samples of the second compass are turned by the last difference and scaled to the same
   strength. The turn is about z of the drone, not about the vertical: what makes two compasses differ (mounting, iron) turns
   with the drone. In simulation, with 8° between the two and tilts of 25°, the heading error stays below 2°; with a turn about
   the vertical it reached 4 to 7°.
6. **After the landing** the choice of point 2 is made again, without the correction of point 5.
7. **Indoors in flight** no compass is used ([Heading indoors](../firmware/flight-core.md#heading-indoors)): nothing changes and
   nothing is said.
8. **Calibration:** one movement for both. The result is saved for each compass (configuration image version 5).

## Mounting of the GPS compass

The board is mounted flat with its arrow forward. The axes come from the layout of the boards, **not from a measurement**:

| GPS board | sensor x | sensor y | sensor z | `APP_GPS_MAG_MAP` |
|---|---|---|---|---|
| rev A, rev C | right | forward | up | default |
| **rev B** | left | backward | up | `{0,-1,0, 1,0,0, 0,0,1}`, to be given at build time |

On the rev B the sensor is turned by 180° with respect to the other two. With the default matrix its heading is reversed. The
FC compass shows it: the two do not agree, and the pre-flight check gives a warning.

## Consequences

- A flight board whose own compass is broken can now start and fly with the one of the GPS board.
- Without a GPS board the flight is the same as before, bit by bit (`flight_loop_ref`).
- When the two do not agree on the ground, it is a warning and does not block the arming: no function uses the heading for
  navigation yet. This must be decided again with the position hold outdoors.
- About 4 KB of RAM more, for the second fit.
- An older firmware does not read the image of version 5: it goes back to the last image of its own version, if still there.

## Not done

- **Magnetic declination.** The heading is from magnetic north. The declination comes with the horizontal estimator, which is the
  first to need true north.
- Compensation of the motor currents.

## Alternatives considered

- **Average or both in the filter.** Two sensors with different errors give a heading that nobody can explain. The owner chose
  against it in ADR 0014.
- **Change also when the two disagree in flight.** With two sensors nobody knows which one is wrong. The pilot is warned before
  the flight instead.
- **Fallback always, even without agreement.** A wrong heading is worse than a slow drift.
