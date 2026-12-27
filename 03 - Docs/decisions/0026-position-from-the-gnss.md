# 0026. Position from the GNSS: a small filter of its own, and a check of the compass

- **Status:** Accepted; in firmware 0.48.0, tested in simulation only
- **Date:** 2026-12-27
- **Extends:** [ADR 0014](0014-gnss-input.md), step 2, and [ADR 0019](0019-two-compasses.md) for the heading

## Context

The solution of the receiver comes 5 times per second and is late. Until firmware 0.47 the drone only showed it: outdoors it drifted with
the wind in every hover. To hold a point the flight core needs a position and a velocity at every step, and it must know when not to
trust them.

A position hold is also the first function that a wrong compass can make dangerous. With the optical flow the heading does not matter,
because the flow measures in the axes of the drone. The GNSS measures north and east: with a heading wrong by more than about 60° the
drone pushes away from the point and accelerates.

## Decision

1. **A filter beside the attitude one** (`filters/pos_est/`): position, velocity and acceleration bias on true north and west. It
   predicts with the acceleration of the IMU and corrects with position and velocity of the receiver, and with the optical flow when it
   measures. The attitude filter does not change.
2. **Late solutions:** a solution is compared with the state of the moment it was taken, from a history of 0.4 s.
3. **Usable** only after 5 good solutions in a row (3 m and 0.5 m/s or better), until 5 m or 1 m/s, or 1.5 s without a good one. A
   solution that does not fit is refused; if they disagree for 1 s the filter starts again from the receiver, and the held point moves by
   the same step: the drone does not run after a jump.
4. **True north:** the declination comes from a table of the World Magnetic Model 2025 in steps of 10° (`filters/declination/`).
5. **Check of the heading** (`filters/heading_watch/`): over 1 s, the change of velocity of the accelerometer turned with the heading
   must be the one of the receiver. Above 40° the position is not used until the disarm.
6. **No calibrated compass that measures at the arming, no position hold.** The flight without it stays possible.
7. **Home** is the place of the arming, or the place where the drone still stands when the position comes later. Never a place in the air.
8. **Indoors the GNSS is never used.**

## Alternatives not chosen

- **Position and velocity inside the attitude filter.** One filter would also learn the heading from the motion. But an error of the
  receiver would then reach the attitude, which every flight mode needs, and the covariance of today would have to be tuned again.
- **Only the position of the receiver, without the IMU.** At 5 Hz and with this delay the velocity loop would have to be much slower.
- **Correct the heading with the motion.** The check has the angle, but it is known only after some acceleration, that is, when the
  drone already moves the wrong way. To be considered again with real logs.
- **The declination as a parameter.** The pilot would have to know it, and to change it on a journey.

## Consequences

- In simulation (**assumed** plant, receiver and wind): a point held within 2.5 m for 40 s up to 9 m/s of wind, most of it the wandering
  of the receiver itself. With solutions 20 to 400 ms late the hold stays stable.
- A heading wrong by 45° or more is found, in simulation, during the take-off or in the first 8 s of the hover. By then the drone has reached up
  to 2 m/s in still air. **Then it holds the height only and goes with the wind**: the pilot must fly it.
- Errors between 25° and 40° are not reported. In the simulation the hold still works with 25°.
- In a still hover without wind the check has nothing to compare. It needs changes of speed.
- The table of the declination is within 2° of the model up to 50° of latitude, and within 9° up to 60°. Beyond, the error can be large.
  The numbers are the ones of the middle of 2027.
- 1 KB of flash for the table, about 1 KB of RAM for the filter.

## Not yet confirmed

The delay of the receivers (0.12 s, taken from other firmwares), the noise values, and every figure above, until the first flights
([issue #198](https://github.com/ACwing-UAV/ACwing_FW/issues/198)).
