# 0027. Return to home and largest distance

- **Status:** Accepted; in firmware 0.49.0, tested in simulation only
- **Date:** 2026-12-27
- **Extends:** [ADR 0026](0026-position-from-the-gnss.md)

## Context

Since firmware 0.48 the drone holds its position on the GNSS and knows where it took off. Two functions of the protocol were still
missing: RTH and the limit `gfMaxDist`. Both can start with nobody at the controls: when the app is silent, when the battery is low,
at the limit. So the question is not only how to fly home, but also when to give up.

## Decision

1. **The return is a small machine without hardware** (`control/rth.c`): climb, fly, fast descent, landing. It gives a velocity over the
   ground and a height, and the existing loops fly them.
    - Climb to `rthAlt` above the take-off, or stay higher; never above `gfMaxAlt` less 0.5 m.
    - 5 m/s at most, less with a smaller `maxHSpeed`; the speed falls with the distance in the last 10 m.
    - Above home at 1.5 m/s down to 10 m, then a normal LAND: 30 m at `landSpeed` alone would take 43 s of battery.
    - Closer than 5 m it lands where it is: the error of the GNSS is almost as large.
    - The heading stays as it is, and the pilot can turn it: the sticks keep the meaning they had when the pilot cancels the return.
2. **It stops, with a LAND on the spot, when it cannot go on** (EVENT 61 says why):

    | arg | Reason |
    |---|---|
    | 1 | no position for `fsHoverTime` (at once with `fsGpsLost` = land). Until then it hovers, and goes on if the position is back |
    | 2 | less than 2 m closer in 20 s: a headwind as strong as the drone, or motors that cannot climb |
    | 3 | no height |
    | 4 | 10 m farther than it has already been |

    Reason 4 is a wrong compass, or a wind stronger than the drone. A heading wrong by 180° turns the correction into the error: the
    drone was at 8 m/s in the wrong direction after 4 s, before the check of ADR 0026 could see it. So that landing does **not** hold
    the position, which would accelerate again: it keeps level and drifts with the wind. The GNSS is not used until the disarm.
3. **A return is not replaced by a hover or by a landing of a link failsafe.** Before, 1 s of silence turned an RTH of the pilot into
   a hover where the drone was. Only the pilot, the empty battery and a lost motor or ESC end it.
4. **The sticks cancel it only after they have been at the centre.** The pilot who flies away at the limit, or while the battery
   becomes low, has the stick pushed: that is not a decision to cancel.
5. **The limit is a limit on the speed away from home** (`control/dist_fence.c`): the speed that 2 m/s² stops in the room left. In
   POS_HOLD the drone arrives at the limit and stops; along it, and back, it flies as before. Beyond it, it moves back inside.
6. **The modes without a position go to POS_HOLD near the limit** (ALT_HOLD, ANGLE, ACRO), when they are too fast for the room left.
   They cannot stop at a point. The app sees the change of mode, as after a take-off.
7. `gfAction` adds to the stop: 0 nothing, 1 HOLD, 2 RTH.
8. **The critical battery lands on the spot from the factory** (`battCritAct` = 1, firmware 0.49.1; 0.49.0 always returned); 2 returns. Nobody knows yet whether the charge is
   enough for the way: a landing where the drone is, with some charge left, is better than one forced on the way. A return that runs
   when the battery becomes critical goes on, and the pilot can still order one.

## Consequences

- Without a home or a position there is no limit and no return: every RTH is a LAND, as before.
- **The factory values now do something:** `fsAppLong` and `fsRadio` are RTH. A drone that lost the app
  5 m from the pilot landed there; farther away it now climbs to `rthAlt`, 30 m from the factory, and comes back. Obstacles between the
  drone and home are not seen: `rthAlt` must be higher than all of them.
- With `battCritAct` = 2 the empty battery can land the drone on the way. A comparison with `rthEta` needs a measured consumption, which does not exist yet.
- A limit on the position is as good as the position: with 1 m of error of the receiver the drone was 3.7 m beyond a limit of 50 m, in
  8 m/s of wind.
- In the images with the bootloader the commands, the arming and the return are compiled for size: a slot of the STM32WB55 is almost
  full.

## Rejected

- **Landing on the spot when the wind is strong, before trying:** there is no measured wind, and the return shows it in 20 s.
- **A height that grows with the distance** (a cone): it saves battery near home, but the drone would fly lower than the height that the
  pilot chose for the obstacles.
- **Turning the nose towards home:** no sensor looks forward, and the pilot who takes over would find the sticks turned.
