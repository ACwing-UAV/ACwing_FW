# 0033. Guided mode: the drone flies the orders of a program

- **Status:** Accepted. Firmware written (0.59.0, speeds 0.60.0), tested in simulation only: never flown
- **Date:** 2027-01-02

## Context

Three users need the same thing from the flight controller: blocks in the app for beginners, a Python library, actions of ROS 2. A computer on board ([ADR 0032](0032-computer-on-board.md)) would be a fourth. They all want to say "go 1 m ahead", "turn left by 90°", and to know when it is done.

Until 0.58 the firmware had take-off, landing, hover and the sticks. A program that moves sticks would close the position loop over Bluetooth, with its delays and its gaps.

## Decision

**The flight controller flies the whole order; the program only waits for its end.** A late or lost message makes the program slower, not the flight worse.

| | |
|---|---|
| `GUIDED` 0x1E | `on u8, radius u8` (m, 0 = 5). The **pilot** allows it, in the air |
| `MOVE` 0x1F | `id u8, forward, left, up i16` (cm), `turn i16` (0.1°, + to the left), `speed u16` (cm/s, 0 = 50, at least 10) |
| `VELOCITY` 0x28 | `forward, left, up i16` (cm/s), `turn i16` (0.1°/s). Since 0.60.0, [below](#a-speed-instead-of-an-order) |
| Event 62 GUIDED_DONE | the id of the order |
| Event 63 GUIDED_ENDED | why, and the id of the order cut short |

Bluetooth only, as every flight command. Bytes and answers: [HANDOVER_FW](https://github.com/ACwing-UAV/ACwing_FW/blob/main/02%20-%20Tools/02%20-%20App/HANDOVER_FW.md) §5.

**Arming is not in it.** A program starts when the pilot has armed. `TAKEOFF` and `LAND` are the commands that exist.

### One order

- One at a time: a second one gets `BUSY`. The same id again is answered but not flown twice, and its end is told again: the phone may repeat when an answer is lost.
- It starts from the **goal of the one before**, not from where the drone is, so the errors of the single moves do not add up. "Forward" is the heading at the start of the order, also if the order turns as well.
- Done: at the goal and at rest for 0.5 s. Indoors within 10 cm, outdoors within 80 cm (the position of the receiver wanders by about a metre), height within 10 cm, heading within 3°.
- Then the drone hovers on the goal until the next one.

### A speed instead of an order

For programs that look and correct: a camera on board, the navigation of ROS 2.

- It holds for 0.5 s. A program that is silent stops the drone, which stays in the mode. Four zeros stop it at once.
- The goal itself moves, with the same 0.8 m/s² as an order, and never runs more than 0.5 m ahead of a drone that cannot follow. Where it stops, the next order starts.
- Nothing is refused for where it leads: the drone slows down and **stops at the radius** and at the two heights. Along the circle and back it still moves.
- Not together with an order: `BUSY` for the second one.
- The height follows a climb rate, as with the stick of the pilot. A height that runs ahead gave 0.25 m more after the stop (sitl).
- Pushing against something for 6 s ends the mode, as for an order.

After the last speed the drone goes on for 0.5 s and then brakes: 0.5 m at 0.5 m/s. Every lost message is distance, so for "go 1 m ahead" an order stays better.

### What ends it

| Cause | The drone | Event |
|---|---|---|
| The pilot moves a stick, or the radio takes control | in the hands of the pilot, position hold | 2 |
| HOLD, LAND, RTH, a mode, KILL; any failsafe: link, sticks, battery, ToF, flow, ESC; a motor lost | does that | 3 |
| No horizontal position for 1 s | hovers | 4 |
| Not closer to the goal for 6 s: an obstacle, too much wind | hovers | 5 |
| `GUIDED` off | hovers | 1 |

After it, a `MOVE` is refused until the pilot allows the mode again. **A program never gets the drone back by itself.**

### Limits

- The goal must be within the radius around the place where the mode began, at least 0.4 m over the floor, and 0.2 m under the height limit. Otherwise the order is refused, not shortened.
- `maxHSpeed`, `maxClimb`, `maxYawRate`, beginner, 2 m/s indoors, the largest distance from home: as for the pilot.
- **The drone does not see walls.** The radius counts from the start, and it is the pilot who knows the room.
- Indoors the position is the sum of the speed of the optical flow: a few cm of error per metre, more on a floor without texture. Nothing corrects it.

### How it moves

A point runs on the straight line, speeds up and brakes at 0.8 m/s²; the drone follows it. Three things came out of the simulator:

| Tried | Result for 1 m |
|---|---|
| Speed proportional to the distance from the goal | 6.6 s: the integrator of the velocity loop takes seconds to forget the start |
| Following the moving point | overshoot of 0.2 to 0.4 m, and it swings |
| The same, and the control law is told the acceleration of the point; what it follows waits 0.3 s, as the tilt does | **3.5 s, 3 cm** |

So the reference of the control law has two new fields, `vel_exact` and `acc_ff` ([`ctl_api.h`](../firmware/control.md)). A law that ignores them still flies, less precisely. The 0.3 s are the delay of the simulated drone: to be checked on the first logs.

## Consequences

- The app has the blocks and the slide that allows the mode (`src/programs`), tried on the simulator of the app only. The pilot arms and takes off first; the program starts with a third gesture, and its "take off" block then only corrects the height.
- The app shows the position of the drone from the speed it reports, 5 times a second: a drawing, not a measurement.
- Python and ROS 2 on a PC have no way to the drone in flight yet: USB blocks the arming, and Bluetooth belongs to the phone. Passing the orders through the phone is the next study.
- First flight of an order: after the position hold by hand works ([#193](https://github.com/ACwing-UAV/ACwing_FW/issues/193)).

## Alternatives considered

- **Only speeds** ("0.5 m/s ahead for 2 s"). Every gap of the link becomes metres. They came later, next to the orders, for the programs that need them.
- **Upload a list of orders.** Flies without the phone, but blocks with conditions ("if the battery is under 30 %") would need an interpreter in the flight controller.
- **Coordinates instead of moves.** Right outdoors with the GNSS. Indoors there is no origin that lasts.
