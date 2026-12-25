# 0016. STM32H743 for the flight, STM32WB5MMG as BLE bridge: repository structure and serial link

- **Status:** Proposed. The portable code of the link (§3, §4) is implemented and host-tested, and both ends
  are written; nothing has run on hardware. The time of the app
  in the RC frame (§5) is accepted and implemented (firmware 0.26.0)
- **Date:** 2026-12-24

## Context

The flight firmware runs on an STM32WB55: one chip with the radio and the application. The rev A board designed
around it is archived and was never built. The next flight board has two MCUs:

| MCU | Work |
|---|---|
| **STM32H743** (Cortex-M7) | sensors, estimators, flight core, motors (DShot to the ESCs), log, USB |
| **STM32WB5MMG** (module with an STM32WB55 and the antenna) | Bluetooth only |

They are connected by USART3 with CTS and RTS, `WB_NRST` and `WB_BOOT0`.

The indoor drone has no radio receiver, so everything the pilot orders goes through the bridge. `HANDOVER_INDOOR.md`
asks:

- F1: silence timers in the flight MCU, restarted only by frames **of the phone**;
- F3: the bridge does not repeat or invent RC frames, old ones are dropped, KILL goes first;
- F4: the bridge is supervised and reset;
- test 8: motors off within 0.15 s of a KILL, with the telemetry running;
- test 10: RC frames held in the bridge for 1 s and then released are dropped.

`App/` was kept free of the HAL and of the RTOS where possible ([ADR 0005](0005-drivers-and-bsp.md)). Compiled for the
Cortex-M7, all its portable sources pass. Six files still include the HAL or the CMSIS-RTOS2 header.

## Decision

### 1. One repository, two new projects

| Folder | Content |
|---|---|
| `00 - FC_FW/` | unchanged: the CubeIDE project of the WB55 bench, and `App/`, the only copy of the shared code |
| `04 - FC_H7_FW/` | flight MCU: `bsp/`, one folder per board (NUCLEO-H743, flight board), start-up, linker script, Makefile. It compiles `../00 - FC_FW/App` without its `bsp/` |
| `05 - BRIDGE_FW/` | bridge: the ST BLE stack and the GATT service of `00 - FC_FW`, built for the WB5MMG |

The files used by both MCUs are in `App/telemetry/bridge_*`. Files for the H7 only do **not** go in `App/`: the
CubeIDE project of the WB55 compiles everything it finds there.

The CI compiles the portable sources for the Cortex-M7 now (`Tests/target/build_m7.py`), before the H7 project
exists, so that a new dependency on the WB55 is found in the PR that adds it.

### 2. The bridge is a pipe, the flight MCU decides

The bridge knows the radio, the priorities and the age of a frame. It does not know the state of the flight. The
queues of the telemetry, the protocol and all the failsafes stay in the flight MCU.

### 3. The link

Described in [Link to the BLE bridge](../firmware/bridge-link.md). The choices:

- **COBS frames with a CRC-16.** A damaged frame can never hide the next one.
- **Priorities:** KILL, newest RC, commands, HEARTBEAT, then the frames of the bridge itself.
- **KILL is repeated** every 5 ms **until acknowledged**, never dropped for its age, independent of queues and
  window. It sets a latch in the receive interrupt, which the motor output reads. It overtakes the queue, so the
  start commands (ARM, TAKEOFF, …) written before it are dropped.
- **Age, not time.** Each frame carries how long it waited in the bridge. The two clocks are not compared.
- **RC and HEARTBEAT above 100 ms are dropped and do not restart the silence timers.** ARM, TAKEOFF, LAUNCH, FLIP and
  MOTOR_TEST expire after 500 ms. Both ends check.
- **Window for the telemetry:** at most 1 KB waits in the bridge.

### 4. Supervision

The bridge sends its STATUS at 10 Hz only while its BLE thread and its radio core answer. Missing for 0.5 s: the
flight MCU resets it, at most once every 3 s, and also at its own start. Arming needs a healthy bridge. STATUS never
restarts the silence timers.

### 5. Time of the app in the RC frame (accepted 2026-12-25)

The age starts when the bridge takes the time of arrival. A frame held before that point, in the phone or in the
radio core, looks fresh when it is released, and test 10 would not fully pass.

The app writes its own time in the `seq` byte of RC (0 until now), in units of 10 ms, 8 bits. The flight MCU compares the
time between frames with the time between their arrivals ([rule](../firmware/flight-core.md#time-of-the-app)).

- 0 stays "no time", for older apps. The values go from 1 to 255, so a turn is 2.55 s.
- After a silence, a delay near a multiple of 2.55 s looks like none. The silence timers have started the landing by then.
- HANDOVER_FW, the app, the simulator and the firmware changed together.

Two things differ from the first proposal:

- **The delay is taken off the arrival time, and frames are dropped only above 250 ms**, not above 100 ms. With a
  sharp limit at 100 ms, a tired link that still flies (120 ms) would have been a silent app, and would have landed
  the drone. 250 ms is where the sticks are not used any more.
- **HEARTBEAT carries the time too.** A held HEARTBEAT hides a lost link as well as a held RC.

## Consequences

- One copy of the flight code, tested on the PC, for two boards. The WB55 bench keeps working while the H7 starts.
- The PR that breaks the Cortex-M7 build fails in the CI.
- A second firmware must be versioned, loaded and updated. [ADR 0015](0015-firmware-and-app-updates.md) covers the
  WB55 and the Flow board only: its flash map does not apply to the H7, and the update of the bridge through the
  flight MCU is not designed yet.
- The wire adds at most 0.23 ms to a KILL (calculated).
- Rules for the two projects that the shared code cannot check: the time of arrival taken in the interrupt, one clock
  in the flight MCU, the latch read before every motor output. **The last one is open**: the H7 has no motor output yet.

## Validation

`bridge_test` (host, both ends and a wire that loses, corrupts and cuts frames):

| Case | Result |
|---|---|
| every single-bit error in a frame; every cut; 100 000 bytes without an end; noise | nothing wrong accepted, the KILL that follows always arrives |
| KILL with the command queue full, RC running, no window | latch set within 1 ms |
| ARM, TAKEOFF, LAUNCH, FLIP, MOTOR_TEST waiting when a KILL is written | dropped, LAND passes |
| KILL with about half of the frames destroyed, 500 times | mean 5.5 ms, worst 41 ms, all acknowledged within 0.2 s |
| 100 s of RC at 25 Hz, bridge clock ±100 ppm, over the wrap of its counter | none dropped, silence never above 42 ms |
| RC held 1 s **after** its time of arrival was taken | dropped, silence timers not restarted |
| RC held 1 s **before** it | accepted: the known limit of §5 |
| phone gone, bridge alive | the silence grows normally |
| telemetry, losses in both directions, bridge restarted | the buffer never overflows, the stream starts again |
| BLE thread or radio core blocked | reset within 0.86 s; never two resets within 3 s |
| KILL while the protocol task of the flight MCU is blocked (`link_test`) | disarmed within 8 ms, an ARM written before it does not arm |

Not verified, it needs hardware: the baud rate and the flow control on the real wires, the times marked [E] in the
page of the link, the supervision of the real BLE stack.

## Alternatives considered

- **The H7 in the CubeMX / CubeIDE project of the WB55.** Two HALs in one project, and the checks on the generated
  files would no longer hold. Rejected.
- **`App/` moved to the top level now.** Cleaner, but it touches every path of the project, of the CI and of the docs
  while other work is open. It can be done later.
- **A repository for the bridge.** The two ends of the link would drift apart. Rejected.
- **The telemetry frame (`A5 5A`, length, CRC) on the wire.** One wrong bit in the length can swallow the KILL behind
  it. Rejected.
- **Synchronised clocks.** More state and more ways to be wrong, for the same information as the age.
- **Acknowledge and repeat for every frame.** An RC repeated is an old RC, and the commands already have the ACK of the
  app protocol. Only KILL has it on the link.
- **Queues of the telemetry in the bridge.** Seconds of old frames would wait there, with the ACKs behind them.
