# DShot motor outputs

The next flight board drives **brushless** motors through ESCs with the AM32 firmware. The ESCs take their throttle as
a digital frame, **DShot**, and not as a PWM duty.

**Status.** Frames, rules and the STM32H743 driver are written and tested on the PC. **No ESC and no oscilloscope has ever seen
these frames.** The outputs are only in the bench image, `MOTORS_ENABLE=1` in `04 - FC_H7_FW`. The brushed bench keeps its
PWM outputs (`motors.c`), unchanged.

| File (`App/control/`) | Role |
|---|---|
| `dshot.c/.h` | pure functions: frame and checksum, throttle mapping, ticks from the timer clock, DMA words, stop frame for a fault handler |
| `dshot_out.c/.h` | the rules: arming, motor test, special commands, one-shot frames, for 4 or 8 motors |

No HAL and no RTOS. The board side is in `04 - FC_H7_FW`:

| File | Role |
|---|---|
| `bsp/dshot_tim.c/.h` | TIM3 and TIM5, two streams of DMA1, pins; start of a frame; stops from the fault handler |
| `app/motor_out.c/.h` | the functions of `motors.h` over DShot: one frame per turn of the flight loop, KILL latch, reasons to refuse ARM |
| `app/with_motors.c/.h` | flight core with the outputs connected, in place of `no_arm.c` |

## Frame

16 bits, most significant first: value (11), telemetry request (1), checksum (4). The checksum is the exclusive or of
the three nibbles before it.

| Value | Meaning |
|---|---|
| 0 | stop |
| 1…47 | special commands |
| 48…2047 | throttle, 2000 steps |

Example: value 1046 without telemetry is `1000001011000110` (0x82C6).

A bit is one timer period, high for 3/8 of it (0) or 3/4 (1). With the 200 MHz timer clock of the STM32H743 at 400 MHz:

| Rate | Period | High, 0 | High, 1 | Frame |
|---|---|---|---|---|
| DShot150 | 1333 ticks | 500 | 1000 | 107 µs |
| **DShot300** (default) | 667 ticks | 250 | 500 | 53 µs |
| DShot600 | 333 ticks | 125 | 250 | 27 µs |

DShot300 is enough: the control step is 1.04 ms. `dshot_timing()` refuses a clock that misses the rate by more than
1 %.

**Duty.** 0, a negative value and NaN are a stop. Anything above 0 is 48…2047. So a motor that must keep turning in
flight needs a duty above 0: the idle duty of the mixer must be set for brushless motors before the first flight.

## DMA buffer

One burst per timer: at each update event the DMA writes four 32-bit words through `DMAR` into CCR1…CCR4. 32 bits
because TIM5 has 32-bit registers. 16 bits and two empty slots, 72 words; the empty slots leave the lines low.

| Motors | Timer | Channels |
|---|---|---|
| 1…4 (ESC link A) | 0: TIM3 | CCR1…CCR4 |
| 5…8 (ESC link B) | 1: TIM5 | CCR1…CCR4 |

## Rules

Each control step calls one of `dso_throttle()`, `dso_test()`, `dso_idle()`, then starts one DMA transfer with the
buffer of `dso_take()`.

- **No repeated throttle.** The throttle is an argument and is not stored. `dso_take()` gives each frame **once**. If
  the control loop stops, there is no frame, and the ESC stops by its own time-out: 0.5 s in AM32, read in its
  source code. The owner accepted 0.5 s on
  2026-12-25 (requirement F6 of `HANDOVER_INDOOR.md`, which asked for 0.3 s). To be measured on the bench.
- **Nothing moves in the first 4 s** of stop frames, after the start, a pause of more than 100 ms or a lost frame. The ESC may
  be starting, or have begun to listen in the middle of a frame: then AM32 restarts by itself after 2 s, and it needs 1 s of
  stops to arm. Later, ARM needs 1.5 s of stops after a disarm or a motor test. Until then the app shows "checks failing".
- **KILL.** The latch is read right before each frame: that very frame is a stop, and the outputs disarm. In the simulation at
  most 2.1 ms pass from the latch to the frame.
- **One frame per turn** of the flight loop, about 480 per second, with the newest command. Armed and without a new command:
  no frame. Disarmed: stops at every turn, also without an IMU and during its restarts.
- **Motor test** only while disarmed, one motor, at most 20 %.
- **Commands** only while disarmed. Each is sent 10 times, as the ESC wants at least 6 equal frames for a setting.
  Allowed: beeps, direction, 3D mode off, save. Refused, among others: 3D mode on (half of the throttle range would
  turn backwards) and the programming mode (the next throttles would be written into the settings of the ESC).

## Rules for the board

- The DMA is in **normal mode, never circular**: circular would send the last throttle for ever with the CPU stopped.
- The buffers (`dso_mem_t`) are in a memory that the DMA reads and the data cache does not cover.
- Compare preload on. The timer starts after the DMA is armed, and stops, or stays at compare 0, after the last slot.
- A new transfer starts only when the one before has ended, 110 µs from start to start.
- **A frame that has started is never cut.** AM32 captures 32 edges and does not look for the start of a frame. After a cut one
  it reads every next frame across two of ours, refuses them all, and stops only at its 0.5 s time-out.
- **Fault handler:** let the frame in progress end, send two stops from a buffer of the handler's own, then pins low and reset:
  0.4 ms at most. A watchdog reset cannot do it: there the time-out of the ESC decides.
- The timer stands still while the DMA is armed: a request left over from the frame before cannot shift the bits.

## Not done yet

- The commands of `dso_command()` (direction, beeps) have no button in the app: set the direction with the AM32 tool.
- Telemetry of the ESCs (separate wire).
- **Bidirectional DShot** (speed of the motor on the same wire). It turns the line round (high at rest, inverted
  checksum) and needs an input capture: the decoder depends on how the edges are captured, so it comes with that
  design.

## Tests

| Test | What |
|---|---|
| `make dshot_test` in `00 - FC_FW/Tests/host` | published frame values, all the 2048 values read back from the pulse widths, ticks for timer clocks from 16 to 280 MHz, the rules against a model of an ESC |
| `dshot_tim_test` in `04 - FC_H7_FW/Tests` | the driver on a model of the registers of TIM3, TIM5, DMA1 and DMAMUX1: 2000 frames on eight wires, a request left over, a fault at every µs of a frame, a DMA that stops |
| `motors_test`, same folder | simulated IMU, flight loop, flight core, control, outputs, eight ESCs: ARM, 40 KILLs at different moments, motor test, IMU lost, loop stopped, 4, 6 and 8 motors |

The register model comes from the reference manual as read by the same author: it does not replace the oscilloscope. Checks on the
board: [#190](https://github.com/ACwing-UAV/ACwing_FW/issues/190).
