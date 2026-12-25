# DShot motor outputs

The next flight board drives **brushless** motors through ESCs with the AM32 firmware. The ESCs take their throttle as
a digital frame, **DShot**, and not as a PWM duty.

**Status.** The portable part is written and tested on the PC: frames, timer ticks, DMA buffer, arming rules. No board
uses it yet, and **no ESC has ever received these frames**. The brushed bench keeps its PWM outputs (`motors.c`),
unchanged.

| File (`App/control/`) | Role |
|---|---|
| `dshot.c/.h` | pure functions: frame and checksum, throttle mapping, ticks from the timer clock, DMA words, stop frame for a fault handler |
| `dshot_out.c/.h` | the rules: arming, motor test, special commands, one-shot frames, for 4 or 8 motors |

No HAL and no RTOS. The timer, the DMA and the pins belong to the board.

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
| 1…4 (ESC link A) | 0 | CCR1…CCR4 |
| 5…8 (ESC link B) | 1 | CCR1…CCR4 |

## Rules

Each control step calls one of `dso_throttle()`, `dso_test()`, `dso_idle()`, then starts one DMA transfer with the
buffer of `dso_take()`.

- **No repeated throttle.** The throttle is an argument and is not stored. `dso_take()` gives each frame **once**. If
  the control loop stops, there is no frame, and the ESC stops by its own time-out: 0.5 s in AM32, read in its
  source code. The owner accepted 0.5 s on
  2026-12-25 (requirement F6 of `HANDOVER_INDOOR.md`, which asked for 0.3 s). To be measured on the bench.
- **ARM only after 1.5 s of stop frames** without a break. The ESC needs about 1 s of them to arm. A pause of more than
  100 ms starts the count again, because the ESC may have timed out.
- **KILL.** The latch is an argument of the step: that very frame is a stop, and the outputs disarm.
- **Motor test** only while disarmed, one motor, at most 20 %.
- **Commands** only while disarmed. Each is sent 10 times, as the ESC wants at least 6 equal frames for a setting.
  Allowed: beeps, direction, 3D mode off, save. Refused, among others: 3D mode on (half of the throttle range would
  turn backwards) and the programming mode (the next throttles would be written into the settings of the ESC).

## Rules for the board

- The DMA is in **normal mode, never circular**: circular would send the last throttle for ever with the CPU stopped.
- The buffers (`dso_mem_t`) are in a memory that the DMA reads and the data cache does not cover.
- Compare preload on. The timer starts after the DMA is armed, and stops, or stays at compare 0, after the last slot.
- A new transfer starts only when the one before has ended.
- **Fault handler:** stop the DMA, then send `dshot_burst_stop()` from a buffer of the handler's own.

## Not done yet

- The binding on the STM32H743, and the change of `motors.c` to use it.
- **Bidirectional DShot** (speed of the motor on the same wire). It turns the line round (high at rest, inverted
  checksum) and needs an input capture: the decoder depends on how the edges are captured, so it comes with that
  design.

## Tests

`make dshot_test` in `00 - FC_FW/Tests/host`: published frame values, all the 2048 values read back from the pulse
widths, ticks for timer clocks from 16 to 280 MHz, and the rules against a model of an ESC that arms after 1 s of stops
and stops after 0.5 s without frames.
