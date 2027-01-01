# DShot motor outputs

The next flight board drives **brushless** motors through ESCs with the AM32 firmware. The ESCs take their throttle as
a digital frame, **DShot**, and not as a PWM duty.

**Status.** Frames, rules and the driver are written and tested on the PC. **No ESC and no oscilloscope has ever seen
these frames.** The outputs are only in the bench image, `MOTORS_ENABLE=1` in `04 - FC_H7_FW`.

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
  stops to arm. Later, ARM needs 1.5 s of stops after a disarm or a motor test, 0.5 s after a short [tone](#tones-on-the-ground). Until then the app shows "checks failing".
- **KILL.** The latch is read right before each frame: that very frame is a stop, and the outputs disarm. In the simulation at
  most 2.1 ms pass from the latch to the frame.
- **One frame per turn** of the flight loop, about 480 per second, with the newest command. Armed and without a new command:
  no frame. Disarmed: stops at every turn, also without an IMU and during its restarts.
- **Motor test** only while disarmed, one motor, at most 20 %.
- **Commands** only while disarmed. Each is sent 10 times, as the ESC wants at least 6 equal frames for a setting.
  Allowed: beeps, direction, 3D mode off, save. Refused, among others: 3D mode on (half of the throttle range would
  turn backwards) and the programming mode (the next throttles would be written into the settings of the ESC).

## Tones on the ground

AM32 plays a tone with the motor when it receives a beep command, if it is armed and the motor is stopped. The flight core uses it as
a loudspeaker, for who has no app in the hand (firmware 0.56.0; `control/motor_tones.c` which tone, `control/fc_tones.c` when).
**Simulated only.** The image that is distributed has the motor outputs off, so it plays nothing.

| On the ground, motors stopped | Tone | Motors |
|---|---|---|
| the app asks for it: "Find the drone" (FIND, 120 s at most) | siren (BEEP3, 0.6 s) every 5 s | all |
| the last flight ended without app and radio, and both are still silent after 10 s | siren every 5 s, until one is back | all |
| ARM or LAUNCH refused | falling (BEEP2, 0.3 s), once | all |
| a motor or an ESC out of the mixer until the restart, or a motor that stopped since the last ARM | falling, every 10 s | **only the faulty one**, in turn if more |
| battery critical or worse | falling, every 10 s | all |

One reason at a time, in this order.

- The tone is a small current in the windings: the motor does not start, but **the propeller may twitch**. Hands off.
- **Never in flight**: an ESC with a turning motor ignores the command. There the [buzzer](h7.md#leds-and-buzzer) speaks.
- **Silent** in a motor test, in a calibration, during a firmware update or a write to the flash, with a PC on the cable, with the
  KILL switch of the radio on, and after a KILL until the next ARM, LAUNCH, TAKEOFF, motor test or FIND.
- `motorTones` (124) 0 switches them off. FIND plays anyway: it is an order.
- A crash counts as a flight without a link also when the link goes within 60 s. A pilot who lands and then closes the app hears nothing.
- **Battery only low: no tone.** The drone can still arm, and each tone refuses ARM for a moment.
- After the falling tone ARM needs 0.5 s of stops. **After the siren 4 s**: AM32 plays it with its interrupts off, may come back in
  the middle of a frame, and then restarts. To be measured on the bench.
- The tone frames have no telemetry bit, AM32 does not need it: the ESCs on one wire would answer together.
- An ESC without supply plays nothing. The LED, the buzzer and the app say the fault in any case: a silence is not "all well".
- Volume: `beep_volume` of the [AM32 settings](#am32-settings), 5 of 11. Louder heats motor and ESC: decided on the bench.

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

## Telemetry of the ESCs

Firmware 0.40.0, STM32H743. Each 4-in-1 ESC has one wire back to the board, `TLM`, shared by its four ESCs: 115200 baud, ten bytes
for each question ("KISS" format of AM32 and BLHeli_32). It gives speed, temperature of the ESC, voltage, current and charge.

```mermaid
sequenceDiagram
  participant F as Board
  participant A as ESC of motor 1
  participant B as ESC of motor 2
  F->>A: DShot frame, telemetry bit 1
  A-->>F: 10 bytes on TLM, 0.9 ms
  Note over F: at least 5 ms from the question
  F->>B: DShot frame, telemetry bit 1
  B-->>F: 10 bytes on TLM
```

| File | Content |
|---|---|
| `App/control/esc_tlm.c/.h` | the ten bytes, and whom to ask |
| `App/control/spin_watch.c/.h`, `fc_motors.c` | a motor that does not turn, a hot ESC |
| `04 - FC_H7_FW/bsp/esc_uart.c/.h` | UART5 (PB12, ESC A) and USART1 (PB15, ESC B), receive only, DMA, no interrupt |

- **One motor at a time on each wire.** The answer does not say who sends it. After a missing or wrong answer the wire stays silent for
  one turn, so a late answer is never given to another motor. About 40 values per second for each motor.
- The question goes with a stop frame too: temperature and voltage are there before ARM. Only the outputs that have a motor are asked.
- A value older than 0.2 s is "not available". A broken telemetry wire changes nothing in the flight.
- The app shows speed and temperature (`MOTORS`, `CAPS` bit ESC_TLM from the first answer). The ESC sends the electrical speed;
  `motorPoles` (120), the number of magnets of the rotor, turns it into rpm:

$$\text{rpm} = \frac{\text{eRPM}}{\text{motorPoles}/2}$$

**Set on the ESC**: telemetry at intervals **off** ([AM32 settings](#am32-settings)). With it on, the four ESCs speak by themselves and together on the same wire.

### A motor that does not turn

EVENT 57 MOTOR_STOPPED (CRITICAL, with the number of the motor), once until the next ARM. Armed, thrust asked to the motor for 1 s, and one
of these:

| Condition | Why |
|---|---|
| 5 new answers in a row (about 0.12 s) with a speed of 0, or under 10 % of the fastest of the others | a restart of 60 ms is not a stop; a blocked motor can show some low speed |
| its ESC answered after the ARM, now it has been silent for 0.5 s, and another one on the same wire answers | the question comes with the throttle: an ESC that is dead, or with its signal wire broken, does not hear it, and its motor stops |

- When all the ESCs of a wire are silent, nothing is said: it is the telemetry wire, or the whole ESC ([Loss of one ESC](control.md#loss-of-one-esc)).
- In the air, with 6 or 8 motors, the drone does not wait for this event: it goes on with the others sooner, when the torque confirms the stop
  ([Loss of one motor](control.md#loss-of-one-motor)). On a quad the event only tells: nothing keeps it in the air.
- On the ground it comes about a second after ARM and the drone disarms, cause 10 (firmware 0.41.0).
- EVENT 42 MOTOR_HOT (WARN): the ESC of that motor at 80 °C, told again only after it has been under 70 °C. It is the temperature of the ESC: the motors have no sensor.

## AM32 settings

For the ACwing ESC rev A (four AT32F421, pins of the AM32 target `AT32DEV_F421`, groups AT_B and AT_045). The target and
the settings are in [`06 - ESC_FW`](https://github.com/ACwing-UAV/ACwing_FW/tree/main/06%20-%20ESC_FW): one command builds a single image
with bootloader, firmware and settings, and another compares what is read back. Never run on a board. The values come from the
[ESC specification](https://github.com/ACwing-UAV/ACwing_HW/blob/main/00%20-%20Docs/01%20-%20ESC_Docs/ACwing_ESC_spec.md), section 6.

| Setting | Value | Why |
|---|---|---|
| Low-voltage cut-off | **off** | it stops the motors in flight; the flight controller watches the battery |
| Current limit | **off** | each controller measures the current of the whole battery, so the limit would act on the sum of the four motors |
| Telemetry at intervals | **off** | four outputs on one wire: the flight controller asks one at a time |
| 3D mode | off | |
| Current scale, offset | 15 mV/A, 0 | AM32 has 20 mV/A from the factory |
| Stuck rotor protection | **on** | the ESC has no short-circuit protection of its own, and the current limit is off |
| Voltage divider | 110 | |
| PWM | 24 kHz | less heat than 48 kHz, and enough gate voltage at 3S |
| Dead time | 400 ns or more (500 ns in the target) | |
| Poles | of the motor fitted, as `motorPoles` | |
| Direction, seen from above | M1, M4 clockwise; M2, M3 counter-clockwise | M1 rear right, M2 front right, M3 rear left, M4 front left |

- **Program each of the four, read the settings back and compare, before the boards are stacked.** All the pads are on the bottom of
  the ESC: D1–D4 SWDIO, C1–C4 SWCLK, 3V3 and GND. The flight controller cannot pass the AM32 tool through.
- At power-up the motor lines must be low, or the AM32 bootloader does not start the motor firmware. `pins_safe()` does it first of all.
- Propellers off until the direction of every motor is right. Spin motors only on a battery: a braking propeller gives energy back, and a
  laboratory supply cannot take it.

## Not done yet

- The direction commands of `dso_command()` have no button in the app: set the direction in the [AM32 settings](#am32-settings).
- A notch filter that follows the speeds of the motors. They are in the [flight log](logging.md#motors) (firmware 0.42.0).
- **Bidirectional DShot** (speed of the motor on the same wire, at every frame). It turns the line round (high at rest, inverted
  checksum) and needs an input capture: the decoder depends on how the edges are captured, so it comes with that
  design.

## Tests

| Test | What |
|---|---|
| `make dshot_test` in `00 - FC_FW/Tests/host` | published frame values, all the 2048 values read back from the pulse widths, ticks for timer clocks from 16 to 280 MHz, the rules against a model of an ESC |
| `dshot_tim_test` in `04 - FC_H7_FW/Tests` | the driver on a model of the registers of TIM3, TIM5, DMA1 and DMAMUX1: 2000 frames on eight wires, a request left over, a fault at every µs of a frame, a DMA that stops |
| `motors_test`, same folder | simulated IMU, flight loop, flight core, control, outputs, eight ESCs: ARM, 40 KILLs at different moments, motor test, IMU lost, loop stopped, 4, 6 and 8 motors |

| `make esc_tlm_test` in `00 - FC_FW/Tests/host` | the ten bytes, every wrong bit refused; four ESCs on one wire that answer after 0 to 14.5 ms, not at all or wrong: no value ever goes to another motor; the rule of the stopped motor |
| `esc_uart_test` in `04 - FC_H7_FW/Tests` | the driver on a model of the registers of UART5, USART1, DMA1 and DMAMUX1. `motors_test`: the five layouts with ESCs that answer, a blocked motor, a broken wire |

The register model comes from the reference manual as read by the same author: it does not replace the oscilloscope. Checks on the
board: [#190](https://github.com/ACwing-UAV/ACwing_FW/issues/190).
