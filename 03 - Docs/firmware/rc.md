# RC receiver

Firmware 0.8.0. The drone can be flown by a radio transmitter through a receiver on the flight controller, as well
as by the app. This page covers the input (protocols, channels, link state), the STICKS calibration, the switches,
the arbitration between the radio and the app and the radio failsafe (HANDOVER_FW §6).

| Module | What |
|---|---|
| `App/drivers/rc/rc_crsf.c`, `rc_sbus.c`, `rc_ibus.c`, `rc_dsm.c` | one parser per protocol, byte by byte |
| `App/control/rc_input.c` | protocol selection, channel map, normalisation (with the STICKS calibration), failsafe, staleness, link statistics; published as a latest value (`latest.h`) |
| `App/control/cal_sticks.c` | STICKS calibration procedure (centres, ranges, AUX positions), driven by `calib_mgr.c` |
| `App/control/input_arb.c` | who flies: the app or the radio |
| `App/control/radio_fs.c` | radio failsafe |
| `App/control/rc_switches.c` | arm switch (AUX1), mode switch (AUX2) |
| `04 - FC_H7_FW/bsp/rc_uart.c` | STM32H743: UART4, DMA into a ring (firmware 0.47.0) |
| `App/app/rc_task.c` | **RcTask**: the receiver and nothing else (2 ms) |

## Wiring

**ACwing FC rev A (STM32H743):** UART4, PD0 → connector **J5** (1 GND, 2 5 V, 3 output of the receiver, 4 not used).

**NUCLEO-H753ZI bench:** the same pin, D67 ([wiring](https://github.com/ACwing-UAV/ACwing_FW/blob/main/04%20-%20FC_H7_FW/README.md#radio-receiver-on-the-nucleo)).

## Protocols (parameter `rcProtocol`, 100)

| Value | Protocol | Serial | Receivers (examples) |
|---|---|---|---|
| 1 | **CRSF** | 420 kbaud 8N1 | ExpressLRS of any brand (RadioMaster, BetaFPV, Happymodel, Jumper, iFlight), TBS Crossfire / Tracer |
| 2 | **SBUS** | 100 kbaud 8E2, **inverted** (the UART inverts RX) | FrSky ACCST/ACCESS (X8R, R-XSR, Archer), Futaba FASST/FHSS, RadioMaster / Jumper / FlySky SBUS receivers |
| 3 | **i-BUS** | 115200 8N1 | FlySky FS-iA6B, FS-iA10B, FS-X6B |
| 4 | **DSM** | 115200 8N1 | Spektrum DSM2 / DSMX serial satellites |
| 0 | none | – | – |

Changing the parameter reopens the UART with the new settings (RcTask, within 0.2 s).

Not supported yet: FrSky F.Port and SmartPort telemetry, Spektrum SRXL2, ImmersionRC Ghost (GHST), CRSF telemetry
back to the transmitter.

## Channels

- Order (`rcMap`, 101): **AETR** (roll, pitch, throttle, yaw: ExpressLRS, Crossfire, FrSky) or **TAER** (throttle,
  roll, pitch, yaw: most Spektrum, Futaba, FlySky). AUX1–AUX4 are the next four channels.
- Sticks are normalised to the app's RC scale: −1000…1000, throttle −1000 at the bottom, pitch + forward, yaw +
  right; 1500 µs is the centre, 1000/2000 µs the ends until the STICKS calibration is saved.

## STICKS calibration

```mermaid
stateDiagram-v2
  [*] --> Centres: CAL_START(8)\n(receiver linked)
  Centres --> Ranges: CAPTURE\n(valid frame: centres stored)
  Ranges --> Ranges: CAPTURE refused OUT_OF_RANGE\n(< 350 us each side)
  Ranges --> Done: CAPTURE\n(every end reached)
  Done --> [*]: CAL_SAVE (flash, cfg v3)
  Done --> [*]: CAL_ABORT (previous calibration back)
```

With a calibration each stick is scaled around its own centre, $s = 1000\,(u-c)/(u_{max}-c)$ above the centre and
$1000\,(u-c)/(c-u_{min})$ below, clamped to ±1000; the throttle linearly over $[u_{min}, u_{max}]$. Offsets of the
transmitter trims and end points shorter than 1000/2000 µs are therefore removed. The threshold of 350 µs each side
refuses a calibration made with the sticks moved only part of the way (a full deflection would be scaled beyond
1000, the stick saturated over most of its travel). The AUX channels are not scaled; the calibration only reports
how many positions each switch has (`auxPos`).

## Switches

| Channel | Use | Parameter |
|---|---|---|
| AUX1 | arm switch: off → on arms (if seen off before), on → off disarms on the ground, kills in the air | `rcArmSwKill` (102) |
| AUX3 or AUX4 | [KILL switch](#kill-switch) | `rcKillSw` (121), **off by default** |
| AUX2 | flight mode, 3 positions (2-position: low/high) | `rcModeMap` (103), **off by default** |

Arm and mode switches: edges only, acting only while the radio has control; refusals are EVENT 9 (HANDOVER_FW §6, §11).

```mermaid
flowchart LR
  RX["rc_input<br/>(RcTask)"] -->|sticks, AUX, link| ARB["input_arb<br/>who flies"]
  APP["app RC"] --> ARB
  ARB -->|sticks| FC["fc_core setpoints"]
  ARB -->|radio in control| SW["rc_switches<br/>edges"]
  RX --> SW
  RX -->|KILL switch, whoever flies| FC
  SW -->|ARM / DISARM / KILL / SET_MODE<br/>no ACK, EVENT 9 if refused| FC
  ARB -->|radio in control| RFS["radio_fs<br/>failsafe"]
  RFS --> FC
```

### KILL switch

**Set it before the first flights** (`rcKillSw` = 1 for AUX3, 2 for AUX4): one movement to high stops the motors, also while the app
flies, as long as the radio is linked. It is a second way to stop the drone, independent of Bluetooth.

- With a receiver and `rcKillSw` 0 the checks before flight show a warning (item 6). It does not refuse arming (firmware 0.51.0).
- It takes 3 frames in a row, 30 to 60 ms: a damaged frame of a protocol without a checksum (SBUS) stops nothing.
- Moved while the link was down, it acts when the link is back.
- While it is high the drone does not arm (reason 30). High since the first frame, with the drone in flight, it does nothing until it
  has been low: a radio switched on late does not stop the drone.
- **Set the failsafe of the receiver to "no pulses".** One that sends a preset with this channel high stops the motors when the link is lost.

Without it there is the arm switch: off → on → off. Two movements, and the first gives the control to the radio, with its throttle at
the bottom.

## Link state

| Protocol | Lost link | Link quality |
|---|---|---|
| CRSF | no channel frame for 250 ms, or LQ 0 in the link statistics | uplink LQ, RSSI, SNR, transmitter power from the link statistics |
| SBUS | the failsafe flag, or no frame for 250 ms | 100 − % of frames the receiver lost (over 100 frames) |
| i-BUS, DSM | no frame for 250 ms (set the receiver failsafe to "no pulses") | 100 while frames arrive |

The channels of a frame that says "failsafe" are presets of the receiver, not the pilot: they are not used (firmware 0.28.0;
before, the drone flew them for 0.25 s). An **i-BUS or DSM receiver that holds the last values** sends frames that look
good: the firmware cannot tell, and the radio failsafe never starts. Set it to "no pulses", and test it before a flight:
transmitter off, propellers removed, CHECKS item 6 must warn.

The AppTask reports it: CAPS sensor bit 9 once a receiver has been seen, the SYSTEM frame link fields (LQ, RSSI,
SNR, packet rate, transmitter power), CHECKS item 6 (WARN below 70 % or with the link lost).

## Tests

`make rc_test`: the STICKS procedure and scales, the KILL switch, the other switches (edges, switch on at power-up, take-over, link loss,
kill, mode maps), each parser on frames built as the receivers send them (CRSF CRC, SBUS flags and resync after noise,
i-BUS checksum, DSMX 2048 and DSM2 1024 with the frame gap), the channel maps, the scales, failsafe, staleness,
SBUS link quality, the restart after a pause. `host_test` feeds a CRSF receiver to the AppTask: CAPS, SYSTEM and
CHECKS item 6, and runs the switches through the flight core (arm, disarm, kill, KILL switch with the app flying, refusals as EVENT 9, mode maps).
`power_test` runs the STICKS calibration through the CALIB protocol and saves it. The UART
binding (`rc_uart.c` of the STM32H743) has **not been run on hardware**. It has a test on a model of the registers:
`rc_uart_test` in `04 - FC_H7_FW/Tests` (settings of the four protocols, ring, errors, one i-BUS frame up to the sticks).
