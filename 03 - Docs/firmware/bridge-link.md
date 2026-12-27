# Link to the BLE bridge

On the next flight board the flight firmware runs on an **STM32H743**, which has no radio. A second MCU, the module
**STM32WB5MMG**, carries the Bluetooth connection with the phone. This page describes the serial link between the
two. Why it is made this way: [ADR 0016](../decisions/0016-h7-and-ble-bridge.md).

**Status.** Both ends are written: the bridge in `05 - BRIDGE_FW`, the flight end in `04 - FC_H7_FW`. They are tested on the
PC through a simulated wire, from the write of the phone to its answer. Nothing here has run on hardware, and the two serial
port drivers have not run anywhere.

```mermaid
flowchart LR
  P(("phone")) <-- "BLE" --> WB["bridge<br/>STM32WB5MMG<br/>bridge_wb"]
  WB -- "KILL, app writes + age,<br/>STATUS, CREDIT" --> H7["flight MCU<br/>STM32H743<br/>bridge_fc"]
  H7 -- "DATA, KILL_ACK" --> WB
  H7 -- "WB_NRST, WB_BOOT0" --> WB
```

| File (`App/telemetry/`) | Role |
|---|---|
| `bridge_link.c/.h` | the frames: encoder, receiver, age limits. Used by both ends |
| `bridge_wb.c/.h` | the bridge end: priorities, KILL repeated until acknowledged, downlink buffer |
| `bridge_fc.c/.h` | the flight end: KILL latch, age → time of the phone, downlink within the window |
| `bridge_sup.c/.h` | supervision: the reset of the bridge (flight MCU) and the "am I healthy" rule (bridge) |
| `bridge_tx.c/.h` | the sender of both ends: one frame at a time, cut if it does not leave within 5 ms |

No HAL, no RTOS, no allocation. The app protocol ([protocol v2](protocol-v2.md)) does not change: its bytes travel
inside the frames.

## Frames

USART3, 2 Mbaud, 8N1, CTS and RTS: 5 µs per byte.

```
00 | COBS( type u8 | counter u8 | age_ms u16 | payload 0…246 | CRC-16 ) | 00
```

- **COBS** removes every zero from the content, so `00` always is the end of a frame. A damaged or cut frame can
  never swallow the next one. A length field could: with one wrong bit it would hide the KILL that follows.
- **CRC-16/CCITT-FALSE**, the same function as the telemetry (`tlm_crc16`).
- **counter**: +1 per frame, for each direction. A gap is counted and never waited for.
- **age_ms**: how long the content waited in the sender.

| Type | Direction | Payload | Bytes on the wire | Time |
|---|---|---|---|---|
| `01` KILL | to flight | generation u16, the app's KILL bytes (6) | 17 | 85 µs |
| `02` APP | to flight | any other app write, ≤ 20 B (RC: 11) | 20 for RC, ≤ 29 | 100 µs, ≤ 145 µs |
| `03` STATUS | to flight | BLE state, reset cause, MTU, RSSI, version, window | 21 | 105 µs |
| `04` CREDIT | to flight | window: `rx_end` u16, `limit` u16 | 13 | 65 µs |
| `05` BULK | to flight | one FW_DATA of the app, up to 244 bytes, whole. Sent after everything else; 4 wait at most, the others are dropped (the app sends them again) | 9 + n | 1.3 ms |
| `10` DATA | to bridge | stream offset u16, up to 244 B | ≤ 255 | ≤ 1.28 ms |
| `11` KILL_ACK | to bridge | generation u16 | 11 | 55 µs |

## Uplink

The bridge sends in this order: **KILL**, the newest **RC**, the **command** queue (8), the app's **HEARTBEAT**, then
its own STATUS and CREDIT, last the blocks of a firmware update (BULK). It never creates or repeats an RC or a HEARTBEAT.

**KILL.** Sent at once, then every 5 ms until the flight MCU acknowledges it, however long it takes. It is never
dropped for its age and does not depend on the queue or on the window. On the flight MCU the receive interrupt sets a
latch (`bfc_kill_pending()`), which the motor output must read before every frame to the ESCs. The flight core then
takes the latch and disarms. If the KILL_ACK is lost, the repetitions of a KILL already taken are acknowledged but do
not latch again: they could stop a drone armed again meanwhile. The same generation after 100 ms without a KILL is a
new one, because a bridge that restarted counts from the start.

A KILL overtakes the command queue. So the bridge **drops the ARM, TAKEOFF, LAUNCH, FLIP and MOTOR_TEST written before
it**: otherwise they would reach the flight MCU after the KILL and start the motors again. The flight core does the same
with the commands already in its own queues: after a latch it refuses these five until the KILL comes out of the queue too,
or for 1 s ([flight core](flight-core.md#bluetooth-bridge)).

**Age.** The bridge notes when a write arrived, and puts in the frame how long it waited. The flight MCU subtracts
it from its own time. The two clocks are never compared, so they need no synchronisation. The result is the time
given to `appl_on_cmd_write()`, which restarts the [silence timers](flight-core.md) of the phone.

| Command | Dropped when older than | Why |
|---|---|---|
| RC, HEARTBEAT | 100 ms | an old stick position is not an order, and an old frame does not prove that the phone is there: **the silence timers are not restarted** |
| ARM, TAKEOFF, LAUNCH, FLIP, MOTOR_TEST | 500 ms | the app repeats after 600 ms: an expired command must not start the motors later |
| KILL, LAND, HOLD, DISARM and all the others | never | they are safe, or harmless, when late |

Both ends apply the limits. STATUS and CREDIT never restart the silence timers.

!!! note "What the age does not see"
    The age starts when the bridge can take the time of arrival. Frames held **before** that point (in the phone, in
    the radio core, or behind a blocked interrupt) look fresh to the link. The flight MCU finds them from the
    [time of the app](flight-core.md#time-of-the-app) in RC and HEARTBEAT (firmware 0.26.0). `bridge_test` checks both cases of
    acceptance test 10 of `HANDOVER_INDOOR.md`. An app without that time leaves the gap open.

    The bridge firmware must take the time in the interrupt of the radio core (IPCC), not in the BLE thread.

**On the wire.** The age is written when a frame starts. With CTS, an H7 that does not read can hold it halfway, and its
age is then wrong. The opposite direction has the same problem. So both ends cut a frame that has not left within 5 ms, and put one byte `FF` before the next one.
Without that byte, a frame cut just before its last `00` would be complete: the next `00` would close it, and an old RC
would look fresh (found by `bridge_app_test`). The UART also holds one byte that CTS has stopped, perhaps that last `00`:
the drivers switch the UART off for a moment to discard it.

**In reception** the drivers read the DMA memory at every `00` and also at every pause: the interrupt of the `00` can come
before the DMA has stored it, and the frame, perhaps a KILL, would wait for the next one.

## Downlink

The HI and LO queues of [BLE telemetry](ble.md) stay on the flight MCU. The bridge has room for only 1 KB, and tells how
much it can take (`limit`, an offset in the byte stream). The flight MCU never sends more. So old telemetry does not
pile up in the bridge, and an ACK or an EVENT still overtakes the attitude stream.

`rx_end` tells where the last received DATA ended. If a DATA is lost on the wire, or the bridge restarts, the flight
MCU takes that offset over after 100 ms without sending, and the stream goes on. The phone finds the next frame by
its sync bytes and CRC, as today.

KILL_ACK does not need the window.

## Supervision

- **Bridge.** It sends STATUS at 10 Hz only while `blive_ok()`: the BLE thread has run **and** the radio core has
  answered a command within the last 0.3 s. A STATUS sent by a timer alone would hide a blocked thread.
- **Flight MCU.** `bsup_step()`: no STATUS for 0.5 s → `WB_NRST` low for 10 ms with `WB_BOOT0` low, at most once
  every 3 s. Also at every start of the flight MCU. `bsup_healthy()` is a condition for arming. The resets are
  counted: EVENT 49 `BRIDGE_RESET`, and the record of the flight. The landing goes on by itself: it depends on the silence of the phone, not on the bridge.

If the BLE thread or the radio core is blocked, the reset comes at most 0.86 s after the block (checked on the PC).

## Update of the bridge

The firmware of the STM32H743 contains the one of the bridge, and loads it when the version in STATUS is another one or the bridge does not
answer: about 10 s, motors off, no arming meanwhile. Reasons and steps: [ADR 0023](../decisions/0023-ble-bridge-update.md).

| File | Content |
|---|---|
| `04 - FC_H7_FW/app/bridge_load` | the protocol of ST's ROM bootloader (AN3155) |
| `04 - FC_H7_FW/app/bridge_app` | when to load: `load_if_needed()` |
| `04 - FC_H7_FW/app/bridge_image` | the image, taken from the build of `05 - BRIDGE_FW` |
| `05 - BRIDGE_FW/app/bridge_version.h` | **the version: raise it with every change of the bridge** |

| Console, line `bridge` | Meaning |
|---|---|
| `UPDATING`, `percent` | loading |
| `updated` | done, read back |
| `FIRMWARE GOOD: radio stack?` | the bridge does not answer but its flash is right: look at ST's radio stack |
| `UPDATE FAILED` | two attempts failed: boot pin, serial port or chip |

## Time budgets

[C] calculated, [E] estimated, to be measured on the board.

**KILL with telemetry at 50 Hz** (test 8, limit 150 ms):

| Part | Worst case | |
|---|---|---|
| app to the radio queue of the phone | 10 ms | [E] |
| connection interval 30 ms, two events lost | 90 ms | [C] |
| radio core → application core → UART | 2 ms | [E] |
| frame already on the wire + KILL | 0.23 ms | [C] |
| interrupt of the flight MCU + next frame to the ESCs | 1.1 ms | [C] |
| **Total** | **about 103 ms** (43 ms with no event lost) | |

**Bridge blocked or held in reset** (test 9): neutral sticks at 250 ms and LAND at 1000 ms do not depend on the
bridge. The phone notices only after its supervision timeout, 4 s today. 2 s is suggested.

## Rules for the two projects

| | Bridge | Flight MCU |
|---|---|---|
| interrupt of the UART | `bwb_rx()` | character match on `00`, then `bfc_rx(data, n, now)`, with the **same clock as the flight core** |
| app write | time in the IPCC interrupt, then `bwb_on_write()` and start the sender | – |
| sender (one context) | `bwb_next()` at the end of a transmission, after an app write, every 1 ms | `bfc_next()`, the same |
| other | `blive_ble()`, `blive_cpu2()`; `bwb_data_discard()` when nobody is subscribed | `bfc_kill_pending()` before every motor output; on a KILL, the start commands still in the AppTask queue are refused; `bsup_step()` in one task |

RAM: 1.7 KB in the bridge, 0.4 KB in the flight MCU.

## Tests

`make bridge_test` in `00 - FC_FW/Tests/host` for the link, `make check` in `05 - BRIDGE_FW` for the bridge and in
`04 - FC_H7_FW` for the flight end (`link_test`): see
[Testing](testing.md).
