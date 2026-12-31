# BLE telemetry

The phone and the PC receive over Bluetooth Low Energy the same STATE, INIT and STATUS frames as over USB. The same
viewers, MATLAB and Python, show the attitude and write the same `.mat` and `.bin` logs. REPLAY and the comparison with
the reference filter ([Validation against the reference](../tools/validation.md)) are USB only.

The radio is in the module **STM32WB5MMG** of the flight board, with the firmware of `05 - BRIDGE_FW`. The flight
firmware on the STM32H743 reaches it over a serial link: [Link to the BLE bridge](bridge-link.md).

**Status.** The path STM32H743 → link → module has **never run on hardware**. The GATT service and the queues are the ones
measured on an earlier single-chip prototype ([Verification](#verification)); the PC tools have not changed since then.
On the NUCLEO-H753ZI there is no radio: use [USB](h7.md#usb) until the flight board is here.

## Architecture

```mermaid
flowchart LR
  subgraph H7["STM32H743"]
    IMU["imu task"] -- "STATE decimated,<br/>INIT, STATUS" --> LO[("LO ring 2 KB")]
    AT["app task<br/>protocol v2"] -- "ACK, EVENT, CAPS, PARAM,<br/>CALIB, CHECKS, FLIGHT…" --> HI[("HI ring 2 KB")]
    HI --> LK["link task<br/>HI first"]
    LO --> LK
  end
  LK -- "USART3, 2 Mbaud" --> BR
  subgraph WB["STM32WB5MMG"]
    BR["bridge<br/>05 - BRIDGE_FW"] --> TX["ble_tlm_svc.c<br/>≤ ATT_MTU−3 bytes"] --> M0[["radio core<br/>ST BLE stack"]]
  end
  M0 --> RF(("radio"))
```

ACKs and events have their own ring and never wait behind the attitude stream
([rings and priorities](protocol-v2.md#ble-rings-and-priorities)).

| File | Role |
|---|---|
| `App/telemetry/tlm_ble.c/.h` | BLE queues (HI and LO lock-free rings), link state, STATE decimation, commands. No HAL, no BLE stack: host-testable |
| `05 - BRIDGE_FW/ble/ble_tlm_svc.c/.h` | GATT service, event handler, TX thread |
| `05 - BRIDGE_FW/vendor/STM32_WPAN/App/app_ble.c` | BLE application of ST, with our three calls ([Hooks](#hooks-in-the-st-code)) |
| `05 - BRIDGE_FW/vendor/Core/` | start of the radio core, timer server, system commands (ST) |

Design choices:

- **Byte stream, not packets.** A notification carries up to ATT_MTU−3 bytes
  of the frame stream and may cut frames anywhere. The receiver concatenates
  notifications and re-synchronises on `A5 5A` + CRC with the usual parser.
  It works with any MTU (23 by default, 185 on iOS, up to 247 on PCs) without
  a fragmentation protocol. Only the first notification after subscribing is
  guaranteed to start at a frame boundary.
- **Flow control.** When the radio is slower than the data,
  `aci_gatt_update_char_value()` returns `BLE_STATUS_INSUFFICIENT_RESOURCES`.
  The chunk is kept and retried on `ACI_GATT_TX_POOL_AVAILABLE`. If a ring of the flight controller
  fills up, *whole frames* are dropped and counted in `STATUS.ble_drop`.
- **Thread safety.** `BLE_StatusNot()` in `app_ble.c` takes `MtxHciId` around every HCI command, so the calls of the TX
  thread are serialised with those of the stack. The GATT event handler, which runs in the
  stack's thread, only sets flags.

## GATT service

| Item | UUID | Properties | Content |
|---|---|---|---|
| Service "ACwing telemetry" | `7E4A0001-2C6B-4F8E-9A5D-3B1C0E1D2F30` | primary | |
| TLM | `7E4A0002-…` | Notify | frame byte stream, ≤ ATT_MTU−3 bytes per notification |
| CMD | `7E4A0003-…` | Write, Write w/o response | `[0x01]` resend INIT · `[0x02, N]` STATE every N acc updates (1…240) |

When a client enables notifications, the board:

1. clears the queues;
2. sends CAPS, INIT and CHECKS before any periodic frame (protocol v2);
3. requests a 15–30 ms connection interval, a 4 s supervision timeout, an MTU
   exchange and 251-byte link-layer packets.

These values are within the iOS rules and are accepted by Windows, macOS and
Linux. The central has the last word.

## Bandwidth

| Frame | Size on air | Rate over BLE | Bytes/s |
|---|---|---|---|
| STATE | 77 B | 60 Hz (`APP_BLE_STATE_DECIM` = 4) | 4620 |
| STATUS | 68 B | 10 Hz | 680 |
| INIT | 143 B | ~1 Hz, plus once on subscribe | ~143 |
| **Total** | | | **~5.4 kB/s** |

- With MTU 23 (20 B per notification), ~270 notifications/s. If `ble_drop`
  grows, use decimation 8 (30 Hz).
- With MTU ≥ 185, one notification carries 2–3 frames.

## Configuration of the ST stack

In `05 - BRIDGE_FW/vendor` (`Core/Inc/app_conf.h`, `STM32_WPAN/App`). What must stay as it is:

| Item | Value | Why |
|---|---|---|
| Name | `ACwFC` | the PC tools and the app look for names starting with `ACw` |
| `CFG_BLE_MAX_ATT_MTU` | 247 | fewer and fuller notifications |
| `CFG_LPM_SUPPORTED` | 0 | low power stops the serial link |
| Debug trace | off | it would use USART1, the port of the link |
| Interrupts that call the RTOS | priority ≥ 5 | rule of FreeRTOS |

The Heart Rate service of ST's example stays registered next to ours and is not used; its task is deleted at start.

### Hooks in the ST code

`vendor/STM32_WPAN/App/app_ble.c` has three calls of ours:

| Where | Call |
|---|---|
| `APP_BLE_Init()`, after `SVCCTL_Init()` and before advertising | `ble_tlm_svc_init()` |
| connection complete | `ble_tlm_on_connect(handle)` |
| disconnection complete | `ble_tlm_on_disconnect()` |

`make check` in `05 - BRIDGE_FW` controls on the linked image that the bridge is still joined to them.

## Wireless stack on the Cortex-M0+

The radio core of the module runs a binary from ST that is loaded separately with STM32CubeProgrammer, through the pads TP6
(SWDIO), TP7 (SWCLK) and TP8 (reset) of the flight board ([First programming of the board](h7.md#first-programming-of-the-board)):

1. The files are in `Projects/STM32WB_Copro_Wireless_Binaries/STM32WB5x/` of ST's STM32CubeWB package:
   - the stack, `stm32wb5x_BLE_Stack_full_fw.bin`;
   - the FUS, if it is older than the stack requires.
2. Take the version of the package whose sources are in `05 - BRIDGE_FW/vendor`: a mismatch is the most common reason
   why the radio core never starts.
3. In *Firmware Upgrade Services*:
   1. *Start FUS*, *Read FUS infos*. Update the FUS first if needed.
   2. *Delete FW*.
   3. *Firmware Upgrade* with the stack at the **start address given in
      `Release_Notes.html` for STM32WB5xxG (1 MB)**. It changes from version to
      version.
   4. *Start Wireless Stack*.
4. The application of the module uses at most 512 KB of flash, below the stack.

## Bring-up checklist

On the flight board:

1. **USB viewer first.** The text panel shows `BLE: advertising`: the bridge answers and the stack is running.
   - No `BLE` line: the bridge or its radio core did not start. Check the stack ([Wireless stack on the Cortex-M0+](#wireless-stack-on-the-cortex-m0)).
   - `err 0x..`: last stack error. `0x64`/`0x98` at start-up means too little
     GATT attribute space.
2. **Phone, with nRF Connect or LightBlue.**
   1. Scan **without filters**: scanner filters apply to the advertising
      packet, never to the notifications.
   2. Connect and enable notifications on `7E4A0002-…`: the data starts with
      `A5 5A`.
   3. The USB viewer now shows `BLE: streaming`, the MTU and `drop 0`.
3. **Disconnect the phone**, then connect from the PC ([PC tools over BLE](#pc-tools-over-ble)). A peripheral
   accepts one central at a time.

## PC tools over BLE

MATLAB (R2019b+, Windows 10+/macOS, Bluetooth 4.0+ adapter):

```matlab
L = acwingLiveViewer("ble");                 % board found automatically, STATE 60 Hz
L = acwingLiveViewer("ble", "ACwFC", 8); % by name or address, STATE 30 Hz
blelist                                    % what is advertising
```

Python (`pip install bleak`, or `pip install -e ".[ble]"`; Windows, macOS,
Linux/BlueZ):

```bash
acwing-tools scan                            # boards advertising, marked "<-- ACwing board"
acwing-tools viewer --ble                    # board found automatically, STATE 60 Hz
acwing-tools viewer --ble ACwFC --decim 8
acwing-tools capture --ble --duration 30     # no graphics: received rates every 2 s
```

How the tools behave:

- **Discovery.** It picks the strongest device whose name starts with `ACw`
  (`ACwFC`). Boards with older firmware are found too: names starting with
  `IEKF`.
- **On connection.** The tools subscribe to TLM and write the decimation to
  CMD.
- **Processing.** Notifications are appended as bytes and go through the same
  parser as the serial port. Log, `.bin` and panel are identical to USB; the
  panel adds a `BLE:` line with state, MTU, drops and notifications received.
- **`lost`.** It counts only real gaps of the decimated stream.

## Verification

**On hardware**, an earlier prototype with the same GATT service and radio core, sensors and radio on one chip, Windows PC. To be
**measured again** on the flight board, with `acwing-tools capture --ble --duration 30` and `acwing-tools info`:

| Quantity | Measured |
|---|---|
| STATE received | 56.8/s; 916 Hz IMU / 16 (the LSM6DSV16X ran at 916 Hz, not 960) |
| Notifications | ~62/s, ~5.2 kB/s, ATT MTU 247 |
| Lag PC − firmware time | flat, −0.00 … +0.02 s over 30 s |
| Lost STATE, firmware BLE drops | 0, 0 |

**Off the board:**

| Check | Result |
|---|---|
| Bridge and flight end of the link (`make check` in `05 - BRIDGE_FW` and `04 - FC_H7_FW`) | [Testing](testing.md) |
| Host test of the BLE queue: 60 s of frames, random MTU 23–247, 30 % refused sends | bytes received = frames queued; overload drops whole frames only |
| MATLAB viewer, BLE path with simulated notifications (Octave) | 660 STATE at step 4, 0 lost, INIT/STATUS decoded, `.bin` identical, CMD `[2 4]` written |
| Python: `tests/test_ble.py` | STATUS of both lengths, board discovery, reassembly from 20-byte notifications, viewer on a decimated stream (0 lost, BLE line), a real gap counted once, BLE worker process, headless `capture --ble` |

## Troubleshooting (BLE)

| Symptom | Cause / action |
|---|---|
| The phone does not list the board | scanner filter on data: remove it ([Bring-up checklist](#bring-up-checklist)); reset the board (after 60 s the advertising interval grows to 1–2.5 s) |
| No `BLE` line in the USB viewer | radio stack missing or of another version ([Wireless stack on the Cortex-M0+](#wireless-stack-on-the-cortex-m0)) |
| `ble_drop` grows | link slower than the data: decimation 8, larger MTU |
| PC viewer over BLE: rate below 60 Hz, `lag` growing, `lost 0` and `drop 0` | the PC delivers the notifications late (nothing is lost on the link). The Python tools receive BLE in a separate process for this reason (since the BLE support was added); update them. The `BLE:` line shows the notifications/s actually received, `draw` the redraw time. `acwing-tools capture --ble` measures the link without graphics: if it shows 60 STATE/s and a stable lag, the limit is the viewer's redraw on that PC |
| PC tools: board not found | it is connected to another central (phone): disconnect it. Python on Linux: `bluetoothd` running |

## The mobile app

The service was designed to be what a mobile app needs:

- 128-bit UUIDs;
- notify plus write-without-response;
- connection parameters within Apple's rules;
- an MTU-agnostic byte stream.

The **ACwing Pilot** app (`02 - Tools/02 - App`) uses it as it is. It parses
the same frame stream, reads STATE for the attitude and STATUS for the BLE
diagnostics, and adds the frames and commands of
[ACwing Pilot protocol v2](protocol-v2.md) on the same two characteristics.
