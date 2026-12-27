# ACwing BLE bridge: firmware for the STM32WB5MMG

The Bluetooth end of the next flight board: phone ↔ this MCU ↔ serial link ↔ STM32H743. How the link works:
[Link to the BLE bridge](../03%20-%20Docs/firmware/bridge-link.md); why:
[ADR 0016](../03%20-%20Docs/decisions/0016-h7-and-ble-bridge.md).

**It has never run on hardware.** The other end is in [`04 - FC_H7_FW`](../04%20-%20FC_H7_FW/README.md), which has the wiring
between the two NUCLEO boards.

## Build

`arm-none-eabi-gcc` 13, gcc and Python 3.9 or later.

```
make                      # the module: build/module/ACwing_BRIDGE.elf
make BOARD=nucleo_wb55    # the NUCLEO-WB55 of the bench, to try the link before the flight board is here
make check                # host tests, both builds, checks on the image
make flash                # STM32CubeProgrammer CLI over SWD
```

| Folder | Content |
|---|---|
| `app/bridge` | the threads, and the functions placed in front of the ST stack |
| `app/evt_time` | when each event of the radio arrived, taken in the interrupt |
| `app/ble_pipe` | joins the GATT service of the flight firmware to the link |
| `bsp/` | clocks, USART1 with DMA, peripherals of the ST stack, interrupts |
| `Tests/` | host tests, checks on the linked image |

Nothing is copied from `00 - FC_FW`: the ST stack, its generated files, the GATT service `ble_tlm_svc.c` and `bridge_*` are
compiled from there, unchanged. So the phone finds the same name, service and characteristics as today. If CubeMX
generates those files again, `Tests/check_image.py` tells whether the bridge is still joined to them.

## Pins

| Module | Net | STM32H743 |
|---|---|---|
| PA9 USART1_TX | `BLE_RX` | PD9 USART3_RX |
| PA10 USART1_RX | `BLE_TX` | PD8 USART3_TX |
| PA11 USART1_CTS | `BLE_RTS` | PD12 USART3_RTS |
| PA12 USART1_RTS | `BLE_CTS` | PD11 USART3_CTS |

The STM32H743 also drives the reset and the boot pin. **It loads its own copy of this firmware when the version differs**: after a change here, raise
`app/bridge_version.h` and build `04 - FC_H7_FW` again. With another version loaded by the debugger, disconnect the boot pin. On the NUCLEO-WB55, PA11 and PA12 are also the pins of the user USB
connector: leave it free.

## First start

1. Install the BLE stack of the radio core, as on the bench board
   ([Wireless stack](../03%20-%20Docs/firmware/ble.md#wireless-stack-on-the-cortex-m0)). A new module may have none: without it the
   bridge never advertises.
2. The firmware: the STM32H743 loads it by itself in about 20 s ([ADR 0023](../03%20-%20Docs/decisions/0023-ble-bridge-update.md)). Or `make flash`, over the SWD pads of the module.
3. The phone must find `ACwFC`. Without the STM32H743 it connects and receives nothing.

At the first power-up the 32 kHz crystal can take longer than the 3 s after which the STM32H743 resets the bridge again. The
crystal keeps running through that reset, so the next start is fast.

## What to look at with the debugger

| Variable (`app/bridge.c`) | Good value |
|---|---|
| `s_live` | both times move, about every 100 ms |
| `s_tx.stuck` | 0: frames cut because the STM32H743 did not read |
| `s_evt.full`, `s_evt.missing` | 0 |
| `s_b.rx.bad`, `s_b.rx.lost`, `g_uart_errors` | 0, or a few at the start |

The times on the wire are not measured yet.
