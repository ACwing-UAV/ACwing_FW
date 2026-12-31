# Building and flashing

There are three firmwares, each with its own `make`. The code shared by the flight controller is in `00 - FC_FW/App`: that
folder is not a project and is not built alone.

| Folder | Chip | Output |
|---|---|---|
| `04 - FC_H7_FW` | STM32H743 of the flight board, or the **NUCLEO-H753ZI**, the development board | flight firmware, with the next two inside |
| `05 - BRIDGE_FW` | STM32WB5MMG, the Bluetooth module of the flight board | BLE bridge |
| `01 - FLOW_FW` | STM32C011 of the ACwing Flow board | optical-flow bridge ([page](flow-bridge.md)) |

You need `arm-none-eabi-gcc` 13, `make`, gcc, Python 3.9 or later, and STM32CubeProgrammer to load the board. No IDE project:
any editor works, and any debugger with GDB opens the `.elf`.

## Development board: NUCLEO-H753ZI

```bash
make -C "04 - FC_H7_FW" BOARD=nucleo_h743
```

```bash
make -C "04 - FC_H7_FW" flash BOARD=nucleo_h743
```

The build is called `nucleo_h743`, because the STM32H753 is the same chip as the H743 of the flight board plus a cryptographic
unit that is not used. **This image cannot arm and drives no motor.** Wiring of the sensors, options and what the console must
show: [`README.md`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/04%20-%20FC_H7_FW/README.md) of the folder.

There is no Bluetooth on this board. The PC tools work over [USB](h7.md#usb); the app needs the flight board.

## Flight board

```bash
make -C "04 - FC_H7_FW" boot BOARD=fc_a
```

```bash
make -C "04 - FC_H7_FW" flash BOARD=fc_a MCUBOOT=1
```

The first load goes through the debug pads, the H7 before the Bluetooth module:
[First programming of the board](h7.md#first-programming-of-the-board). Later images arrive over USB or Bluetooth:
[Update](h7.md#update-over-usb-and-bluetooth).

## Options of the flight firmware

| Option | Effect |
|---|---|
| `MCUBOOT=1` | image for the bootloader, signed with the development key (`pip install imgtool==2.5.0`) |
| `MOTORS_ENABLE=1` | DShot outputs on, **it can arm**: bench only, propellers off ([DShot](dshot.md)) |
| `BATT_ENABLE=1` | battery monitor on the NUCLEO, only with the divider wired. Always on for the flight board |
| `IMU_ODR=960` or `1920` | IMU sample rate. Default: 1920 on the flight board, 960 on the NUCLEO |
| `FLASH_TEST=1` | test of the configuration flash: **it erases the configuration** |
| `REPLAY=1`, `REPLAY=2` | every call of the attitude filter goes to the PC, for the [comparison with MATLAB](../tools/validation.md). 2: without our extensions of the filter |

Without the option each of them is off. Every combination has its own folder in `04 - FC_H7_FW/build`.

## Settings in the code

The filters, the rates and the axes of the compasses are in `App/app/app_config.h`; what belongs to one board is in
`04 - FC_H7_FW/board/<board>/board_pins.h`. The calibration of the compass: [Magnetometer calibration](../tools/mag-calibration.md).

## Before a pull request

```bash
make -C "00 - FC_FW/Tests/host"
```

```bash
make -C "04 - FC_H7_FW" check
```

```bash
make -C "05 - BRIDGE_FW" check
```

The CI runs the same commands ([Testing](testing.md)).
