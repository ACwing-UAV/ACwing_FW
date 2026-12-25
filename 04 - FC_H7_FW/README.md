# ACwing FC firmware for the STM32H743: start-up only

**This firmware has never run on hardware, and it does not fly.** It has no sensors, no radio link and no motor outputs:
the motor pins are held low on the flight board, and are inputs with a pull-down on the NUCLEO. It proves that the build,
the start-up, the clock, the memories, the RTOS and the fault path hold together, before the drivers are written.

It has been run only in an emulator (Renode 1.17.1, NUCLEO-H753ZI model). The emulator does not model the caches, the supply or the
real timing: see [what was seen](#what-was-seen-in-the-emulator).

## Build

`arm-none-eabi-gcc` 13 and Python 3.9 or later.

```
make BOARD=nucleo_h743     # NUCLEO-H753ZI or NUCLEO-H743ZI2
make BOARD=fc_b            # the flight board (default)
make check                 # pin table, flash map, host tests, both boards
make BOARD=nucleo_h743 FLASH_TEST=1    # with the test of the configuration flash: IT ERASES THE CONFIGURATION
make flash BOARD=...       # STM32CubeProgrammer CLI, SWD
```

| Folder | Content |
|---|---|
| `app/` | `main.c` (three tasks), self-test, who may feed the watchdog, flash map, configuration journal |
| `bsp/` | pins, clock, MPU and DMA memories, watchdog, fault record, configuration flash, text console |
| `board/` | one pin table for each board; for the flight board also the copy of the hardware pin map |
| `rtos/` | `FreeRTOSConfig.h` |
| `vendor/` | files of ST and FreeRTOS, unchanged |
| `Tests/` | pin check, flash map check, check of the missing bindings, host tests |

The shared code is compiled from `../00 - FC_FW/App`, and the FreeRTOS kernel, CMSIS-RTOS2 and CMSIS-Core from
`../00 - FC_FW`: there is no second copy. Two files of `App/` are left out because they include the HAL of the STM32WB55:
`app_main.c` and `tlm_uart.c`. The final image contains only the parts of `App/` that the self-test and the configuration use. All the rest is
compiled and linked together as one object, to find what is missing: `unbound.txt` lists the 2 functions that still need
code for this chip.

## Vendored files

| Files | From | Version | Commit | Licence |
|---|---|---|---|---|
| `vendor/cmsis_device_h7` (3 headers, `system_stm32h7xx.c`, start-up file) | STMicroelectronics/cmsis_device_h7 | v1.10.8 | `277b283ad9ab79ea85ee42920e371b019d7defb0` | Apache-2.0 |
| `vendor/freertos_cm7` (`port.c`, `portmacro.h`: `portable/GCC/ARM_CM7/r0p1`) | STMicroelectronics/stm32-mw-freertos | v10.6.2_20260327 | `b9beb62c79545d6ebef1a46dd3b54d96de4a1b8d` | MIT |
| `board/fc_b/pin_af.csv` (extract: alternate functions of our pins) | STMicroelectronics/STM32_open_pin_data, `GPIO-STM32H747_gpio_v1_0_Modes.xml` | – | `45c04599e2e0a788c5ed9b6218dc5a28a36041f7` | BSD-3-Clause |
| `board/fc_b/ACwing_FC_B_pinmap.csv` (copy) | ACwing_HW, `00 - Docs/00 - FC_Docs` | rev B design | `1517c9da42ead3711fd7309818f01f3a583b492a` | – |

The kernel in `00 - FC_FW` is FreeRTOS 10.6.2 too. ST's HAL is not here: the start-up needs few registers. It can be added
with the first driver that is worth it.

## First start on a NUCLEO

The development board is the **NUCLEO-H753ZI** (owner, 2026-12-25). The STM32H753 is the STM32H743 of the flight board
plus a cryptographic unit, which this firmware does not use: same memories, same pins, and the same NUCLEO board as the
H743ZI2. The build for the H743 runs on it unchanged; do not use the cryptographic unit, the flight board has none.

1. Open the serial port of the ST-LINK at 115200 baud, then flash.
2. The yellow LED blinks at 1 Hz. At 5 Hz something is wrong: read the first line of the console.
3. Every second a line gives the tick, the free heap and the stack never used by each task.

| Field | Good value |
|---|---|
| `clock` | 0 = external clock. 1 = it did not start, internal one in use. 2 = no PLL, 64 MHz |
| `selftest` | 7 = CRC (1) + attitude filter (2) + DMA copy with the caches on (4) |
| `cfg` | number of the last saved configuration; 0 on a new chip |
| `last_fault` | 0. Otherwise `fault_reason_t` of `bsp/fault.h`, with the program counter in `pc` |

### Test of the configuration flash

Build with `FLASH_TEST=1` (folder `build/nucleo_h743_flashtest`) and flash it. It erases the saved configuration, saves
70 times and prints one line:

| Field | Good value |
|---|---|
| `saves`, `failed` | 70, 0 |
| `ecc_seen` | 1: a word damaged on purpose was reported, and the board did not reset |
| `save_us`, `erase_save_us` | longest save without and with an erase: write them down |
| `ticks_lost` | 0 or 1: the code ran during the erase |

Then remove the power many times, at different moments of the test. At each start `cfg` must not be 0, except when the power
was removed before the first save: the test erases everything when it starts.

On the flight board there is no console, because USART3 goes to the BLE bridge: read `g_boot` with the debugger.

## What was seen in the emulator

| Test | Result |
|---|---|
| start | 400 MHz set, self-test 7, tick 1000 per second |
| jump to address 0 | MemManage fault, record written, pins in the safe state |
| execution from the DMA memory | MemManage fault |
| a task stops reporting | watchdog reset |
| start with a record left by a fault | shown on the console |
| 70 saves of the configuration, three sector erases | all read back, the other tasks run |
| reset in the middle of the saves | last configuration read; with one word of it damaged, the one before |
| flight board image | the eight motor pins are outputs at 0 |

**Not tested anywhere:** the real clock and supply, the caches, the ECC and the times of the flash (the emulator has none), the time of the watchdog, the fault record after a real
reset, the start on the internal clock.

## Next

1. The Qwiic ports.
2. The board functions and rates for the portable flight loop (`App/app/flight_loop.h`).
3. Drivers: IMU over SPI, link to the BLE bridge (with its reset at every start, not done yet), DShot, barometer and compass, microSD, USB, bootloader.
