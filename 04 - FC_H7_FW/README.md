# ACwing FC firmware for the STM32H743: flight loop on the IMU, link to the phone, motors on the bench only

**This firmware has never run on hardware, and it does not fly.** It reads two IMUs, one of them a spare, and runs the shared flight
loop up to the attitude. Through the [BLE bridge](../05%20-%20BRIDGE_FW/README.md) it talks to the app: attitude, checks, parameters.
The normal image cannot arm, and it has no motor outputs: the motor pins are held low on the flight
board, and are inputs with a pull-down on the NUCLEO. [`MOTORS_ENABLE=1`](#motors-on-the-bench) makes a bench image that drives
ESCs.

It has been run only in an emulator (Renode 1.17.1, NUCLEO-H753ZI model). The emulator does not model the caches, the supply or the
real timing: see [what was seen](#what-was-seen-in-the-emulator).

## Build

`arm-none-eabi-gcc` 13 and Python 3.9 or later.

```
make BOARD=nucleo_h743     # NUCLEO-H753ZI or NUCLEO-H743ZI2
make BOARD=fc_a            # the flight board (default)
make check                 # pin table, flash map, host tests, both boards
make BOARD=nucleo_h743 FLASH_TEST=1    # with the test of the configuration flash: IT ERASES THE CONFIGURATION
make BOARD=nucleo_h743 MOTORS_ENABLE=1 # DShot outputs on, IT CAN ARM: bench only, PROPELLERS OFF
make BOARD=nucleo_h743 BATT_ENABLE=1 # battery monitor, only with the pins wired (below); always on for the flight board
make IMU_ODR=960 ...       # IMU samples at 960 or 1920 Hz (see below)
make flash BOARD=...       # STM32CubeProgrammer CLI, SWD
make boot BOARD=...        # the bootloader (boot/)
make BOARD=... REPLAY=1    # every call of the attitude filter to the PC over USB, for the comparison with MATLAB (2: original filter)
make BOARD=... MCUBOOT=1   # the image for the bootloader, signed (pip install imgtool==2.5.0)
make flash BOARD=... MCUBOOT=1   # both of them on the board
```

| Folder | Content |
|---|---|
| `app/` | `main.c` (tasks), self-test, who may feed the watchdog, flash map, configuration journal; IMU registers over SPI (`imu_spi`), flight loop on this board (`imu_app`), its task (`imu_task`), barometer and compass (`sens_app`, its task `sens_task`), Qwiic ports (`qwiic`, `qwiic_board`), battery and ESC currents (`batt_board`, `cur_sum`), flight log on the microSD card (`sd_card`, `log_file`, `log_board`), no arming (`no_arm`), or DShot outputs and arming (`motor_out`, `with_motors`); link to the bridge (`bridge_app`, `link_task`), telemetry (`drone_tlm`), protocol of the app (`pilot`), USB (`usb_board`) |
| `bsp/` | ADC of the battery (`adc_meas`), timers and DMA of the motor outputs (`dshot_tim`), telemetry wires of the ESCs (`esc_uart`), SPI and DMA of the IMU, SPI of the second one (`spi_imu2`), their interrupts, the three I2C buses (`i2c_bus`), microSD card (`sdmmc`), USB device (`usb_otg`, and in `usb/` two small headers in place of ST's HAL), serial port to the bridge, pins, clock, MPU and DMA memories, watchdog, fault record, configuration flash, text console |
| `board/` | one pin table for each board; for the flight board also the copy of the hardware pin map |
| `rtos/` | `FreeRTOSConfig.h` |
| `vendor/` | files of ST, FreeRTOS and FatFs, unchanged |
| `Tests/` | pin check, flash map check, check of the missing bindings, host tests, simulated IMU, barometer, compass and Flow board, Renode scripts with the simulated sensors and PC |

The shared code is compiled from `../00 - FC_FW/App`, and the FreeRTOS kernel, CMSIS-RTOS2 and CMSIS-Core from
`../00 - FC_FW`: there is no second copy. One file of `App/` is left out: `control_hooks.c` has empty control functions that the linker would take in
place of the real ones. The final image contains only the parts of `App/` that the firmware uses. All the rest is
compiled and linked together as one object, to find what is missing: `unbound.txt` lists the functions that still need
code for this chip: none today.

## Vendored files

| Files | From | Version | Commit | Licence |
|---|---|---|---|---|
| `vendor/cmsis_device_h7` (3 headers, `system_stm32h7xx.c`, start-up file) | STMicroelectronics/cmsis_device_h7 | v1.10.8 | `277b283ad9ab79ea85ee42920e371b019d7defb0` | Apache-2.0 |
| `vendor/freertos_cm7` (`port.c`, `portmacro.h`: `portable/GCC/ARM_CM7/r0p1`) | STMicroelectronics/stm32-mw-freertos | v10.6.2_20260327 | `b9beb62c79545d6ebef1a46dd3b54d96de4a1b8d` | MIT |
| `vendor/fatfs` (`ff.c`, `ff.h`, `diskio.h`) | STMicroelectronics/stm32-mw-fatfs | R0.16, r0.16_stm32cube_20261120 | `620520d23f72b49503f7cd030a14197a3598a36a` | BSD-3-Clause |
| `vendor/st_hal_pcd` (USB device driver: `hal_pcd`, `hal_pcd_ex`, `ll_usb`) | STMicroelectronics/stm32h7xx-hal-driver | v1.11.7 | `65e5c7e40456f4d76d79f972738a16cb3a17762c` | BSD-3-Clause |
| `board/fc_a/pin_af.csv` (extract: alternate functions of our pins) | STMicroelectronics/STM32_open_pin_data, `GPIO-STM32H747_gpio_v1_0_Modes.xml` | – | `45c04599e2e0a788c5ed9b6218dc5a28a36041f7` | BSD-3-Clause |
| `board/fc_a/ACwing_FC_pinmap.md` (copy) | ACwing_HW, `00 - Docs/00 - FC_Docs` | rev A design | `0e41fe0f3b90975ab4bdf89bc64bede0c99edcf7` | – |

The kernel in `00 - FC_FW` is FreeRTOS 10.6.2 too. Of ST's HAL there is only the USB driver, unchanged: `bsp/usb`
gives it the few definitions it needs. The USB device library above it is the one of `00 - FC_FW` (2.11.6).

## First start on a NUCLEO

The development board is the **NUCLEO-H753ZI** (owner, 2026-12-25). The STM32H753 is the STM32H743 of the flight board
plus a cryptographic unit, which this firmware does not use: same memories, same pins, and the same NUCLEO board as the
H743ZI2. The build for the H743 runs on it unchanged; do not use the cryptographic unit, the flight board has none.

1. Open the serial port of the ST-LINK at 115200 baud, then flash.
2. The yellow LED blinks at 1 Hz. At 4 Hz something is wrong: read the first line of the console. The red LED (LD3) and
   what it means: [LEDs and buzzer](../03%20-%20Docs/firmware/h7.md#leds-and-buzzer).
3. Every second a line gives the tick, the free heap and the stack never used by each task.

| Field | Good value |
|---|---|
| `clock` | 0 = external clock. 1 = it did not start, internal one in use. 2 = no PLL, 64 MHz |
| `selftest` | 7 = CRC (1) + attitude filter (2) + DMA copy with the caches on (4) |
| `cfg` | number of the last saved configuration; 0 on a new chip |
| `last_fault` | 0. Otherwise `fault_reason_t` of `bsp/fault.h`, with the program counter in `pc` |
| `restart` | 0. Otherwise what the app is told with EVENT 52: the first two digits are the reason (`App/app/restart.h`), the rest the address |

On the flight board there is no console, because USART3 goes to the BLE bridge: read `g_boot` and `g_imu` with the debugger.

## IMU on the NUCLEO

An **LSM6DSV16X** breakout board with the SPI pins and INT1 brought out, for example ST's **STEVAL-MKI227KA** (a small
24-pin adapter, sensor and capacitors fitted), a breadboard and 8 jumper wires, 10 cm or shorter. The pins are the ones of
the flight board. **Disconnect the USB cable before wiring.**

| Sensor signal | NUCLEO label | STM32 pin | Connector |
|---|---|---|---|
| VDD and VDDIO | 3V3 | – | CN8 |
| GND | GND | – | CN8 |
| SCL / SPC (clock) | D23 | PB3 | CN7 |
| SDA / SDI (data to the sensor) | D51 | PD7 | CN9 |
| SDO / SA0 (data from the sensor) | D25 | PB4 | CN7 |
| CS | D22 (also D11) | PB5 | CN7 |
| INT1 | D34 | PE0 | CN10 |

- The labels come from the pin table of ST's Arduino core for this board; the connector numbers are from memory. Check
  both against the user manual UM2407 and the print on the board before the first power-on.
- Use 3.3 V, never 5 V. Leave INT2 and the auxiliary pins of the sensor open, unless its data sheet says otherwise.
- PB3 is also the trace output (SWO) of the ST-LINK: do not enable SWO in the debugger.
- The IMU of the X-NUCLEO-IKS4A1 cannot be used here: it is on I2C. Its barometer and compass can (below).

Every second the console gives one line:

| Field | Good value |
|---|---|
| `imu` | `ok`. `keep still`: the board must not move for 2 s. `NOT FOUND`: `id` 0xff = nothing connected, 0x70 = right sensor, other = wrong sensor. `LOST`: it stopped, restart in progress |
| `gyro` | samples in the last second: about 960 (1920 on the flight board), the sensor is allowed several % |
| `irq` | about 480. 0 = INT1 not wired: the loop still works, but slower to react |
| `odr`, `jitter_us` | sample rate measured; variation of the interrupt period |
| `loop_hz` | about 240. `nan` for one second after a restart of the IMU |
| `cpu` | %, all tasks and interrupts; also in the SYSTEM frame |
| `max_us` | longest time of the estimator and the control for one interrupt |
| `bus_err`, `ovr`, `lost`, `back` | 0. Failed reads, FIFO too full, stops of the IMU, returns |
| `roll`, `pitch`, `yaw` | degrees. Yaw: with the compass 0 = magnetic north, positive to the left; without it, it starts at 0 and drifts |

To test the recovery: pull the CS wire and put it back within 5 s. After 5 s without the IMU the watchdog resets the board
once; then it stays on and says `NOT FOUND` until the sensor is there.

### Second IMU

Optional. An **LSM6DSV32X** breakout board, fixed next to the first and **turned the same way**, same supply. An LSM6DSV16X here gives
twice the gravity: `DISAGREES`.

| Sensor signal | NUCLEO label | STM32 pin |
|---|---|---|
| SCL / SPC (clock) | D56 | PE2 |
| SDA / SDI (data to the sensor) | D59 | PE6 |
| SDO / SA0 (data from the sensor) | D58 | PE5 |
| CS | D60 | PE3 |
| INT1 | no label, morpho connector | PC13 |

- Labels from the pin table of ST's Arduino core: check them on UM2407. PC13 is also the blue button: do not press it with the sensor
  connected.
- The console has one more line a second:

| Field of `imu2` | Good value |
|---|---|
| state | `ok`. `NOT FOUND`: no samples, tried again every 5 s while disarmed. `DISAGREES`: ARM refused. `IN USE`: the first one stopped while armed. `USED`: both stopped after that; restart the board |
| `gyro`, `irq` | about `IMU_ODR`, and `irq` about 480. `irq` 0 = INT1 not wired |
| `bus_err` | 0; it grows while the sensor is missing after a good start |
| `gyro_dps`, `acc_mg` | difference learnt between the two, worst axis: less than 5 and 150 |

**Without a compass** the estimator takes the direction in which the board points as north (`no_mag` in `est_config_t`). It is
for the NUCLEO only, when no compass answers at the start. The flight board waits for a compass, its own or the one of the GPS
board: no attitude, so no arming. A GPS board plugged in later gives the heading after 1 s; the estimator starts again.

**1920 Hz.** The flight board reads the IMUs at 1920 Hz, the NUCLEO at 960; `IMU_ODR` changes it. The loops stay at 960 and 240 Hz, so no
gain changes. Reason: sampled at 960 Hz, a vibration between 870 and 1050 Hz folds onto 0–90 Hz, where the loops work. At 1920 Hz it stays where
it is, and the mean of the two samples of a step takes away at least 16 dB of it.

| | 960 Hz | 1920 Hz |
|---|---|---|
| Gyroscope LPF1, code 2 | 149 Hz | 155 Hz |
| Delay near 20 Hz, mean of two samples included | 2.9 ms | 2.8 ms |
| Accelerometer LPF2 | ODR / 100 = 9.6 Hz | ODR / 200 = 9.6 Hz |

From the data sheet of the LSM6DSV16X, not measured. The same codes are used for the LSM6DSV32X. A rate loop at 1920 Hz is another step: its gains
and filters assume 960 Hz.

## Barometer and compass on the NUCLEO

An **LPS22DF** and an **IIS2MDC** or **LIS2MDL** on I2C2, the bus of the flight board. The X-NUCLEO-IKS4A1 has both: use it with four
wires, **not** plugged on the NUCLEO, with its sensors directly on the I2C of the Arduino connector (jumpers J4 and J5: see its
manual UM3239). **Disconnect the USB cable before wiring.**

| Signal | NUCLEO label | STM32 pin | X-NUCLEO-IKS4A1 |
|---|---|---|---|
| SCL | D36 | PB10 | D15 |
| SDA | D35 | PB11 | D14 |
| supply | 3V3 | – | 3V3 |
| ground | GND | – | GND |

- Wires of 10 cm or shorter. The sensor board needs its pull-ups (the IKS4A1 has them): those in the STM32 are too weak for 400 kHz.
- Labels from the pin table of ST's Arduino core: check them on UM2407.
- The x and z arrows of the compass must point like those of the IMU. `BOARD_MAG_MAP` is for the IKS4A1.

| Field | Good value |
|---|---|
| `baro`, `compass` | `ok`. `NOT FOUND`: never answered. `LOST`: it stopped, a new attempt every second |
| `hz` | 50 |
| `err`, `starts` | 0 and 1. `starts` grows at every return |
| `pa`, `temp` | pressure at the place, not reduced to sea level: about 12 Pa less for each metre up |
| `x_ut`, `y_ut`, `z_ut` | axes of the sensor. Length 25 to 65 µT, the same in every direction once calibrated |

The compass is used only if it answers at the start: connect it, then reset.

## Qwiic ports on the NUCLEO

The two ports of the flight board, for the ACwing Flow (ToF and flow) and the GPS board (receiver and compass). Any device works on either
port, and both boards can share one. A VL53L1X breakout alone is enough for the ToF. **Disconnect the USB cable before wiring.**

| Port | SCL | SDA |
|---|---|---|
| A, I2C1 | D15, PB8 | D14, PB9 |
| B, I2C4 | D1, PB6 | D0, PB7 |

- Supply from 3V3 and GND of the NUCLEO, never 5 V. Wires of 20 cm or shorter.
- **Never plug or unplug the supply of the Flow board under power** (its capacitors charge at once). For a test pull SDA only.
- **2.2 kΩ from SCL and from SDA to 3V3, on each port in use:** the Flow board has no resistors, the FC does. Most commercial
  breakouts have them: then none.
- Labels from the pin table of ST's Arduino core: check them on UM2407.

| Field of the `qwiic` line | Good value |
|---|---|
| `tof`, `flow`, `compass`, `gnss` | port and `ok`. `-`: never seen. `LOST`: it stopped, a new search every second |
| `heading` | compass in use: `gps`, `fc`, or `none` (gyro alone). `LOST`: it does not measure |
| `mag_diff` | degrees from the FC compass to the GPS compass, positive to the left. `DIFFER`: more than 15°, or 25 % in strength |
| `tof_mm` | height in mm, 65535 = no valid range |
| `flow_q` | quality of the floor, %; 0 below 80 mm |
| `UPDATING percent`, `updated` | the flow board gets the firmware that is inside this one, about 5 s ([ADR 0022](../03%20-%20Docs/decisions/0022-flow-board-update.md)). `UPDATE FAILED`, or `ASKED TO UPDATE` that stays: load it with `make flash` in `01 - FLOW_FW` |
| `gnss teseo` | the Teseo-LIV4F of the GPS board was found; `gnss` alone is a u-blox M10 |
| `fix`, `sats` | 3 = 3D; satellites in use |
| `NOT CONFIGURED` | some seconds at the first start of a new Teseo. If it stays: 1 Hz only, no vertical velocity ([ADR 0018](../03%20-%20Docs/decisions/0018-teseo-gnss-receiver.md)) |
| `err` | 0; grows when a cable is pulled |
| `off_a`, `off_b` | short circuits seen by the regulators of the flight board; always 0 here |

## microSD card on the NUCLEO

For the [flight log](../03%20-%20Docs/firmware/logging.md#microsd-card-stm32h743). A breakout with the bare lines of the card at 3.3 V,
sold as "SDIO" or "SDMMC". The usual "SPI" modules with a level shifter do not work. **Disconnect the USB cable before wiring.**

| Card | NUCLEO label | STM32 pin |
|---|---|---|
| CLK | D47 | PC12 |
| CMD | D48 | PD2 |
| D0 | D43 | PC8 |
| D1, D2, D3 | not connected | – |
| 3V3, GND | 3V3, GND | – |

- Wires of 10 cm or shorter, one ground wire next to CLK.
- Card of 32 GB or less, **formatted as FAT32**. Larger ones are sold as exFAT, which is refused: format them again on the PC.
- At the first start the firmware makes the file `ACWING.LOG`, 16 MB. Wait for `log ok used_pct=0` before you take the supply away.
- The normal image cannot arm, so it records only with the parameter `logMode` = 2 (always).
- `rawLog` = 2 also makes `ACWING.RAW`, 128 MB, with every sample of both IMUs ([raw record](../03%20-%20Docs/firmware/logging.md#raw-record-of-the-imus)).
- Labels from the pin table of ST's Arduino core: check them on UM2407.

| `log` line | Meaning |
|---|---|
| `ok used_pct logs` | ready; `RECORDING` while a log is open |
| `NO CARD` | no card, or no answer |
| `NOT FAT32`, `NO ROOM` | exFAT or no format; no 16 MB free in one piece |
| `ok, starting or lost` | the list of the logs is being read, or the card gave an error |
| `BAD FILE` | an `ACWING.LOG` in pieces: copy it to the PC and delete it from the card |
| `write_max_ms` | longest write: below 250. The log bridges about 1200 |
| `raw … session lost ring_max` | second line, only after `rawLog` was on: `lost` 0, `ring_max` well below 128 |

## USB on the NUCLEO

For telemetry, logs, parameters and calibrations from a PC ([what goes over it](../03%20-%20Docs/firmware/protocol-v2.md#usb-a-ground-link)).

1. Leave the cable on the ST-LINK connector: it supplies the board. Put a second one on the **user USB connector** (CN13, PA11 and
   PA12; check it on UM2407). Nothing to wire.
2. The PC finds a serial port named "ACwing FC", without drivers.
3. Read the list of the logs, with a card in: `acwing-tools log list --port <port>`.

| `usb` line | Meaning |
|---|---|
| `no PC` | no cable, or a charger |
| `connected` | the PC has configured the device: **arming, take-off, launch and motor test are refused** |
| `port open` | a program has the port open: telemetry goes out, 240 STATE per second. It stays open for 3 s after the last command |
| `DOES NOT START` | no external clock (`clock` is not 0), or no USB supply |
| `off` | the log task has not started it yet |
| `lost_tlm` | 0. It grows when the PC does not read, or while the card is slow: the log task serves both |
| `bad` | 0: commands with a wrong checksum |

- **Without the external clock there is no USB:** its 48 MHz come from there.
- A PC that goes to sleep counts as no PC, and the drone can arm again.
- It is not a way to load the firmware: the bootloader takes images from the flash only, for now.

## Radio receiver on the NUCLEO

Optional, and nothing else depends on it. **Disconnect the USB cable before wiring.** One signal wire: the drone only listens.

| Signal | NUCLEO label | STM32 pin |
|---|---|---|
| output of the receiver (TX, SBUS, i-BUS, satellite data) | D67 | PD0 |
| supply of the receiver | 5V, or 3V3 for a Spektrum satellite | – |
| ground | GND | – |

- The label comes from the pin table of ST's Arduino core: check it against UM2407 first. **Never more than 3.3 V on the pin**: measure the output of the receiver at rest
  before connecting it, also when its supply is 5 V.
- SBUS needs no external inverter. The protocol is chosen in the app, `rcProtocol`: the port follows within 0.2 s.
- On the flight board it is connector J5, same pin.

One line per second on the console:

| Field | Good value |
|---|---|
| `radio` | the protocol, then `ok`. `none`: no good frame since the start. `LOST`: no frame for 0.25 s, or the receiver says that the transmitter is off |
| `hz` | frames in the last second: 50 to 500 with CRSF, about 70 to 140 with SBUS |
| `lq` | link quality in %, 255 = this protocol does not say it |
| `thr`, `yaw`, `pitch`, `roll` | −1000 to 1000 |
| `err` | does not grow: noise, wrong stop or parity bit |

## Bluetooth

**The NUCLEO has no Bluetooth.** The [BLE bridge](../05%20-%20BRIDGE_FW/README.md) is a module of the flight board: until that board is here,
the NUCLEO talks to a PC over [USB](#usb-on-the-nucleo) and the phone app cannot reach it. On the NUCLEO the console says `NO ANSWER` and
`resets` grows: that is normal. USART3 is the serial port of the ST-LINK there, so the link of the image for the NUCLEO is on USART2
(PD3 to PD6), with nothing connected.

On the flight board the same values are in `s_b` of `app/bridge_app.c` (debugger):

| Field | Good value |
|---|---|
| `bridge` | `ok`. `NO ANSWER`: no STATUS for 0.5 s. `UPDATING`, `updated`: firmware of the bridge |
| `resets` | does not grow |
| `state` | 0 bridge off, 1 no phone, 2 connected, 3 the app receives |
| `mtu`, `rssi` | 247 with the app; dBm |
| `frames`, `sent` | grow: received, sent |
| `bad`, `lost`, `stuck`, `uart_err` | 0, or a few after a reset of the bridge |
| `stale` | 0: app frames too old |
| `app_old` | 0, or a few when the phone stalls: frames that waited more than 0.25 s before the bridge |
| `kills` | +1 or more for every KILL of the app |

In the line of the stacks, `app` is 0 until a phone is connected.

## No arming

In the normal image (`MOTORS_ENABLE=0`) the app can send every command, so the flight core has a permanent reason to
refuse the ones that start a motor: the app shows "motors disabled". It is also told that the battery has failed and that a
calibration is in progress: each one alone refuses every arming. After every turn of the loop the firmware checks that it is disarmed and that the
motor pins are still in the safe state; if not, it stops and resets. `make check` fails if a motor output is in the image.

## Motors on the bench

`make BOARD=nucleo_h743 MOTORS_ENABLE=1` (folder `build/nucleo_h743_motors`). The first console line says
`MOTOR OUTPUTS ON: PROPELLERS OFF`. **Never for flight:** this firmware has never run on hardware. Rules and reasons: [DShot](../03%20-%20Docs/firmware/dshot.md).

| Output | STM32 pin | NUCLEO label |
|---|---|---|
| M1, M2, M3, M4 | PC6, PC7, **PB0**, PC9 | D16, D21, **D33**, D44 |
| M5, M8 | PA0, PA3 | D32, A0 |
| M6, M7 | none: the Ethernet chip of the NUCLEO drives PA1 | – |
| telemetry of ESC A, of ESC B (inputs) | PB12, PB15 | D19, D17 |

The labels come from the pin table of ST's Arduino core: check them on UM2407. M3 was on PC8 until 0.35.0: that pin is now the data
line of the microSD card. PB0 has the green LED of the NUCLEO, which flickers. The signal is 3.3 V, low at rest. Connect the ground of the ESC, and nothing
else of its supply.

1. **Oscilloscope, no ESC.** Stop frames start by themselves, also without IMU and bridge: 16 pulses of 1.25 µs, 3.33 µs apart.
   On the flight board, with a motor test at 10 %, some pulses of M1 are 2.5 µs.
2. **ESC and one motor, no propeller, supply limited in current.** **Only on the flight board:** the motor test needs the
   bridge and the app, and USB refuses it.
3. **Telemetry**, wire TLM of the ESC on D19. In the AM32 tool: telemetry at intervals off. The `esc` line must show the motor also when it is
   stopped, with the voltage of the supply; then compare its speed with a tachometer, or with the tone of the motor.
4. **ARM**, also on the flight board only, needs the IMU, a frame profile and the outdoor rules: indoors also the ToF, on a Qwiic port.

| Field of the `motors` line | Good value |
|---|---|
| `motors` | `wait` for 4 s, then `ready`; `ARMED`. `OFF`: wrong clock, no outputs |
| `frames` | grows by about 480 per second, 50 without the IMU |
| `stuck`, `refused` | 0 |
| `gaps` | 0, or a few after a restart of the IMU |

| Field of the `esc` line | Good value |
|---|---|
| `answers` | grows by about 160 per second with four ESCs connected |
| `missed` | still. It grows when an ESC is missing: the image asks all the motors of the layout |
| `bad`, `line` | still. `bad` that grows: two ESCs speak together, or noise |
| `m`, `erpm`, `c`, `v` | for each motor that answers: number, electrical speed, °C, V |

## Battery on the bench

`make BOARD=nucleo_h743 BATT_ENABLE=1` (folder with `_batt`; it goes with `MOTORS_ENABLE=1`). Without the option the NUCLEO has no
battery monitor: open pins would read a battery that is not there. How it works: [Battery](../03%20-%20Docs/firmware/battery.md#stm32h743).

| Signal | STM32 pin | NUCLEO label | Wire |
|---|---|---|---|
| battery voltage | PA5 | D13 | 100 kΩ to the supply, 10 kΩ and 100 nF to ground: 25.2 V gives 2.29 V |
| current of ESC A | PC0 | A1 | 10 kΩ in series, 10 nF to ground; 15 mV per A |
| current of ESC B | PB1 | A3 | the same |

**Never more than 3.3 V on a pin**: no direct wire to a battery. A pin that is not used goes to ground. Set `battCells` first.

| Field of the `battery` line | Good value |
|---|---|
| `battery` | `ok`. `none`: less than 2.5 V. `ADC FAILED` (the converters did not start), `NO SAMPLES`: no arming |
| `mv` | within 1 % of a meter, before the calibration |
| `esc_a`, `esc_b` | A. `nan`: no zero yet (first second), no motor on that ESC, more than 40 mV at rest (flight board: 120 mV), or full scale (flight board: 2.0 V) |
| `zero_a_uv`, `zero_b_uv` | offset of the sensors: up to about 21000 (1.3 A); on the flight board 13000 to 88000, with the bias of R71 and R72 |
| `vref_mv` | 3300 ± 100 |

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

### Bootloader

`make flash BOARD=nucleo_h743 MCUBOOT=1`, then the console as with the image for the debugger. To ask for an update by hand, with the debugger:

```bash
imgtool sign -k "../00 - FC_FW/Boot/keys/dev-ecdsa-p256.pem" --header-size 0x400 --pad-header --align 32 --max-align 32 --slot-size 0xC0000 --max-sectors 8 --vid acwing --cid h7-nucleo_h743 --version 9.9.9 --pad build/nucleo_h743_boot/ACwing_FC_H7.bin new.bin
```

```bash
STM32_Programmer_CLI -c port=SWD mode=UR -w new.bin 0x08100000 -v -rst
```

| What | Good value |
|---|---|
| reset, then the first line of the console | below 1 s more than without the bootloader: write it down |
| LED during the exchange | flickers. Write down for how long |
| word at `0x08020014` with the debugger | `0x00090909` = version 9.9.9 |
| reset within 60 s | another exchange, then the old version |
| left alone for 70 s, then reset | the new one stays, no exchange |
| **power removed** during the exchange, 20 times at different moments | it goes on at the next start, and ends with a version that runs |
| image signed with `--cid h7-fc_a` | not started: the old one goes on |

`make flash` without `MCUBOOT=1` erases the bootloader.

The files for a drone that leaves the bench have other keys: [how to make a release](../03%20-%20Docs/guides/release.md).

### Update over USB and Bluetooth

With the bootloader and a firmware from 0.46.0 on the board. Build again with another version in `app_task.h`, then:

```bash
acwing-tools fw flash build/nucleo_h743_boot/ACwing_FC_H7.signed.bin --port COM7
```

| What | Good value |
|---|---|
| seconds to erase and receive, over USB and with `--ble` | write them down. The estimate is 5 s and 10 to 40 s |
| end | `runs and is confirmed`, about 60 s after the restart |
| cable out half way, in again, same command | goes on from there |
| `cmd send arm` over Bluetooth during the transfer | `REJECTED FW_UPDATE` |
| file of the flight board on the NUCLEO | `the file is for another board` |
| power removed during the transfer | the old firmware starts, nothing asked to the bootloader |
| power removed in the 60 s after the restart | the old firmware comes back |
| line `fw`, `stack` | more than 1000 bytes free, after a complete update |

## What was seen in the emulator

| Test | Result |
|---|---|
| start | 400 MHz set, self-test 7, tick 1000 per second |
| jump to address 0 | MemManage fault, record written, pins in the safe state |
| execution from the DMA memory | MemManage fault |
| a task stops reporting | watchdog reset |
| start with a record left by a fault | shown on the console |
| IMU: start, 960 Hz, attitude | sample rate and tilt of the simulated sensor found, SPI, DMA and interrupt in use |
| IMU unplugged 2 s, and supply lost for a moment | `LOST`, started again, right attitude |
| IMU unplugged for good | one watchdog reset after 5 s, then `NOT FOUND`, no other reset |
| second IMU: start, wrong scale, unplugged 3 s, turning alone | `ok` with 945 samples a second, `DISAGREES`, `ok` again by itself, `NOT FOUND`, found again, `DISAGREES`; the first one goes on |
| barometer and compass | 50 Hz each, right values, I2C2 in use |
| barometer unplugged 3 s | `LOST`, found again; compass and flight loop go on |
| microSD card in FAT32, `logMode` 2 | file made in less than 1 s, 8 s recorded, then split and decoded on the PC: attitude, height and pressure of the simulated sensors |
| Flow board and GPS compass, on port A and then on port B | found, 1200 and 800 mm read, I2C1 and I2C4 in use |
| GPS compass plugged in, out and in again | the heading comes from it after 1 s, from the other one when it is out, from it again; the angle between the two is right |
| Teseo-LIV4F with the factory configuration, on port A | configured, one save, restarted, then `fix=3 sats=17` |
| 70 saves of the configuration, three sector erases | all read back, the other tasks run |
| reset in the middle of the saves | last configuration read; with one word of it damaged, the one before |
| USB, with a simulated PC | found and configured, telemetry without gaps, 200 control requests while the data flow, ARM refused, a command cut in two packets, port closed and opened, configuration removed and given again |
| firmware update over USB, 240 KB with the simulated PC | received and checked; after the restart the bootloader exchanges the images, the new version runs on trial and confirms itself after 60 s. No reset, 2692 bytes of the stack free |
| flight board image | the eight motor pins are outputs at 0 |
| image with the motors on | starts, runs, no reset. The emulator has no conversions of the ADC (`battery NO SAMPLES`) and no DMA on the timers: every transfer is `stuck` and is started again, so the frames were **not** seen |
| CPU sent to an address that does not exist | reset, and at the next start `last_fault=2`, `restart=0x1000000`: what the app gets with EVENT 52 |
| nothing connected to the link | bridge reset every 3 s, no watchdog reset, everything else runs |

The simulated sensors are in `Tests/renode/`. `log.resc` there is the run with the card, `imu2.resc` the one with two IMUs, `usb.resc` the one with the PC (`usb_check.py` reads its result), `boot.resc` and `boot_confirm.resc` the ones with the bootloader (trial and revert; confirmation), `fw_update.resc` and then `fw_update_start.resc` the update over USB (files from `fw_update_files.py`). The emulator does the SPI transfers in no time and does not model the wires, the SPI
mode, the chip select, the DMA memory rules or errors: the CPU load and `max_us` seen there mean nothing.
Of the USB block it does not model the 48 MHz, the wires, the size of the packet memories, a suspended bus and the data that the PC sends
on endpoint 0 (the baud rate, which the firmware ignores). A task and the USB interrupt on the same register at the same moment was not seen either.

**Not tested anywhere:** the telemetry of the ESCs with a real ESC, the serial ports to the bridge and to the radio receiver (the emulator has no DMA on them), the IMU, barometer and compass drivers and the Qwiic ports with real sensors, the Teseo-LIV4F, a real microSD card, USB with a real PC, the regulators of the ports, an I2C line held low, the real clock and supply, the caches, the ECC and the times of the flash (the emulator has none), the time of the watchdog, the fault record after a real
reset, the start on the internal clock.
