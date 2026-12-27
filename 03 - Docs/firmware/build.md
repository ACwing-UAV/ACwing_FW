# Building and flashing


1. The folder `00 - FC_FW` is an STM32CubeIDE project: *File → Import →
   General → Existing Projects into Workspace*, select `00 - FC_FW`. Build
   outputs (`Debug/`) are not versioned: the first build regenerates them. To change
   pins or clocks, open `ACwing_FC_FW.ioc` in CubeMX and regenerate (user code is
   kept). Relevant settings already in the `.ioc`: SYSCLK 64 MHz; I2C1 on PB8/PB9 with
   DMA RX and event/error IRQs; USART1 921600 baud with DMA TX (**Memory increment
   enabled**) and global IRQ; PA15 EXTI rising edge (`IMU_INT1`); FreeRTOS
   CMSIS_V2, 1 kHz tick, 32 KB heap; HAL timebase on a TIM; Serial Wire debug;
   STM32_WPAN (BLE) with HSEM, IPCC, RTC, RNG, RF ([CubeMX configuration](ble.md#cubemx-configuration));
   TIM2 CH1–CH4 PWM on PA0–PA3 for the motors (prescaler 0, period 1999: 32 kHz).
   Interrupts that call RTOS functions need priority ≥ 5.

   **Rules for a regeneration** (checked by `Tests/target/check_cubemx.py` in the CI):
   - **leave the USB peripheral disabled** (Connectivity → USB). USB belongs to `App/bsp/usb` (ST device library,
     HSI48 trimmed by the CRS, the CPU2 clock semaphore). PA11/PA12 stay as plain `USB_DM`/`USB_DP` signals.
     Enabling it generates a second `hpcd_USB_FS` and `HAL_PCD_MspInit`: the link fails. It also moves PLLSAI1 to
     48 MHz, and the ADC clock with it;
   - **every configuration optimised**: Debug at **-Og**, Release at -O2. At -O0, the default when no level is set,
     the firmware does not keep its real time. On the bench the IMU read fell behind (94 % catch-up reads, FIFO
     at its 48-word limit, 15.8 ms per batch) and the flight core ran at ~43 Hz instead of ~250 Hz. At -Og:
     ~500 IMU interrupts/s, 2.4 ms per batch at most (issue #80). `Tests/target/build_fw.py` builds with the level
     of the configuration, so the CI measures what STM32CubeIDE flashes;
   - **HAL time base TIM17 at priority 15** (NVIC → `TIM1_TRG_COM_TIM17`): FreeRTOS and the IMU interrupt must
     preempt it;
   - **motor outputs only in `Debug-Motors`**: that configuration defines `MOTORS_ENABLE=1` (PWM on PA0–PA3, power
     stage connected, props off); Debug and Release do not define it, so `motors.h` keeps 0 and a bench or flight
     build never drives the motor pins by accident. To debug it, use the launch `ACwing_FC_FW Debug-Motors` (it
     builds and loads `Debug-Motors/ACwing_FC_FW.elf`); select it in *Project → Build Configurations → Set
     Active* to build it from the hammer button;
   - TIM1 cannot replace TIM2 for the motors: its CH4 exists only on PA11 (USB_DM);
   - commit with LF line endings: `.gitattributes` converts them, and `git add --renormalize .` fixes a commit
     made before it.
2. Include paths: they are in `.cproject` (Debug, Debug-Motors and Release), among them `App/app`, `App/control`,
   `App/filters/iekf`, `App/filters/altitude_kf`, `App/filters/hover_est`, `App/telemetry`, `App/bsp`, `App/log`,
   the drivers and the third-party folders. A new source folder with headers must be added to **every**
   configuration: the CI job `firmware-target` builds the project from `.cproject` and fails otherwise.
   Locally, with `arm-none-eabi-gcc` installed:

   ```bash
   python3 "00 - FC_FW/Tests/target/build_fw.py" --config Debug
   ```

   It compiles every source folder of the configuration with the same paths and defines (at its own optimisation level), links with
   `STM32WB55RGVX_FLASH.ld` and prints the memory usage. It fails above 90 % of the static RAM or of the flash
   (`--max-ram-pct`, `--max-flash-pct`): the RAM left is the boot stack, which the interrupts use after the kernel
   starts, and the margin for growth. `--define "APP_HW_REV='A'"` builds the rev A flight board, whose flight log is
   on the W25Q flash instead of a 48 KB RAM buffer; the CI holds it to 80 % of the RAM.

   | NUCLEO bench, firmware 0.32 (log in RAM) | Flash (504 KB) | RAM (192 KB) |
   |---|---|---|
   | Release, -O2 | 178 KB, 35.3 % | 143 KB, 74.5 % |
   | Debug, -Og | 178 KB, 35.2 % | 143 KB, 74.6 % |

   The static RAM includes the FreeRTOS heap (32 KB, task stacks and queues; the sum of what is allocated is about 25 KB). What is really used of it, and the
   stack margin of each task, is in the SYSTEM frame (HANDOVER_FW §4, `heapMinFree`, `stackMinFree`). It does not replace the IDE build (optimisation and
   warning flags may differ), it catches missing paths, missing files and link errors.
3. FPU: FPv4-SP-D16, hard ABI. No library beside newlib-nano: CMSIS-DSP is no longer used (firmware 0.32.0).
4. `main.c` already calls `app_start()` and forwards the HAL callbacks
   (`HAL_GPIO_EXTI_Callback`, `HAL_I2C_MemRxCpltCallback`,
   `HAL_I2C_ErrorCallback`, `HAL_UART_TxCpltCallback`).
5. Debug/flash: `ACwing_FC_FW.launch` (ST-LINK GDB server, SWD, connect under reset).
6. BLE: the wireless stack must be flashed once on the Cortex-M0+ ([Wireless stack on the Cortex-M0+](ble.md#wireless-stack-on-the-cortex-m0)). Without
   it, the radio core never starts. Set `APP_TLM_BLE 0` to run on USB only.

7. **Bootloader and signed images (ADR 0015).** Two ways to build the application:
   - **plain** (the STM32CubeIDE project as it is): linked at 0x08000000, no bootloader. Use it with the debugger.
     Flashing it **erases MCUboot** from the board; load MCUboot again before a signed image.
   - **MCUboot**: the bootloader in the first 28 KB, the application in slot 0 after a 1 KB header, signed.

   ```bash
   make -C "00 - FC_FW/Boot"
   ```

   ```bash
   python3 "00 - FC_FW/Tests/target/build_fw.py" --mcuboot
   ```

   The telemetry, the log, the calibrations, the commands, the arming, the return to home, USB and the receivers of the GNSS are compiled for size (`COLD` in `build_fw.py`), the rest
   as in the IDE: a slot holds half of the flash. The CI stops at 90 % of it.

   The first command builds `Boot/build/acwing_boot.bin`. The second builds
   `Tests/target/build/Debug/ACwing_FC_FW.signed.bin`, signed with the development key in `Boot/keys`
   (`pip install imgtool`). The first time, with STM32CubeProgrammer, load `acwing_boot.bin` at **0x08000000**
   and `ACwing_FC_FW.signed.bin` at **0x08007000**. Later images arrive through slot 1 (0x08043000): with the
   debugger until the update over USB / BLE exists (ADR 0015 phase 2).

   The flash map is `Boot/port/acwing_flash_layout.h`, checked by `Tests/target/check_layout.py`:

   | Area | Address | Size |
   |---|---|---|
   | MCUboot | 0x08000000 | 28 KB |
   | slot 0, running image | 0x08007000 | 240 KB |
   | slot 1, new image (bench) | 0x08043000 | 236 KB |
   | configuration pages | 0x0807E000 | 8 KB |

   A new image runs once on trial. The firmware confirms it after 60 s of IMU and attitude estimate running, while
   disarmed (`app/boot_confirm.c`). Before that, any reset brings back the previous image.

   The STM32H743 has its own: [Bootloader](h7.md#bootloader).

Bring-up check in *Live Expressions*: `s_irqCount` grows by ~480/s at 960 Hz,
`s_diag.bus_err` stays 0, `s_est.running` (both in `flight_loop.c`) becomes 1 about 2 s after reset with the board
still. `s_diag.proc_cyc_max / 64` = worst-case processing time in µs.

All parameters live in `App/app/app_config.h`. The switches that matter for the
procedures below:

| Macro | Normal use | Comparison with MATLAB |
|---|---|---|
| `APP_TLM_REPLAY` | 0 | 1 |
| `APP_COMPARE_ORIGINAL` | 0 | 1 (base-equation test vs original) or 0 (extended-filter test) |
| `MAG_AXIS_MAP`, `MAG_HARD_IRON` | from [Magnetometer calibration](../tools/mag-calibration.md) | unchanged |
| `APP_TLM_BLE` | 1 (BLE + USB) or 0 (USB only) | unchanged (REPLAY is USB-only) |
| `APP_BLE_STATE_DECIM` | 4 (STATE at 60 Hz over BLE) | — |
