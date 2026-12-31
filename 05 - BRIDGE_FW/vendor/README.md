# Files of ST for the radio of the STM32WB5MMG

The chip of the module is an STM32WB55 with its antenna, so the names of these files say `stm32wb55` or `stm32wbxx`.

| Folder | What | Licence |
|---|---|---|
| `Drivers/` | CMSIS device files and HAL of the STM32WB | `LICENSE.txt` in each folder |
| `Middlewares/ST/STM32_WPAN` | BLE stack: interface with the radio core | `LICENSE.txt` in the folder, or the header of the files |
| `STM32_WPAN/` | configuration of the stack and `app_ble.c`, with our three calls ([hooks](../../03%20-%20Docs/firmware/ble.md#hooks-in-the-st-code)) | header of the files |
| `Core/` | start of the radio core (`app_entry.c`), its timers, configuration headers | header of the files |
| `Utilities/lpm` | low-power manager used by the stack | header of the files |
| `startup_stm32wb55xx.s`, `STM32WB55xG_FLASH.ld` | start-up file, linker script | header of the files |

They were generated once with ST's tools and are now ordinary sources: no project file is needed to build them.
