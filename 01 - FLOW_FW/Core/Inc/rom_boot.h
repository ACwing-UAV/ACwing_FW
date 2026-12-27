/**
 * @file  rom_boot.h
 * @brief Way into ST's ROM bootloader and back, for the update through the flight controller (ADR 0022).
 *
 * At a reset the chip starts the ROM bootloader when the flag "flash empty" is set. The hardware sets that flag only at power-on,
 * from the first word of the flash; the software may write it, and a system reset leaves it as it is (RM0490, FLASH_ACR). So:
 *   enter  set the flag and reset. A power cut brings back the firmware that is in the flash.
 *   leave  the bootloader starts the new firmware with a jump, with the flag still set: clear it and reset once more, or the next
 *          watchdog reset would end in the bootloader. The reset also gives the firmware the chip as after power-on.
 */
#ifndef ROM_BOOT_H
#define ROM_BOOT_H

void rom_boot_enter(void);      /**< returns only when the flag cannot be written */
void rom_boot_leave(void);      /**< first thing in main() */

#endif /* ROM_BOOT_H */
