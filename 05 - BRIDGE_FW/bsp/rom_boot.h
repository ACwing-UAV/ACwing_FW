/**
 * @file  rom_boot.h
 * @brief After a loading through ST's ROM bootloader.
 */
#ifndef ROM_BOOT_H
#define ROM_BOOT_H

/** First thing in main(). A chip that was empty at power-on keeps the flag "flash empty" until the next power-on, and every reset
 *  would start the ROM bootloader again: clears it. The STM32H743 resets this MCU 0.1 s later. */
void rom_boot_leave(void);

#endif /* ROM_BOOT_H */
