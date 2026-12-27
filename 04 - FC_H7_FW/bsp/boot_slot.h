/**
 * @file  boot_slot.h
 * @brief The update slots seen from the application (ADR 0021, 0024). Only in the image for the bootloader (make MCUBOOT=1).
 *
 * All but boot_slot_id() and boot_slot_trial() write to the flash, or read for long: one caller at a time, disarmed.
 */
#ifndef BOOT_SLOT_H
#define BOOT_SLOT_H

#include <stdint.h>

/** before the others */
void    boot_slot_init(void);
/** This firmware stays: without it, the bootloader takes the previous one back at the next start. 0 = ok, also when it was
 *  confirmed already. Disarmed only: the CPU stops for the write of one flash word (0.1 to 0.2 ms). */
int     boot_slot_confirm(void);
/** 1 = this firmware runs on trial: not confirmed yet */
uint8_t boot_slot_trial(void);
/** The image in slot 1: hash, signature and board, with the code of the bootloader. 0 = good. Some 100 ms, 2 KB of stack */
int     boot_slot_check(void);
/** Slot 1 at the next start, on trial. 0 = ok */
int     boot_slot_request(void);
/** Start of the SHA-256 of the running image; zeros if it has none */
void    boot_slot_id(uint8_t id[8]);
/** First 4 bytes of the number of this board in the signed images (boot/board_id.py) */
uint32_t boot_slot_board(void);

#endif /* BOOT_SLOT_H */
