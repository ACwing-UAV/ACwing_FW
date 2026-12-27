/**
 * @file  boot_slot.h
 * @brief The update slots seen from the application (ADR 0021). Only in the image for the bootloader (make MCUBOOT=1).
 */
#ifndef BOOT_SLOT_H
#define BOOT_SLOT_H

/** This firmware stays: without it, the bootloader takes the previous one back at the next start. 0 = ok, also when it was
 *  confirmed already. Disarmed only: the CPU stops for the write of one flash word (0.1 to 0.2 ms). */
int boot_slot_confirm(void);

#endif /* BOOT_SLOT_H */
