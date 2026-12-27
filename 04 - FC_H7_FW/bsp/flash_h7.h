/**
 * @file  flash_h7.h
 * @brief Internal flash of the STM32H743, one flash word (32 bytes) or one sector at a time. Registers of RM0433, chapter 4.
 *
 * Used by the bootloader (boot/), by the configuration (nvm_h7.c) and by the confirmation of an update (boot_slot.c). None of
 * them can reach the bootloader: sector 0 is refused here. One caller per bank at a time, never from an interrupt.
 *
 * The CPU stops while it needs a bank that is being written: 0.1 to 0.2 ms for a word, 1 s or more for a sector. The
 * application therefore erases bank 2 only.
 */
#ifndef FLASH_H7_H
#define FLASH_H7_H

#include <stdint.h>
#include "flash_map.h"

#define FLASH_WORD_N (FLASH_WORD_BYTES / 4u)     /**< 32-bit words in one flash word */

/** -1 = damaged (double ECC error: a write or an erase cut by a power loss) or wrong address; dst is then meaningless */
int flash_h7_read(uint32_t addr, uint32_t dst[FLASH_WORD_N]);
/** Once per erase, also when the new content is all ones. 0 = ok. */
int flash_h7_program(uint32_t addr, const uint32_t src[FLASH_WORD_N]);
/** The sector that starts at addr. wait() is called again and again meanwhile; NULL = nothing to do. 0 = ok. */
int flash_h7_erase(uint32_t addr, void (*wait)(void));

#endif /* FLASH_H7_H */
