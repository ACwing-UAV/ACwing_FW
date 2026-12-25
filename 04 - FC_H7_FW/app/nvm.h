/**
 * @file  nvm.h
 * @brief Raw access to the two configuration sectors: the only door of the application to its internal flash.
 *
 * Offsets are inside the configuration area (0 .. MAP_CFG_BYTES - 1): no caller can reach the code or the update. On the
 * STM32H743 it is bsp/nvm_h7.c, in the host tests Tests/flash_model.c. One task only, and never from an interrupt.
 */
#ifndef NVM_H
#define NVM_H

#include <stdint.h>
#include "flash_map.h"

#define NVM_WORDS (FLASH_WORD_BYTES / 4u)        /**< 32-bit words in one flash word */

/** Reads one flash word. -1 = damaged (double ECC error) or bad offset: dst is then meaningless. */
int nvm_read(uint32_t off, uint32_t dst[NVM_WORDS]);
/** Programs one flash word. It must be erased: a word can be programmed once per erase. 0 = ok. */
int nvm_program(uint32_t off, const uint32_t src[NVM_WORDS]);
/** Erases one sector (0 or 1), 1 s or more. 0 = ok. */
int nvm_erase(uint32_t sector);

/** Called again and again during an erase, so that the other tasks run. NULL (at start-up) = wait without it. */
void nvm_on_wait(void (*f)(void));

#endif /* NVM_H */
