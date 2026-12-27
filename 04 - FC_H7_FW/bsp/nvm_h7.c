/**
 * @file  nvm_h7.c
 * @brief Configuration sectors in bank 2 of the STM32H743 (see app/nvm.h), on flash_h7.c.
 *
 * The code runs from bank 1, so it does not stop while bank 2 is busy. A read of bank 2 meanwhile would: nobody but this
 * file reads the area, and the MPU makes it Device memory (mem.c), without speculative reads and never in the caches.
 */
#include "nvm.h"
#include "flash_h7.h"

static void (*s_wait)(void);

void nvm_on_wait(void (*f)(void)) { s_wait = f; }

int nvm_read(uint32_t off, uint32_t dst[NVM_WORDS])
{
    return off < MAP_CFG_BYTES ? flash_h7_read(MAP_CFG_ADDR + off, dst) : -1;
}

int nvm_program(uint32_t off, const uint32_t src[NVM_WORDS])
{
    return off < MAP_CFG_BYTES ? flash_h7_program(MAP_CFG_ADDR + off, src) : -1;
}

int nvm_erase(uint32_t sector)
{
    return sector < MAP_CFG_SECTORS ? flash_h7_erase(MAP_CFG_ADDR + sector * FLASH_SECTOR_BYTES, s_wait) : -1;
}
