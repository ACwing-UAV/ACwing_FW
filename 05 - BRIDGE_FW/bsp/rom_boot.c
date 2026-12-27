/**
 * @file  rom_boot.c
 */
#include "rom_boot.h"
#include "main.h"

void rom_boot_leave(void)
{
    if (FLASH->ACR & FLASH_ACR_EMPTY) FLASH->ACR &= ~FLASH_ACR_EMPTY;
}
