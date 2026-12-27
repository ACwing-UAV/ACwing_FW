/**
 * @file  slot_flash.h
 * @brief Flash of the two slots as MCUboot wants it (acw_flash_ops_t), on flash words with an ECC (bsp/flash_h7.h).
 *        The same code in the bootloader, in the application (bsp/boot_slot.c) and in the host test.
 */
#ifndef SLOT_FLASH_H
#define SLOT_FLASH_H

#include "flash_map_backend/flash_map_backend.h"

extern const acw_flash_ops_t g_slot_flash;

#endif /* SLOT_FLASH_H */
