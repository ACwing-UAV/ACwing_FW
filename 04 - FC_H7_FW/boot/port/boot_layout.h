/**
 * @file  boot_layout.h
 * @brief The flash map of app/flash_map.h under the names that ../00 - FC_FW/Boot/port/flash_map.c uses.
 */
#ifndef BOOT_LAYOUT_H
#define BOOT_LAYOUT_H

#include "flash_map.h"

#define ACW_FLASH_BASE        MAP_BANK1_ADDR
#define ACW_FLASH_PAGE        FLASH_SECTOR_BYTES
#define ACW_FLASH_WRITE_ALIGN FLASH_WORD_BYTES
#define ACW_BOOT_OFF          (MAP_BOOT_ADDR - MAP_BANK1_ADDR)
#define ACW_BOOT_SIZE         MAP_BOOT_BYTES
#define ACW_SLOT0_OFF         (MAP_SLOT0_ADDR - MAP_BANK1_ADDR)
#define ACW_SLOT0_SIZE        MAP_SLOT0_BYTES
#define ACW_SLOT1_OFF         (MAP_SLOT1_ADDR - MAP_BANK1_ADDR)
#define ACW_SLOT1_SIZE        MAP_SLOT1_BYTES
#define ACW_CFG_OFF           (MAP_CFG_ADDR - MAP_BANK1_ADDR)

#endif /* BOOT_LAYOUT_H */
