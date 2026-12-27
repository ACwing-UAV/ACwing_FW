/**
 * @file  flash_map.h
 * @brief Who owns each part of the 2 MB of flash (ADR 0017). Two banks of 8 sectors of 128 KB; a sector is the
 *        smallest part that can be erased.
 *
 *   bank 1  sector  0      bootloader (MCUboot, boot/)
 *           sectors 1..7   slot 0, the application that runs
 *   bank 2  sectors 0..5   slot 1, the received update
 *           sectors 6..7   configuration (journal.h)
 *
 * All the code runs from bank 1 and everything erased by the application is in bank 2: the flash reads one bank while it
 * erases the other, so an erase of 1 s or more does not stop the code. The confirmation of an update is the only write in
 * bank 1: one word, disarmed (bsp/boot_slot.c).
 *
 * Slot 0 has one sector more than slot 1: MCUboot's swap-using-move needs it, and it wants the same sector size in both.
 * Tests/check_flash_map.py compares this file with the linker script.
 */
#ifndef FLASH_MAP_H
#define FLASH_MAP_H

#define FLASH_SECTOR_BYTES  0x20000u
#define FLASH_WORD_BYTES    32u          /**< programmed as a whole, once per erase; it has its own ECC */

#define MAP_BANK1_ADDR      0x08000000u
#define MAP_BANK2_ADDR      0x08100000u
#define MAP_BANK_BYTES      0x100000u

#define MAP_BOOT_ADDR       0x08000000u
#define MAP_BOOT_BYTES      0x20000u
#define MAP_SLOT0_ADDR      0x08020000u
#define MAP_SLOT0_BYTES     0xE0000u
#define MAP_SLOT1_ADDR      0x08100000u
#define MAP_SLOT1_BYTES     0xC0000u
#define MAP_CFG_ADDR        0x081C0000u
#define MAP_CFG_BYTES       0x40000u

#define MAP_CFG_SECTORS     (MAP_CFG_BYTES / FLASH_SECTOR_BYTES)
#define MAP_CFG_FIRST       ((MAP_CFG_ADDR - MAP_BANK2_ADDR) / FLASH_SECTOR_BYTES)   /**< number inside bank 2 */

/** Header of MCUboot in front of the image: 1 KB, the alignment that the vector table needs */
#define MAP_IMAGE_HEADER    0x400u
/** Hash and signature behind the image */
#define MAP_IMAGE_TLV       0xC00u
/** Largest image with its header and signature: each slot loses one sector for the swap state, and slot 0 one for the move */
#define MAP_IMAGE_MAX       (MAP_SLOT1_BYTES - FLASH_SECTOR_BYTES)

_Static_assert(MAP_BOOT_ADDR + MAP_BOOT_BYTES == MAP_SLOT0_ADDR, "bootloader and slot 0 are adjacent");
_Static_assert(MAP_SLOT0_ADDR + MAP_SLOT0_BYTES == MAP_BANK2_ADDR, "slot 0 ends with bank 1");
_Static_assert(MAP_SLOT1_ADDR == MAP_BANK2_ADDR, "slot 1 starts bank 2");
_Static_assert(MAP_SLOT1_ADDR + MAP_SLOT1_BYTES == MAP_CFG_ADDR, "slot 1 and configuration are adjacent");
_Static_assert(MAP_CFG_ADDR + MAP_CFG_BYTES == MAP_BANK2_ADDR + MAP_BANK_BYTES, "the configuration ends bank 2");
_Static_assert(MAP_SLOT0_BYTES == MAP_SLOT1_BYTES + FLASH_SECTOR_BYTES, "swap-using-move: one sector more in slot 0");
_Static_assert(MAP_CFG_SECTORS == 2u, "the journal uses two sectors");

#endif /* FLASH_MAP_H */
