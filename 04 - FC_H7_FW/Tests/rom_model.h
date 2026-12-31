/**
 * @file  rom_model.h
 * @brief Model of the STM32WB5MMG seen from its serial port and its two pins: flash, flag "flash empty", ROM bootloader (AN3155).
 */
#ifndef ROM_MODEL_H
#define ROM_MODEL_H

#include <stdint.h>

#define RM_FLASH (1024u * 1024u)
#define RM_RADIO (0xCA000u)                 /* the radio stack from here up: must never change */

extern struct rm {
    uint8_t  flash[RM_FLASH];
    uint8_t  boot0, in_rom, empty, reset, synced, fast;     /* fast: the port of the STM32H743 is not in ROM mode */
    uint16_t id;
    uint32_t bad, erased, writes;
    uint32_t flip_at, flips;                /* a wrong bit in this block, so many times */
    uint8_t  mute, nack;
} g_rm;

void rm_blank(void);
void rm_power(void);
void rm_reset(uint8_t low);
/** bytes from the STM32H743; the answer goes to rm_out */
void rm_in(const uint8_t *d, uint32_t n);
void rm_out(const uint8_t *d, uint32_t n);

#endif /* ROM_MODEL_H */
