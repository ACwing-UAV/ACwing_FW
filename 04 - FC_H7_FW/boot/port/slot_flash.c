/**
 * @file  slot_flash.c
 * @brief Slots on flash words with an ECC (see slot_flash.h).
 *
 * A write cut by a power loss leaves a flash word that cannot be read (double ECC error), and that must not be written
 * again before an erase. MCUboot does not know such a state, so a damaged word reads as what makes it go on safely:
 *
 *   - the last word of a slot is the magic number, the last thing written of a request. Damaged = blank: no request, and
 *     MCUboot erases the sector before it writes there again;
 *   - any other word reads as 0x01 bytes, "done": MCUboot writes each mark of its progress after the step it stands for, so
 *     the step was complete. Read as blank, it would repeat a step whose source may be gone. For the same reason a damaged
 *     confirmation counts as given: the application had decided to confirm.
 *     In an image the 0x01 bytes make the signature wrong, as they should.
 */
#include "slot_flash.h"
#include "boot_layout.h"
#include "flash_h7.h"
#include <string.h>

#define BLANK 0xFFu
#define DONE  0x01u

static int is_magic(uint32_t off)
{
    return off == ACW_SLOT0_OFF + ACW_SLOT0_SIZE - FLASH_WORD_BYTES || off == ACW_SLOT1_OFF + ACW_SLOT1_SIZE - FLASH_WORD_BYTES;
}

static void word_read(uint32_t off, uint32_t w[FLASH_WORD_N])
{
    if (flash_h7_read(ACW_FLASH_BASE + off, w) != 0) memset(w, is_magic(off) ? BLANK : DONE, FLASH_WORD_BYTES);
}

static int slots_read(uint32_t off, void *dst, uint32_t len)
{
    uint8_t *d = dst;
    uint32_t w[FLASH_WORD_N];
    while (len > 0u) {
        const uint32_t at = off % FLASH_WORD_BYTES, room = FLASH_WORD_BYTES - at, n = len < room ? len : room;
        word_read(off - at, w);
        memcpy(d, (const uint8_t *)w + at, n);
        off += n; d += n; len -= n;
    }
    return 0;
}

static int slots_program(uint32_t off, const void *src, uint32_t len)
{
    const uint8_t *s = src;
    uint32_t w[FLASH_WORD_N];
    for (uint32_t i = 0; i < len; i += FLASH_WORD_BYTES) {
        memcpy(w, s + i, FLASH_WORD_BYTES);
        if (flash_h7_program(ACW_FLASH_BASE + off + i, w) != 0) return -1;
    }
    return 0;
}

static int slots_erase(uint32_t off) { return flash_h7_erase(ACW_FLASH_BASE + off, 0); }

const acw_flash_ops_t g_slot_flash = { slots_read, slots_program, slots_erase };
