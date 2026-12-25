/**
 * @file  journal.c
 * @brief Append-only records in flash (see journal.h).
 */
#include "journal.h"
#include "nvm.h"
#include <stddef.h>
#include <string.h>

#define MAGIC   0x314A4341u              /* "ACJ1" */
#define TRIES   3u                       /* slots tried in one sector when a write does not read back */
#define ANY_ID  0xFFFFu

typedef struct {
    uint32_t magic;
    uint32_t id;
    uint32_t len;
    uint32_t seq;
    uint32_t data_crc;
    uint32_t rsv[2];
    uint32_t crc;                        /* of the fields above */
} header_t;
_Static_assert(sizeof(header_t) == FLASH_WORD_BYTES, "the header is one flash word: written whole or not at all");
_Static_assert(JRN_SLOTS <= 64u, "slots are kept in a 64-bit mask");

static uint32_t crc_step(uint32_t c, const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    while (len--) {
        c ^= *p++;
        for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return c;
}
static uint32_t crc32(const void *data, uint32_t len) { return ~crc_step(0xFFFFFFFFu, data, len); }

static uint32_t smaller(uint32_t a, uint32_t b) { return a < b ? a : b; }
static uint32_t slot_off(uint32_t slot) { return slot * JRN_SLOT_BYTES; }
static uint32_t data_off(uint32_t slot, uint32_t i) { return slot_off(slot) + FLASH_WORD_BYTES + i; }

static int word_blank(uint32_t off)
{
    uint32_t w[NVM_WORDS], all = 0xFFFFFFFFu;
    if (nvm_read(off, w) != 0) return 0;
    for (uint32_t i = 0; i < NVM_WORDS; ++i) all &= w[i];
    return all == 0xFFFFFFFFu;
}

static int slot_blank(uint32_t slot)
{
    for (uint32_t i = 0; i < JRN_SLOT_BYTES; i += FLASH_WORD_BYTES)
        if (!word_blank(slot_off(slot) + i)) return 0;
    return 1;
}

/* ---- reading ---- */
static int header_read(uint32_t slot, header_t *h)
{
    uint32_t w[NVM_WORDS];
    if (nvm_read(slot_off(slot), w) != 0) return 0;
    memcpy(h, w, sizeof *h);
    return h->magic == MAGIC && h->crc == crc32(h, offsetof(header_t, crc)) && h->len >= 1u && h->len <= JRN_MAX_BYTES;
}

/* checks the data of a record; the first cap bytes go to dst (cap 0: only the check) */
static int data_read(uint32_t slot, const header_t *h, uint8_t *dst, uint32_t cap)
{
    uint32_t w[NVM_WORDS], c = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < h->len; i += FLASH_WORD_BYTES) {
        if (nvm_read(data_off(slot, i), w) != 0) return 0;
        c = crc_step(c, w, smaller(h->len - i, FLASH_WORD_BYTES));
        if (i < cap) memcpy(dst + i, w, smaller(smaller(h->len, cap) - i, FLASH_WORD_BYTES));
    }
    return ~c == h->data_crc;
}

/* slot of the newest header with this id, leaving out the slots in skip; -1 = none */
static int newest_header(uint32_t id, uint64_t skip, header_t *h)
{
    int best = -1;
    for (uint32_t s = 0; s < JRN_SLOTS; ++s) {
        header_t x;
        if ((skip >> s) & 1u || !header_read(s, &x) || (id != ANY_ID && x.id != id)) continue;
        if (best < 0 || (int32_t)(x.seq - h->seq) > 0) { best = (int)s; *h = x; }
    }
    return best;
}

/* the same, with good data too */
static int newest_record(uint32_t id, header_t *h, uint8_t *dst, uint32_t cap)
{
    uint64_t skip = 0u;
    for (;;) {
        const int s = newest_header(id, skip, h);
        if (s < 0 || data_read((uint32_t)s, h, dst, cap)) return s;
        skip |= 1ull << s;
    }
}

uint32_t jrn_read(uint8_t id, void *dst, uint32_t cap)
{
    header_t h;
    return newest_record(id, &h, (uint8_t *)dst, cap) < 0 ? 0u : h.len;
}

/* ---- writing ---- */
static int slot_write(uint32_t slot, const header_t *h, const uint8_t *data)
{
    uint32_t w[NVM_WORDS];
    memcpy(w, h, sizeof w);
    if (nvm_program(slot_off(slot), w) != 0) return 0;
    for (uint32_t i = 0; i < h->len; i += FLASH_WORD_BYTES) {
        memset(w, 0xFF, sizeof w);
        memcpy(w, data + i, smaller(h->len - i, FLASH_WORD_BYTES));
        if (nvm_program(data_off(slot, i), w) != 0) return 0;
    }
    return 1;
}

static int slot_verify(uint32_t slot, const header_t *h)
{
    header_t r;
    return header_read(slot, &r) && memcmp(&r, h, sizeof r) == 0 && data_read(slot, h, NULL, 0u);
}

/* first slot of the sector after the last used one */
static uint32_t first_free(uint32_t sector)
{
    uint32_t n = JRN_PER_SECTOR;
    while (n > 0u && word_blank(slot_off(sector * JRN_PER_SECTOR + n - 1u))) --n;
    return n;
}

/* a slot that does not read back is left behind and the next one is used */
static int write_from(uint32_t sector, uint32_t n, const header_t *h, const uint8_t *data)
{
    for (uint32_t end = smaller(n + TRIES, JRN_PER_SECTOR); n < end; ++n) {
        const uint32_t slot = sector * JRN_PER_SECTOR + n;
        if (slot_blank(slot) && slot_write(slot, h, data) && slot_verify(slot, h)) return 0;
    }
    return -1;
}

static header_t header_make(uint8_t id, const void *data, uint32_t len)
{
    header_t last, h = { .magic = MAGIC, .id = id, .len = len, .seq = 1u, .data_crc = crc32(data, len) };
    if (newest_header(ANY_ID, 0u, &last) >= 0) h.seq = last.seq + 1u;       /* a cut record has used its number */
    h.crc = crc32(&h, offsetof(header_t, crc));
    return h;
}

int jrn_append(uint8_t id, const void *data, uint32_t len)
{
    if (len == 0u || len > JRN_MAX_BYTES) return -1;
    const header_t h = header_make(id, data, len);
    header_t last;
    const int newest = newest_record(ANY_ID, &last, NULL, 0u);
    const uint32_t cur = newest < 0 ? 1u : (uint32_t)newest / JRN_PER_SECTOR;    /* nothing saved: start in sector 0 */
    if (newest >= 0 && write_from(cur, first_free(cur), &h, (const uint8_t *)data) == 0) return 0;
    if (nvm_erase(cur ^ 1u) != 0) return -1;
    return write_from(cur ^ 1u, 0u, &h, (const uint8_t *)data);
}
