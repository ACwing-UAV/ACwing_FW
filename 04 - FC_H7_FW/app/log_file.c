/**
 * @file  log_file.c
 */
#include "log_file.h"
#include "sd_card.h"
#include <string.h>

#define NONE     0xFFFFFFFFu
_Static_assert(LOG_SECTOR % SD_BLOCK == 0u && SD_BLOCK % LOG_PAGE == 0u, "pages in blocks in sectors");

static log_flash_t s_flash;
static log_card_t  s_state;
static uint32_t    s_refused;                 /* id of the card, 0 = none */
static uint32_t    s_first;                   /* block of the card where the file starts */

/* ------------------------------------------------------------ the file as a flash */
/* One block in RAM, always equal to the card: pages are shorter than a block, and the reader takes 20 or 240 bytes at a time */
static uint8_t  s_blk[SD_BLOCK];
static uint32_t s_at = NONE;

static int load(uint32_t block)
{
    if (s_at == block) return 0;
    s_at = NONE;
    if (sd_read(s_first + block, s_blk) != 0) return -1;
    s_at = block;
    return 0;
}

static int store(uint32_t block)
{
    s_at = NONE;
    if (sd_write(s_first + block, s_blk) != 0) return -1;
    s_at = block;
    return 0;
}

static uint8_t inside(uint32_t addr, uint32_t n) { return (uint8_t)(n <= s_flash.size && addr <= s_flash.size - n); }

static int lf_read(void *ctx, uint32_t addr, void *buf, uint32_t n)
{
    (void)ctx;
    uint8_t *d = buf;
    if (!inside(addr, n)) return -1;
    while (n) {
        const uint32_t in = addr % SD_BLOCK, k = n < SD_BLOCK - in ? n : SD_BLOCK - in;
        if (load(addr / SD_BLOCK) != 0) return -1;
        memcpy(d, &s_blk[in], k);
        d += k; addr += k; n -= k;
    }
    return 0;
}

static int lf_prog(void *ctx, uint32_t addr, const void *buf, uint32_t n)
{
    (void)ctx;
    if (!inside(addr, n) || addr % LOG_PAGE + n > LOG_PAGE || load(addr / SD_BLOCK) != 0) return -1;
    memcpy(&s_blk[addr % SD_BLOCK], buf, n);
    return store(addr / SD_BLOCK);
}

/* the header goes first: a sector erased in part is an empty one */
static int lf_erase(void *ctx, uint32_t addr)
{
    (void)ctx;
    if (addr % LOG_SECTOR || !inside(addr, LOG_SECTOR)) return -1;
    memset(s_blk, 0xFF, sizeof s_blk);
    for (uint32_t i = 0; i < LOG_SECTOR / SD_BLOCK; ++i) if (store(addr / SD_BLOCK + i) != 0) return -1;
    return 0;
}

/* ------------------------------------------------------------ the file on the card */
/* the clusters can hold sectors of a log that was deleted: no header may be left */
static int32_t clear_headers(const card_file_t *f)
{
    memset(s_blk, 0xFF, sizeof s_blk);
    s_at = NONE;
    for (uint32_t b = 0; b < f->blocks; b += LOG_SECTOR / SD_BLOCK) if (sd_write(f->first + b, s_blk) != 0) return -1;
    return 0;
}

static log_card_t prepare(void)
{
    static const card_spec_t spec = { LOG_FILE_NAME, "ACWING.NEW", LOG_FILE_BYTES, LOG_FILE_LEAST, clear_headers };
    card_file_t f;
    const log_card_t s = card_file_get(&spec, &f);
    if (s != LOG_CARD_OK) return s;
    s_first = f.first;
    s_flash = (log_flash_t){ .size = f.blocks / (LOG_SECTOR / SD_BLOCK) * LOG_SECTOR, .read = lf_read, .prog = lf_prog, .erase = lf_erase };
    s_at = NONE;
    return LOG_CARD_OK;
}

const log_flash_t *log_file_open(void)
{
    if (sd_open() != 0) { s_state = LOG_CARD_NONE; s_refused = 0u; return NULL; }
    if (s_refused && s_refused == sd_id()) return NULL;
    s_state = prepare();
    /* after a read error FatFs can say "no file system": only a card that still answers is refused */
    if (s_state != LOG_CARD_OK && !sd_present()) s_state = LOG_CARD_ERROR;
    s_refused = s_state == LOG_CARD_OK || s_state == LOG_CARD_ERROR ? 0u : sd_id();
    return s_state == LOG_CARD_OK ? &s_flash : NULL;
}

log_card_t log_file_state(void) { return s_state; }
