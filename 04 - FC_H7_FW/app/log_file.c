/**
 * @file  log_file.c
 */
#include "log_file.h"
#include "sd_card.h"
#include "diskio.h"
#include "ff.h"
#include <string.h>

#define NEW_NAME "ACWING.NEW"                 /* until it is ready: a file with the final name is always complete */
#define NONE     0xFFFFFFFFu
_Static_assert(FF_MAX_SS == SD_BLOCK && LOG_SECTOR % SD_BLOCK == 0u && SD_BLOCK % LOG_PAGE == 0u, "pages in blocks in sectors");

static FATFS       s_fs;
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
static log_card_t why(FRESULT r)
{
    switch (r) {
    case FR_OK:              return LOG_CARD_OK;
    case FR_NO_FILESYSTEM:   return LOG_CARD_FORMAT;
    case FR_DENIED:          return LOG_CARD_FULL;
    case FR_NOT_ENOUGH_CORE: return LOG_CARD_BAD_FILE;              /* more than one piece: see locate() */
    default:                 return LOG_CARD_ERROR;
    }
}

/* first block and size of an open file in one piece */
static log_card_t locate(FIL *f)
{
    DWORD map[4] = { 4u };                                          /* room for one piece */
    if (f_size(f) < LOG_FILE_LEAST) return LOG_CARD_BAD_FILE;
    f->cltbl = map;
    const FRESULT r = f_lseek(f, CREATE_LINKMAP);
    f->cltbl = NULL;
    if (r != FR_OK) return why(r);
    const FSIZE_t size = f_size(f) < LOG_FILE_BYTES ? f_size(f) : LOG_FILE_BYTES;
    s_first = s_fs.database + s_fs.csize * (f->obj.sclust - 2u);
    s_flash = (log_flash_t){ .size = (uint32_t)(size - size % LOG_SECTOR), .read = lf_read, .prog = lf_prog, .erase = lf_erase };
    s_at = NONE;
    return LOG_CARD_OK;
}

static log_card_t find_file(const char *name)
{
    static FIL f;
    FRESULT r = f_open(&f, name, FA_READ);
    if (r != FR_OK) return why(r);
    const log_card_t s = locate(&f);
    r = f_close(&f);
    return s == LOG_CARD_OK ? why(r) : s;
}

/* the clusters can hold sectors of a log that was deleted: no header may be left */
static log_card_t clear_headers(void)
{
    memset(s_blk, 0xFF, sizeof s_blk);
    for (uint32_t a = 0; a < s_flash.size; a += LOG_SECTOR) if (store(a / SD_BLOCK) != 0) return LOG_CARD_ERROR;
    return LOG_CARD_OK;
}

static log_card_t make_file(void)
{
    static FIL f;
    (void)f_unlink(NEW_NAME);                                       /* of an attempt without its end */
    FRESULT r = f_open(&f, NEW_NAME, FA_WRITE | FA_CREATE_ALWAYS);
    if (r != FR_OK) return why(r);
    r = f_expand(&f, LOG_FILE_BYTES, 1u);
    const FRESULT c = f_close(&f);
    if (r != FR_OK || c != FR_OK) { (void)f_unlink(NEW_NAME); return why(r != FR_OK ? r : c); }
    log_card_t s = find_file(NEW_NAME);
    if (s == LOG_CARD_OK) s = clear_headers();
    return s == LOG_CARD_OK ? why(f_rename(NEW_NAME, LOG_FILE_NAME)) : s;
}

static log_card_t prepare(void)
{
    FRESULT r = f_mount(&s_fs, "", 1u);
    if (r != FR_OK) return why(r);
    r = f_stat(LOG_FILE_NAME, NULL);
    const log_card_t s = r == FR_OK ? find_file(LOG_FILE_NAME) : r == FR_NO_FILE ? make_file() : why(r);
    (void)f_mount(NULL, "", 0u);
    return s;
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

/* ------------------------------------------------------------ functions that FatFs calls */
DSTATUS disk_initialize(BYTE drive) { (void)drive; return 0u; }     /* sd_open() has done it */
DSTATUS disk_status(BYTE drive)     { (void)drive; return 0u; }

DRESULT disk_read(BYTE drive, BYTE *d, LBA_t block, UINT n)
{
    (void)drive;
    for (; n; --n, ++block, d += SD_BLOCK) if (sd_read(block, d) != 0) return RES_ERROR;
    return RES_OK;
}

DRESULT disk_write(BYTE drive, const BYTE *d, LBA_t block, UINT n)
{
    (void)drive;
    for (; n; --n, ++block, d += SD_BLOCK) if (sd_write(block, d) != 0) return RES_ERROR;
    return RES_OK;
}

DRESULT disk_ioctl(BYTE drive, BYTE cmd, void *d) { (void)drive; (void)d; return cmd == CTRL_SYNC ? RES_OK : RES_PARERR; }
