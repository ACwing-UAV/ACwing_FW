/**
 * @file  card_file.c
 */
#include "card_file.h"
#include "sd_card.h"
#include "diskio.h"
#include "ff.h"
#include <stddef.h>

_Static_assert(FF_MAX_SS == SD_BLOCK, "a sector of FatFs is a block of the card");

static FATFS s_fs;
static FIL   s_f;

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
static log_card_t locate(FIL *f, const card_spec_t *spec, card_file_t *out)
{
    DWORD map[4] = { 4u };                                          /* room for one piece */
    if (f_size(f) < spec->least) return LOG_CARD_BAD_FILE;
    f->cltbl = map;
    const FRESULT r = f_lseek(f, CREATE_LINKMAP);
    f->cltbl = NULL;
    if (r != FR_OK) return why(r);
    const FSIZE_t size = f_size(f) < spec->bytes ? f_size(f) : spec->bytes;
    out->first = s_fs.database + s_fs.csize * (f->obj.sclust - 2u);
    out->blocks = (uint32_t)(size / SD_BLOCK);
    return LOG_CARD_OK;
}

static log_card_t find(const char *name, const card_spec_t *spec, card_file_t *out)
{
    FRESULT r = f_open(&s_f, name, FA_READ);
    if (r != FR_OK) return why(r);
    const log_card_t s = locate(&s_f, spec, out);
    r = f_close(&s_f);
    return s == LOG_CARD_OK ? why(r) : s;
}

static log_card_t make(const card_spec_t *spec, card_file_t *out)
{
    (void)f_unlink(spec->tmp);                                      /* of an attempt without its end */
    FRESULT r = f_open(&s_f, spec->tmp, FA_WRITE | FA_CREATE_ALWAYS);
    if (r != FR_OK) return why(r);
    r = f_expand(&s_f, spec->bytes, 1u);
    const FRESULT c = f_close(&s_f);
    if (r != FR_OK || c != FR_OK) { (void)f_unlink(spec->tmp); return why(r != FR_OK ? r : c); }
    log_card_t s = find(spec->tmp, spec, out);
    if (s == LOG_CARD_OK && spec->clean(out) != 0) s = LOG_CARD_ERROR;
    return s == LOG_CARD_OK ? why(f_rename(spec->tmp, spec->name)) : s;
}

log_card_t card_file_get(const card_spec_t *spec, card_file_t *f)
{
    FRESULT r = f_mount(&s_fs, "", 1u);
    if (r != FR_OK) return why(r);
    r = f_stat(spec->name, NULL);
    const log_card_t s = r == FR_OK ? find(spec->name, spec, f) : r == FR_NO_FILE ? make(spec, f) : why(r);
    (void)f_mount(NULL, "", 0u);
    return s;
}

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
