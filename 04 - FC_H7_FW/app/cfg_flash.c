/**
 * @file  cfg_flash.c
 * @brief The two "pages" of App/app/cfg_store.c on the journal: page 0 and page 1 are the two record ids.
 *
 * cfg_store writes them in turn, so the newest record of each id are the last two images saved. They are copied to RAM:
 * cfg_store never reads the flash itself, where a damaged word gives a bus fault.
 */
#include "cfg_store.h"
#include "journal.h"
#include <string.h>

_Static_assert(sizeof(cfg_image_t) <= JRN_MAX_BYTES, "an image must fit one record");

static cfg_image_t s_page[CFG_PAGES];

const void *cfg_flash_page(int page)
{
    if (page < 0 || page >= CFG_PAGES) return NULL;
    if (jrn_read((uint8_t)page, &s_page[page], sizeof s_page[page]) == 0u) memset(&s_page[page], 0xFF, sizeof s_page[page]);
    return &s_page[page];
}

int cfg_flash_write(int page, const void *data, uint32_t len)
{
    if (page < 0 || page >= CFG_PAGES) return -1;
    return jrn_append((uint8_t)page, data, len);
}
