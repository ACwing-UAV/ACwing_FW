/**
 * @file  cfg_flash.c
 * @brief The flash of App/app/cfg_store.c: records of the journal.
 */
#include "cfg_store.h"
#include "journal.h"

_Static_assert(sizeof(cfg_image_t) <= JRN_MAX_BYTES, "an image must fit one record");

uint32_t cfg_flash_read(uint8_t id, void *dst, uint32_t cap) { return jrn_read(id, dst, cap); }
int cfg_flash_write(uint8_t id, const void *data, uint32_t len) { return jrn_append(id, data, len); }
