/**
 * @file  journal.h
 * @brief Records appended one after the other in the two configuration sectors of 128 KB (ADR 0017).
 *
 * A sector is split in 32 slots of 4 KB, one record per slot: a header (one flash word) and the data, each with a CRC-32.
 * Nothing is ever overwritten. When a sector is full the other one is erased and continues.
 *
 * Power loss at any point costs at most the record being written:
 *   - the header is written first, so a slot with data in it is never taken for a free one; every write is read back,
 *     and a slot that does not read back is left behind;
 *   - a record counts only when both CRCs are right;
 *   - only the sector that does NOT hold the newest record is erased, and it is always erased just before its first
 *     record: an erase that was cut may look finished and is not trusted.
 *
 * No state in RAM: every call looks at the flash. No hardware, no RTOS: host-tested.
 */
#ifndef JOURNAL_H
#define JOURNAL_H

#include <stdint.h>
#include "flash_map.h"

#define JRN_SLOT_BYTES 4096u
#define JRN_PER_SECTOR (FLASH_SECTOR_BYTES / JRN_SLOT_BYTES)
#define JRN_SLOTS      (2u * JRN_PER_SECTOR)
#define JRN_MAX_BYTES  (JRN_SLOT_BYTES - FLASH_WORD_BYTES)      /**< longest record */

/** Appends a record (1 .. JRN_MAX_BYTES bytes) and reads it back. 0 = ok, -1 = not saved, the earlier ones intact. */
int jrn_append(uint8_t id, const void *data, uint32_t len);

/** Newest valid record with this id: copies up to cap bytes, returns its length, 0 = none (dst is then meaningless).
 *  Only the newest record of all is guaranteed: older ones go with the erase of their sector. */
uint32_t jrn_read(uint8_t id, void *dst, uint32_t cap);

#endif /* JOURNAL_H */
