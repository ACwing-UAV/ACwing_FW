/**
 * @file  log_file.h
 * @brief The memory of the flight log on a microSD card: one file, ACWING.LOG, used as the ring of sectors of log/log_store.h.
 *
 * The file is made once, 16 MB in one piece (card_file.h): a loss of supply costs the last block. Only while it is made (some
 * seconds, the first start with a card) the card must not lose its supply. On a PC: `acwing-tools log split ACWING.LOG`.
 *
 * FAT32 or FAT16, not exFAT. No other file is touched, and an ACWING.LOG that cannot be used is left as it is.
 */
#ifndef LOG_FILE_H
#define LOG_FILE_H

#include <stdint.h>
#include "card_file.h"
#include "log_store.h"

#define LOG_FILE_NAME  "ACWING.LOG"
#define LOG_FILE_BYTES (16u * 1024u * 1024u)       /**< the most that log_store.c manages: about 80 minutes */
#define LOG_FILE_LEAST (256u * 1024u)              /**< an existing file must have this */

/** Finds or makes the file. NULL: see log_file_state(). It takes some seconds the first time: LogTask only. A card that was
 *  refused is not examined again until another one is there. */
const log_flash_t *log_file_open(void);
log_card_t log_file_state(void);

#endif /* LOG_FILE_H */
