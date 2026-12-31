/**
 * @file  card_file.h
 * @brief A file of the microSD card in one piece, made once at its full size: afterwards the firmware writes only blocks inside
 *        it and nothing of the file system changes, so a loss of supply never damages the card.
 *
 * FAT32 or FAT16, not exFAT. It takes some seconds when the file is made: LogTask only, on the ground.
 */
#ifndef CARD_FILE_H
#define CARD_FILE_H

#include <stdint.h>

typedef enum {
    LOG_CARD_NONE = 0,       /**< no card, or it does not answer            */
    LOG_CARD_OK,
    LOG_CARD_FORMAT,         /**< not FAT32: exFAT, or no format            */
    LOG_CARD_FULL,           /**< not enough room free in one piece         */
    LOG_CARD_BAD_FILE,       /**< the file is in pieces, or too small       */
    LOG_CARD_ERROR,          /**< the card failed while it was prepared     */
} log_card_t;

typedef struct { uint32_t first, blocks; } card_file_t;      /**< blocks of the card, of 512 bytes */

typedef struct {
    const char *name, *tmp;                       /**< tmp: until it is ready. A file with the final name is always complete */
    uint32_t    bytes, least;                     /**< size of a new one, and the least of one that is there */
    int32_t   (*clean)(const card_file_t *f);     /**< a new file holds what was on the card before; 0 = done */
} card_spec_t;

/** The card is started (sd_open). Finds the file or makes it; no other file is touched. f is valid with LOG_CARD_OK */
log_card_t card_file_get(const card_spec_t *spec, card_file_t *f);

#endif /* CARD_FILE_H */
