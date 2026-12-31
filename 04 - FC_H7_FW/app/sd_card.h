/**
 * @file  sd_card.h
 * @brief A microSD card as blocks of 512 bytes: start of the card, one block at a time, wait while it is busy.
 *
 * No registers and no RTOS (Tests/test_log_card.c); the board gives the functions of sd_hw_t. One data line at 12.5 MHz: the log
 * needs 4 kB/s, the raw record of the IMUs 75 kB/s and the USB port 1 MB/s at most, so four lines would only add wires that can fail.
 * After an error the card is gone: every call fails at once until sd_open() starts it again.
 */
#ifndef SD_CARD_H
#define SD_CARD_H

#include <stdint.h>

#define SD_BLOCK    512u
#define SD_START_MS 1000u          /**< the card has 1 s to start (SD specification) */
#define SD_BUSY_MS  600u           /**< a write: 250 ms, 500 ms for the largest cards */

typedef enum { SD_R_NONE = 0, SD_R_SHORT = 1, SD_R_SHORT_NO_CRC = 2, SD_R_LONG = 3 } sd_resp_t;

typedef struct {
    void     (*start)(void);                                  /**< peripheral from scratch, clock 400 kHz or less, on for 1 ms */
    void     (*full_speed)(void);
    int32_t  (*cmd)(uint8_t cmd, uint32_t arg, sd_resp_t kind, uint32_t r[4]);         /**< 0 = answered */
    int32_t  (*read)(uint32_t arg, uint8_t *d);               /**< CMD17 and its block. 0 = done, CRC good */
    int32_t  (*write)(uint32_t arg, const uint8_t *d);        /**< CMD24 and its block. 0 = accepted by the card */
    void     (*delay_ms)(uint32_t ms);
    uint32_t (*now_ms)(void);
} sd_hw_t;

void     sd_init(const sd_hw_t *hw);
int32_t  sd_open(void);                                       /**< 0 = a card is ready. Without a card it returns at once */
uint32_t sd_starts(void);                                     /**< changes at every sd_open(): block numbers kept from before are no longer valid */
uint32_t sd_id(void);                                         /**< tells one card from another */
uint8_t  sd_present(void);                                    /**< asks the card */
int32_t  sd_read(uint32_t block, uint8_t *d);
int32_t  sd_write(uint32_t block, const uint8_t *d);          /**< returns when the card has written it */
uint32_t sd_slowest_ms(void);                                 /**< longest write so far */

#endif /* SD_CARD_H */
