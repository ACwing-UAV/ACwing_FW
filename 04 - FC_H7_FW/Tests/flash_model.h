/**
 * @file  flash_model.h
 * @brief The two configuration sectors of the STM32H743 in RAM, with the rules of the real flash, behind app/nvm.h.
 *
 *   - a flash word (32 bytes) is programmed once per erase, also when its new content is all ones;
 *   - a word cut while it is programmed: looks blank but does not take new data any more, or gives a double ECC error on
 *     reading, or is complete;
 *   - a sector cut while it is erased: old content, a mix of old, damaged and blank words, or all blank. In every case
 *     it must be erased again before it is used.
 * Breaking a rule does not stop the test: it is counted in fm_violations.
 */
#ifndef FLASH_MODEL_H
#define FLASH_MODEL_H

#include <setjmp.h>
#include <stdint.h>
#include "flash_map.h"

#define FM_WORDS_PER_SECTOR (FLASH_SECTOR_BYTES / FLASH_WORD_BYTES)
#define FM_WORDS            (2u * FM_WORDS_PER_SECTOR)

typedef enum { FM_BLANK, FM_WEAK, FM_GOOD, FM_DAMAGED } fm_state_t;
typedef enum { FM_CUT_EARLY, FM_CUT_HALF, FM_CUT_LATE, FM_CUT_KINDS } fm_cut_t;

typedef struct {
    uint8_t  byte[FM_WORDS][FLASH_WORD_BYTES];
    uint8_t  state[FM_WORDS];
    uint8_t  half_erased[2];
    uint8_t  bad_cell[FM_WORDS];                 /**< 1 = the word does not keep what is written */
    uint32_t erases[2];
} fm_flash_t;

extern fm_flash_t fm;
extern uint32_t   fm_violations;
extern uint32_t   fm_steps;                      /**< programs and erases since fm_power_on()      */
extern jmp_buf    fm_power_lost;                 /**< setjmp() before the code that can be cut     */

void fm_new(void);                               /**< a chip from the factory: all blank           */
void fm_power_on(void);                          /**< no cut planned, steps from 0                 */
void fm_cut_at(uint32_t step, fm_cut_t kind);    /**< the supply fails during this step (from 1)   */
void fm_damage(uint32_t off);                    /**< the flash word at this offset gives an ECC error */

#endif /* FLASH_MODEL_H */
