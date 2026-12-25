/**
 * @file  flash_test.h
 * @brief Test of the configuration flash on the board (make FLASH_TEST=1): what the host tests cannot show.
 *
 * IT ERASES THE SAVED CONFIGURATION. 70 images are saved and read back, enough to fill both sectors, then a flash word is
 * programmed twice on purpose: its ECC no longer matches, and the read must report it without a fault.
 */
#ifndef FLASH_TEST_H
#define FLASH_TEST_H

#include <stdint.h>

typedef struct {
    uint32_t saves;
    uint32_t failed;             /**< not saved, or read back different: must be 0                       */
    uint32_t ecc_seen;           /**< 1 = the damaged word was reported (0 in the emulator: no ECC there) */
    uint32_t save_us;            /**< longest save without an erase                                      */
    uint32_t erase_save_us;      /**< longest save with an erase                                         */
    uint32_t ticks_lost;         /**< in the saves with an erase: more than 1 = the erase stopped the code */
} flash_test_t;

/** From a task, with the scheduler running. About 5 s. */
void flash_test_run(flash_test_t *t);

#endif /* FLASH_TEST_H */
