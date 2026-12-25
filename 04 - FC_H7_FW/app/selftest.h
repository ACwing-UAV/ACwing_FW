/**
 * @file  selftest.h
 * @brief Does the shared code of 00 - FC_FW/App run on this CPU? CRC of the telemetry, attitude filter, DMA memory.
 */
#ifndef SELFTEST_H
#define SELFTEST_H

#include <stdint.h>

enum { SELFTEST_CRC = 1u, SELFTEST_IEKF = 2u, SELFTEST_DMA = 4u, SELFTEST_ALL = 7u };

typedef struct {
    uint32_t passed;         /**< bits SELFTEST_*                                     */
    uint32_t iekf_cycles;    /**< one propagation and one accelerometer update        */
} selftest_t;

void selftest_run(selftest_t *r);

#endif /* SELFTEST_H */
