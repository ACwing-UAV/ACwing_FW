/**
 * @file  sdmmc.h
 * @brief SDMMC1 with one data line, polled: the functions of app/sd_card.h. A task of low priority only: a block takes 0.4 ms of
 *        CPU, and any other task may interrupt it for as long as it wants (the hardware stops the clock of the card).
 */
#ifndef SDMMC_H
#define SDMMC_H

#include <stdint.h>

void    sdmmc_start(void);            /**< reset, pins, 400 kHz. Before a command: 1 ms */
void    sdmmc_full_speed(void);       /**< 12.5 MHz */
/** kind: 0 no answer, 1 short, 2 short without CRC, 3 long */
int32_t sdmmc_cmd(uint8_t cmd, uint32_t arg, uint32_t kind, uint32_t r[4]);
int32_t sdmmc_read(uint32_t arg, uint8_t *d);            /**< 512 bytes */
int32_t sdmmc_write(uint32_t arg, const uint8_t *d);

#endif /* SDMMC_H */
