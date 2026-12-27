/**
 * @file  iwdg.h
 * @brief Independent watchdog: on its own oscillator (LSI, 32 kHz). Stopped while the debugger halts the CPU.
 */
#ifndef IWDG_H
#define IWDG_H

#include <stdint.h>

#define IWDG_MS 100u            /**< of the application */

void iwdg_start(uint32_t ms);  /**< up to 500 ms; cannot be stopped any more, but started again with another time */
void iwdg_feed(void);

#endif /* IWDG_H */
