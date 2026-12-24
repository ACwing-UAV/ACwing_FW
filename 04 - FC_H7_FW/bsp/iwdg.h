/**
 * @file  iwdg.h
 * @brief Independent watchdog: about 100 ms on its own oscillator (LSI, 32 kHz). Stopped while the debugger halts the CPU.
 */
#ifndef IWDG_H
#define IWDG_H

#include <stdint.h>

#define IWDG_MS 100u

void iwdg_start(void);     /**< cannot be stopped any more */
void iwdg_feed(void);

#endif /* IWDG_H */
