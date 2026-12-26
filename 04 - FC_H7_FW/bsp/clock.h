/**
 * @file  clock.h
 * @brief System clock: 400 MHz from the external clock of the board, or from the internal one if it does not start.
 *
 * | Clock | MHz |
 * |---|---|
 * | CPU | 400 |
 * | AXI, AHB | 200 |
 * | APB1..4 | 100 |
 * | timers of APB1 and APB2 (DShot) | 200 |
 * | PLL1 Q | 100 |
 * | PLL3 Q, USB | 48, only with the external clock |
 *
 * 400 MHz needs the core supply at VOS1 and 2 flash wait states. 480 MHz (VOS0) is not used: more heat, not needed yet.
 */
#ifndef CLOCK_H
#define CLOCK_H

#include <stdint.h>

#define CLOCK_CPU_HZ   400000000u
#define CLOCK_AHB_HZ   200000000u
#define CLOCK_APB_HZ   100000000u
#define CLOCK_TIM_HZ   200000000u

typedef enum {
    CLOCK_HSE = 0,          /**< external clock: normal                              */
    CLOCK_HSI = 1,          /**< it did not start: internal 64 MHz, about 1 % exact  */
    CLOCK_FAILED = 2,       /**< the supply or the PLL did not answer: still 64 MHz  */
} clock_source_t;

/** Called once, on the reset clock. It always returns: every wait has a limit. */
clock_source_t clock_init(void);
/** 48 MHz for the USB on PLL3 Q, exact. 0 without the external clock: the internal one is not good enough for USB. */
uint8_t clock_usb48(void);

#endif /* CLOCK_H */
