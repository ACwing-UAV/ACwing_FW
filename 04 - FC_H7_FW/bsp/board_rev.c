/**
 * @file  board_rev.c
 */
#include "board_rev.h"
#include "board_pins.h"
#include "stm32h7xx.h"

static char s_rev;                     /* 0 = not read: board_rev_ok() says no */

#ifdef BOARD_REV_PORT
#define PINS    3u
#define FIELD   (0x3Fu << (2u * BOARD_REV_PIN))        /* two bits for each pin in MODER and PUPDR */
#define PULL_UP (0x15u << (2u * BOARD_REV_PIN))
#define SETTLE  4000u                                  /* turns, over 10 us at 400 MHz: 50 kOhm and 20 pF need 5 us at most */

static uint32_t code(void)
{
    GPIO_TypeDef *const g = BOARD_REV_PORT;
    g->PUPDR = (g->PUPDR & ~FIELD) | PULL_UP;
    g->MODER &= ~FIELD;                                /* inputs */
    for (volatile uint32_t i = 0; i < SETTLE; ++i) { }
    const uint32_t v = (g->IDR >> BOARD_REV_PIN) & ((1u << PINS) - 1u);
    g->MODER |= FIELD;                                 /* analog again, without a pull: no current in the tied ones */
    g->PUPDR &= ~FIELD;
    return v;
}

void board_rev_read(void) { s_rev = (char)('A' + (7u - code())); }
#else
void board_rev_read(void) { s_rev = BOARD_HW_REV; }
#endif

char    board_rev(void)    { return s_rev; }
uint8_t board_rev_ok(void) { return (uint8_t)(s_rev == BOARD_HW_REV); }
