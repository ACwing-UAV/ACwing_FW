/**
 * @file  iwdg.c
 * @brief Independent watchdog (see iwdg.h).
 */
#include "iwdg.h"
#include "stm32h7xx.h"

void iwdg_start(uint32_t ms)
{
    DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;
    IWDG1->KR = 0xCCCCu;                                  /* start; it also starts the LSI */
    IWDG1->KR = 0x5555u;                                  /* registers writable            */
    IWDG1->PR = 0u;                                       /* /4: 8 kHz                     */
    IWDG1->RLR = ms * 8u - 1u;
    for (uint32_t i = 0; i < 1000000u && IWDG1->SR; ++i) { }
    iwdg_feed();
}

void iwdg_feed(void) { IWDG1->KR = 0xAAAAu; }
