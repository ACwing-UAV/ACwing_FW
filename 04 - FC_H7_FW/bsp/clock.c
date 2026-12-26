/**
 * @file  clock.c
 * @brief System clock (see clock.h). Registers of RM0433, chapters 6 (PWR) and 8 (RCC).
 */
#include "clock.h"
#include "board_pins.h"
#include "stm32h7xx.h"

#define PLL_IN_HZ  4000000u                      /* input of the PLL for every source */
#define PLL_N      200u                          /* VCO 800 MHz (range 192..836)      */
#define PLL_P      2u
#define PLL_Q      8u
#define PLL_R      2u
#define PLL3_N     96u                           /* VCO 384 MHz                       */
#define PLL3_Q     8u
_Static_assert(PLL_IN_HZ * PLL3_N / PLL3_Q == 48000000u, "PLL3 Q is the USB clock");
_Static_assert(BOARD_HSE_HZ % PLL_IN_HZ == 0u, "HSE must be a multiple of 4 MHz");
_Static_assert((uint64_t)PLL_IN_HZ * PLL_N / PLL_P == CLOCK_CPU_HZ, "PLL1 P is the CPU clock");

#define WAIT_LOOPS 1000000u                      /* some tens of ms at 64 MHz; the HSE needs about 2 */

static int wait_set(volatile uint32_t *r, uint32_t mask)
{
    for (uint32_t i = 0; i < WAIT_LOOPS; ++i) if ((*r & mask) == mask) return 1;
    return 0;
}

/* internal regulator (the only supply of this part number), then VOS1 */
static int supply_vos1(void)
{
    PWR->CR3 = (PWR->CR3 & ~(PWR_CR3_SCUEN | PWR_CR3_BYPASS)) | PWR_CR3_LDOEN;
    if (!wait_set(&PWR->CSR1, PWR_CSR1_ACTVOSRDY)) return 0;
    PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS) | (3u << PWR_D3CR_VOS_Pos);
    (void)PWR->D3CR;
    return wait_set(&PWR->D3CR, PWR_D3CR_VOSRDY);
}

static int hse_start(void)
{
#if BOARD_HSE_BYPASS
    RCC->CR |= RCC_CR_HSEBYP;                    /* before HSEON */
#endif
    RCC->CR |= RCC_CR_HSEON;
    if (wait_set(&RCC->CR, RCC_CR_HSERDY)) return 1;
    RCC->CR &= ~RCC_CR_HSEON;
    return 0;
}

static int pll1_start(uint32_t src, uint32_t src_hz)
{
    RCC->PLLCKSELR = (RCC->PLLCKSELR & ~(RCC_PLLCKSELR_PLLSRC | RCC_PLLCKSELR_DIVM1)) | src |
                     ((src_hz / PLL_IN_HZ) << RCC_PLLCKSELR_DIVM1_Pos);
    /* input 4..8 MHz, wide VCO, no fraction, outputs P, Q, R on */
    RCC->PLLCFGR = (RCC->PLLCFGR & ~(RCC_PLLCFGR_PLL1RGE | RCC_PLLCFGR_PLL1VCOSEL | RCC_PLLCFGR_PLL1FRACEN)) |
                   (2u << RCC_PLLCFGR_PLL1RGE_Pos) | RCC_PLLCFGR_DIVP1EN | RCC_PLLCFGR_DIVQ1EN | RCC_PLLCFGR_DIVR1EN;
    RCC->PLL1DIVR = ((PLL_N - 1u) << RCC_PLL1DIVR_N1_Pos) | ((PLL_P - 1u) << RCC_PLL1DIVR_P1_Pos) |
                    ((PLL_Q - 1u) << RCC_PLL1DIVR_Q1_Pos) | ((PLL_R - 1u) << RCC_PLL1DIVR_R1_Pos);
    RCC->CR |= RCC_CR_PLL1ON;
    return wait_set(&RCC->CR, RCC_CR_PLL1RDY);
}

/* dividers and flash wait states first, then the faster clock */
static int switch_to_pll1(void)
{
    RCC->D1CFGR = RCC_D1CFGR_HPRE_DIV2 | RCC_D1CFGR_D1PPRE_DIV2;                 /* CPU /1, bus /2, APB3 /2 */
    RCC->D2CFGR = RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
    RCC->D3CFGR = RCC_D3CFGR_D3PPRE_DIV2;
    const uint32_t acr = FLASH_ACR_LATENCY_2WS | (2u << FLASH_ACR_WRHIGHFREQ_Pos);   /* bus 185..210 MHz, VOS1 */
    FLASH->ACR = acr;
    if (!wait_set(&FLASH->ACR, acr)) return 0;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL1;
    for (uint32_t i = 0; i < WAIT_LOOPS; ++i)
        if ((RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL1) return 1;
    return 0;
}

clock_source_t clock_init(void)
{
    clock_source_t s = CLOCK_HSE;
    if (!supply_vos1()) return CLOCK_FAILED;
    int ok;
    if (hse_start()) ok = pll1_start(RCC_PLLCKSELR_PLLSRC_HSE, BOARD_HSE_HZ);
    else { s = CLOCK_HSI; ok = pll1_start(RCC_PLLCKSELR_PLLSRC_HSI, 64000000u); }
    if (!ok || !switch_to_pll1()) s = CLOCK_FAILED;
    SystemCoreClock = (s == CLOCK_FAILED) ? 64000000u : CLOCK_CPU_HZ;
    return s;
}

uint8_t clock_usb48(void)
{
    if ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL1 || (RCC->PLLCKSELR & RCC_PLLCKSELR_PLLSRC) != RCC_PLLCKSELR_PLLSRC_HSE) return 0u;
    if (RCC->CR & RCC_CR_PLL3ON) return 1u;
    RCC->PLLCKSELR = (RCC->PLLCKSELR & ~RCC_PLLCKSELR_DIVM3) | ((BOARD_HSE_HZ / PLL_IN_HZ) << RCC_PLLCKSELR_DIVM3_Pos);
    RCC->PLLCFGR = (RCC->PLLCFGR & ~(RCC_PLLCFGR_PLL3RGE | RCC_PLLCFGR_PLL3VCOSEL | RCC_PLLCFGR_PLL3FRACEN | RCC_PLLCFGR_DIVP3EN |
                                     RCC_PLLCFGR_DIVR3EN)) | (2u << RCC_PLLCFGR_PLL3RGE_Pos) | RCC_PLLCFGR_DIVQ3EN;
    RCC->PLL3DIVR = ((PLL3_N - 1u) << RCC_PLL3DIVR_N3_Pos) | (1u << RCC_PLL3DIVR_P3_Pos) |
                    ((PLL3_Q - 1u) << RCC_PLL3DIVR_Q3_Pos) | (1u << RCC_PLL3DIVR_R3_Pos);
    RCC->CR |= RCC_CR_PLL3ON;
    return (uint8_t)wait_set(&RCC->CR, RCC_CR_PLL3RDY);
}
