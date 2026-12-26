/**
 * @file  adc_meas.c
 * @brief ADC1 and ADC3, injected group, software start (see adc_meas.h). RM0433 "Analog-to-digital converters".
 */
#include "adc_meas.h"
#include "board_pins.h"
#include "iwdg.h"
#include "stm32h7xx.h"

/* Kernel clock: HSI 64 MHz / 4 = 16 MHz. The chips of revision V halve it again (8 MHz), those of revision Y do not: both are
 * inside the limits. BOOST 01: 6.25 to 12.5 MHz on V; on Y the bit is only needed above 20 MHz. */
#define PRESC_DIV4   (2u << ADC_CCR_PRESC_Pos)
#define SMP_387_5    6u
#define OVS_16       ((15u << ADC_CFGR2_OVSR_Pos) | (4u << ADC_CFGR2_OVSS_Pos) | ADC_CFGR2_JOVSE)      /* sum of 16, / 16 */
#define CH_VREFINT   19u                                         /* of ADC3 */
#define VREFINT_CAL  (*(const volatile uint16_t *)0x1FF1E860u)   /* read at the factory with VREF+ = 3.3 V */
#define CAL_VREF     3.3f
#define FULL_SCALE   65535.0f
#define CAL_MS       45u                                         /* 165 010 clocks: 21 ms */
#ifndef ADC_POLL                                                 /* the host test moves its converters here */
#define ADC_POLL()   ((void)0)
#endif

static uint8_t s_up;

static void delay_us(uint32_t us)
{
    const uint32_t t0 = DWT->CYCCNT, n = us * (SystemCoreClock / 1000000u);
    while (DWT->CYCCNT - t0 < n) ADC_POLL();
}

/* 1 when (reg & mask) == want within ms */
static int wait_for(const volatile uint32_t *reg, uint32_t mask, uint32_t want, uint32_t ms)
{
    const uint32_t t0 = DWT->CYCCNT, n = ms * (SystemCoreClock / 1000u);
    while ((*reg & mask) != want) {
        if (DWT->CYCCNT - t0 > n) return 0;
        ADC_POLL();
    }
    return 1;
}

static void clocks_on(void)
{
    RCC->CR |= RCC_CR_HSION;
    RCC->D1CCIPR &= ~RCC_D1CCIPR_CKPERSEL;                                                     /* per_ck = HSI     */
    RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) | RCC_D3CCIPR_ADCSEL_1;                /* ADC clock = per_ck */
    RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN;
    RCC->AHB4ENR |= RCC_AHB4ENR_ADC3EN;
    (void)RCC->AHB4ENR;
    ADC12_COMMON->CCR = PRESC_DIV4;
    ADC3_COMMON->CCR = PRESC_DIV4 | ADC_CCR_VREFEN;
}

static int calibrate(ADC_TypeDef *a)
{
    a->CR = 0u;                                                  /* out of deep power down */
    a->CR = ADC_CR_ADVREGEN | ADC_CR_BOOST_0;
    delay_us(20u);
    a->CR |= ADC_CR_ADCALLIN;                                    /* linearity too: these are 16 bits */
    a->CR |= ADC_CR_ADCAL;
    iwdg_feed();
    const int ok = wait_for(&a->CR, ADC_CR_ADCAL, 0u, CAL_MS);
    iwdg_feed();
    return ok;
}

static void sampling(ADC_TypeDef *a, uint32_t ch)
{
    volatile uint32_t *const r = ch < 10u ? &a->SMPR1 : &a->SMPR2;
    a->PCSEL |= 1u << ch;
    *r |= SMP_387_5 << (3u * (ch % 10u));
}

static int start(ADC_TypeDef *a, uint32_t sequence)
{
    a->CFGR = ADC_CFGR_JQDIS;                                    /* 16 bits, no queue */
    a->CFGR2 = OVS_16;
    a->JSQR = sequence;
    delay_us(1u);
    a->ISR = ADC_ISR_ADRDY;
    a->CR |= ADC_CR_ADEN;
    return wait_for(&a->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY, 2u);
}

static void convert(void)
{
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC3->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC1->CR |= ADC_CR_JADSTART;
    ADC3->CR |= ADC_CR_JADSTART;
}

int adc_meas_init(void)
{
    s_up = 0u;
    clocks_on();
    if (!calibrate(ADC1) || !calibrate(ADC3)) return -1;
    sampling(ADC1, BOARD_CH_VBAT);
    sampling(ADC1, BOARD_CH_CUR_A);
    sampling(ADC1, BOARD_CH_CUR_B);
    sampling(ADC3, CH_VREFINT);
    if (!start(ADC1, (2u << ADC_JSQR_JL_Pos) | (BOARD_CH_VBAT << ADC_JSQR_JSQ1_Pos) | (BOARD_CH_CUR_A << ADC_JSQR_JSQ2_Pos) |
                     (BOARD_CH_CUR_B << ADC_JSQR_JSQ3_Pos)) ||
        !start(ADC3, CH_VREFINT << ADC_JSQR_JSQ1_Pos)) return -1;
    convert();
    s_up = 1u;
    return 0;
}

int adc_meas_read(adc_meas_t *m)
{
    if (!s_up || !(ADC1->ISR & ADC_ISR_JEOS) || !(ADC3->ISR & ADC_ISR_JEOS)) return -1;
    const uint32_t v = ADC1->JDR1, a = ADC1->JDR2, b = ADC1->JDR3, ref = ADC3->JDR1;
    convert();
    if (!ref) return -1;
    m->vref = CAL_VREF * (float)VREFINT_CAL / (float)ref;
    if (!(m->vref > 3.0f && m->vref < 3.6f)) return -1;
    m->vbat = m->vref * (float)v / FULL_SCALE;
    m->cur[0] = m->vref * (float)a / FULL_SCALE;
    m->cur[1] = m->vref * (float)b / FULL_SCALE;
    return 0;
}
