/**
 * @file  dshot_tim.c
 * @brief TIM3 and TIM5 with DMA1 for DShot (see dshot_tim.h). Registers of RM0433, chapters 39 (TIM2..TIM5), 15 (DMA) and
 *        17 (DMAMUX).
 *
 * At every update of the timer (one bit) the DMA writes the four compare values of the next bit through DMAR. The compare
 * registers have a preload, so a value written during a bit is used from the next one. After the 16 bits come two slots at
 * zero: when the DMA ends, the line is already low and stays low.
 */
#include "dshot_tim.h"
#include "clock.h"
#include "mem.h"
#include "pins.h"
#include "stm32h7xx.h"

#ifndef DSHOT_TIM_POLL                          /* the host test moves its timers here */
#define DSHOT_TIM_POLL() ((void)0)
#endif

#define REQ_TIM3_UP  27u                        /* DMAMUX1 request lines */
#define REQ_TIM5_UP  59u
#define S3           DMA1_Stream3               /* DMAMUX1 channels 3 and 4; streams 0-2: self-test and bridge */
#define S4           DMA1_Stream4
#define FLAGS_S3     0x0F400000u                /* all flags of stream 3 in LIFCR, of stream 4 in HIFCR */
#define FLAGS_S4     0x0000003Du
#define DCR_CCR1_4   ((3u << TIM_DCR_DBL_Pos) | (13u << TIM_DCR_DBA_Pos))    /* 4 writes from CCR1 (offset 0x34) */
#define CCMR_PWM1    (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE)
#define CCER_ALL     (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E)
#define FRAME_US     110u                       /* start to start: a frame of 60 us, and a pause */
#define POLLS_MAX    100000u                    /* if the cycle counter does not run */

_Static_assert(DSHOT_BURST_WORDS == 72u && DSHOT_CHANNELS == 4u, "burst of the DMA");
_Static_assert(CLOCK_TIM_HZ == 200000000u && DSHOT_RATE_DEFAULT == 300u, "frame time, see FRAME_US");

static MEM_DMA_D2 uint32_t s_stop[DSHOT_BURST_WORDS];        /* of dshot_tim_cut() only */
static volatile uint8_t s_up;
static uint32_t s_t0;

/* ------------------------------------------------------------ set-up */
static void stream_off(DMA_Stream_TypeDef *s)
{
    s->CR &= ~DMA_SxCR_EN;
    for (uint32_t i = 0; i < 10000u && (s->CR & DMA_SxCR_EN); ++i) DSHOT_TIM_POLL();
}

static void timer_setup(TIM_TypeDef *t, uint32_t period)
{
    t->CR1 = 0u;
    t->DIER = 0u;
    t->PSC = 0u;
    t->ARR = period - 1u;
    t->CCR1 = t->CCR2 = t->CCR3 = t->CCR4 = 0u;
    t->CCMR1 = CCMR_PWM1;                       /* channels 1, 2; the same bits for 3, 4 in CCMR2 */
    t->CCMR2 = CCMR_PWM1;
    t->DCR = DCR_CCR1_4;
    t->EGR = TIM_EGR_UG;                        /* the values above become the active ones */
    t->SR = 0u;
    t->CCER = CCER_ALL;
}

static void stream_setup(DMA_Stream_TypeDef *s, TIM_TypeDef *t)
{
    stream_off(s);
    s->FCR = 0u;                                /* direct mode */
    s->PAR = (uint32_t)&t->DMAR;
}

static void pins_setup(void)
{
    static const uint8_t m[] = { PIN_M1_MCU, PIN_M2_MCU, PIN_M3_MCU, PIN_M4_MCU, PIN_M5_MCU, PIN_M6_MCU, PIN_M7_MCU, PIN_M8_MCU };
    for (unsigned i = 0; i < sizeof m; ++i) {
        pin_pull((pin_t)m[i], PIN_PULL_DOWN);   /* low also while the pin changes hands */
        pin_to_peripheral((pin_t)m[i]);
    }
}

int dshot_tim_init(const void *buf, uint32_t len)
{
    dshot_timing_t t;
    s_up = 0u;
    if (SystemCoreClock != CLOCK_CPU_HZ || !mem_dma_ok(buf, len) || !mem_dma_ok(s_stop, sizeof s_stop)) return -1;
    if (dshot_timing(CLOCK_TIM_HZ, DSHOT_RATE_DEFAULT, &t) != 0) return -1;
    RCC->APB1LENR |= RCC_APB1LENR_TIM3EN | RCC_APB1LENR_TIM5EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB1ENR;
    __DSB();
    timer_setup(TIM3, t.period);
    timer_setup(TIM5, t.period);
    stream_setup(S3, TIM3);
    stream_setup(S4, TIM5);
    DMAMUX1_Channel3->CCR = REQ_TIM3_UP;
    DMAMUX1_Channel4->CCR = REQ_TIM5_UP;
    pins_setup();
    s_t0 = DWT->CYCCNT;
    s_up = 1u;
    return 0;
}

/* ------------------------------------------------------------ frames */
static uint8_t moving(void) { return (uint8_t)(((S3->CR | S4->CR) & DMA_SxCR_EN) != 0u); }

uint8_t dshot_tim_ready(void)
{
    DSHOT_TIM_POLL();
    return (uint8_t)(s_up && !moving() && DWT->CYCCNT - s_t0 >= CLOCK_CPU_HZ / 1000000u * FRAME_US);
}

/* The timer stands still until the DMA waits for its request. The update after the last word can have left a request
 * pending: it is served here, and writes the first slot early, into the preload. The frame is the same. */
static void one_start(TIM_TypeDef *t, DMA_Stream_TypeDef *s, const uint32_t *w)
{
    t->CR1 = 0u;
    t->DIER = 0u;
    t->CNT = 0u;
    t->SR = 0u;
    s->M0AR = (uint32_t)w;
    s->NDTR = DSHOT_BURST_WORDS;
    __DSB();                                    /* the words are in memory before the DMA reads them */
    s->CR = DMA_SxCR_PL | DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1 | DMA_SxCR_MINC | DMA_SxCR_DIR_0;
    s->CR |= DMA_SxCR_EN;
    t->DIER = TIM_DIER_UDE;
    t->CR1 = TIM_CR1_CEN;
}

void dshot_tim_start(const uint32_t *a, const uint32_t *b)
{
    if (!s_up) return;
    DMA1->LIFCR = FLAGS_S3;                     /* a stream does not start with its old flags set */
    DMA1->HIFCR = FLAGS_S4;
    one_start(TIM3, S3, a);
    one_start(TIM5, S4, b);
    s_t0 = DWT->CYCCNT;
}

static void lines_low(TIM_TypeDef *t)
{
    t->DIER = 0u;
    t->CCR1 = t->CCR2 = t->CCR3 = t->CCR4 = 0u;
    t->EGR = TIM_EGR_UG;
}

void dshot_tim_abort(void)
{
    stream_off(S3);
    stream_off(S4);
    lines_low(TIM3);
    lines_low(TIM5);
    s_t0 = DWT->CYCCNT;
}

/* ------------------------------------------------------------ fault */
static uint8_t wait_ready(void)
{
    const uint32_t t0 = DWT->CYCCNT;
    for (uint32_t i = 0; i < POLLS_MAX; ++i) {
        if (dshot_tim_ready()) return 1u;
        if (DWT->CYCCNT - t0 > CLOCK_CPU_HZ / 1000000u * (FRAME_US + 10u)) break;
    }
    return 0u;
}

void dshot_tim_cut(void)
{
    dshot_timing_t t;
    if (!s_up || dshot_timing(CLOCK_TIM_HZ, DSHOT_RATE_DEFAULT, &t) != 0) return;
    if (!wait_ready()) dshot_tim_abort();
    dshot_burst_stop(s_stop, &t);
    for (unsigned i = 0; i < 2u; ++i) {
        dshot_tim_start(s_stop, s_stop);
        if (!wait_ready()) dshot_tim_abort();
    }
    s_up = 0u;                                  /* nothing after this */
}
