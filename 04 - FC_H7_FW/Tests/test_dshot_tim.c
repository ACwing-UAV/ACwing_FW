/**
 * @file  test_dshot_tim.c
 * @brief bsp/dshot_tim.c on a model of its registers: ST's header, with the memory of TIM3, TIM5, DMA1 and DMAMUX1 at their real
 *        addresses. The model makes the edges of the eight wires; an ESC reads them as AM32 does: 32 edges make a
 *        frame, whatever comes, and nothing looks for its start.
 *
 * It proves the settings against the reference manual as read here, not against the silicon.
 */
#define _GNU_SOURCE
#include "clock.h"
#include "dshot_tim.h"
#include "mem.h"
#include "pins.h"
#include "stm32h7xx.h"
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define TICKS_US 200u                       /* timer clock */
#define TIMEOUT  (500000u * TICKS_US)       /* of the ESC */

uint32_t   SystemCoreClock = CLOCK_CPU_HZ;
dwt_stub_t g_dwt;
static uint64_t s_now;                      /* ticks */

/* ================================================================ board */
static uint32_t s_pins, s_pulls;
static uint8_t  s_mem_ok = 1u;
void pin_to_peripheral(pin_t p) { s_pins |= 1u << p; }
void pin_pull(pin_t p, pin_pull_t pull) { if (pull == PIN_PULL_DOWN) s_pulls |= 1u << p; }
uint8_t mem_dma_ok(const void *p, uint32_t len) { (void)p; (void)len; return s_mem_ok; }

/* ================================================================ ESC */
typedef struct { uint32_t n; uint64_t edge[32]; uint64_t good_at; int value; uint32_t good, bad; } esc_t;
static esc_t E[8];

static void esc_frame(esc_t *e)
{
    const uint64_t len = e->edge[31] - e->edge[0];
    unsigned f = 0u, x = 0u;
    e->n = 0u;
    if (len < 48u * TICKS_US || len > 56u * TICKS_US) { e->bad++; return; }      /* two halves of two frames */
    for (unsigned b = 0; b < 16u; ++b) f = (f << 1) | ((e->edge[2u * b + 1u] - e->edge[2u * b]) > (len >> 5) ? 1u : 0u);
    for (unsigned k = 0; k < 4u; ++k) x ^= (f >> (4u * k)) & 0xFu;
    if (x) { e->bad++; return; }
    e->good++;
    e->good_at = e->edge[31];
    e->value = (int)(f >> 5);
}
static void esc_edge(esc_t *e, uint64_t t) { e->edge[e->n++] = t; if (e->n == 32u) esc_frame(e); }

/* ================================================================ timer + DMA */
typedef struct {
    TIM_TypeDef *t; DMA_Stream_TypeDef *s; DMAMUX_Channel_TypeDef *mux; uint32_t req, *isr; volatile uint32_t *clr; uint32_t flags, tcif;
    uint32_t active[4], done, was_en, pending;
} chan_t;
static chan_t   C[2];
static uint32_t s_lisr, s_hisr, s_errors, s_drop_stale, s_hang;

static void burst(chan_t *c)
{
    DMA_Stream_TypeDef *s = c->s;
    const uint32_t cr = DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1 | DMA_SxCR_MINC | DMA_SxCR_DIR_0;
    if ((s->CR & cr) != cr || (s->CR & (DMA_SxCR_CIRC | DMA_SxCR_DIR_1 | DMA_SxCR_PINC)) || c->mux->CCR != c->req ||
        s->PAR != (uint32_t)(uintptr_t)&c->t->DMAR) { s_errors++; return; }
    const uint32_t n = ((c->t->DCR & TIM_DCR_DBL) >> TIM_DCR_DBL_Pos) + 1u, base = c->t->DCR & TIM_DCR_DBA;
    for (uint32_t i = 0; i < n && s->NDTR; ++i) {
        ((volatile uint32_t *)c->t)[base + i] = ((const uint32_t *)(uintptr_t)s->M0AR)[c->done++];
        s->NDTR--;
    }
    if (!s->NDTR) { s->CR &= ~DMA_SxCR_EN; *c->isr |= c->tcif; c->was_en = 0u; }
}

static void load(chan_t *c)
{
    volatile uint32_t *const ccr = &c->t->CCR1;
    for (unsigned i = 0; i < 4u; ++i) c->active[i] = ccr[i];
}

static void update(chan_t *c, uint64_t at)
{
    const uint32_t pwm = (6u << 4) | TIM_CCMR1_OC1PE | (6u << 12) | TIM_CCMR1_OC2PE;
    load(c);
    if (c->t->CCMR1 != pwm || c->t->CCMR2 != pwm || c->t->CCER != 0x1111u) s_errors++;
    for (unsigned i = 0; i < 4u; ++i) {                     /* the pulse of the bit that starts now */
        const uint32_t w = c->active[i];
        if (!w) continue;
        if (w > c->t->ARR) s_errors++;
        esc_edge(&E[(c - C) * 4 + i], at);
        esc_edge(&E[(c - C) * 4 + i], at + w);
    }
    if (!(c->t->DIER & TIM_DIER_UDE)) return;
    if ((c->s->CR & DMA_SxCR_EN) && !s_hang) burst(c);
    else c->pending = 1u;
}

static void step(chan_t *c, uint32_t ticks)
{
    if (*c->clr) { *c->isr &= ~*c->clr; *c->clr = 0u; }
    if (c->t->EGR & TIM_EGR_UG) { c->t->EGR = 0u; c->t->CNT = 0u; load(c); }
    const uint32_t en = c->s->CR & DMA_SxCR_EN;
    if (en && !c->was_en) {                                 /* just enabled */
        c->done = 0u;
        if (*c->isr & c->flags) s_errors++;
        if (c->pending && !s_drop_stale && !s_hang) burst(c);
        c->pending = 0u;
    }
    c->was_en = c->s->CR & DMA_SxCR_EN;
    if (!(c->t->CR1 & TIM_CR1_CEN)) return;
    const uint32_t period = c->t->ARR + 1u;
    for (uint32_t left = ticks; left;) {
        const uint32_t to_end = period - c->t->CNT;
        if (left < to_end) { c->t->CNT += left; break; }
        left -= to_end;
        c->t->CNT = 0u;
        update(c, s_now + (ticks - left));
    }
}

static void run(uint32_t ticks)
{
    while (ticks) {
        const uint32_t n = ticks < 50u ? ticks : 50u;
        step(&C[0], n);
        step(&C[1], n);
        s_now += n;
        g_dwt.CYCCNT += 2u * n;
        ticks -= n;
    }
}
void test_poll(void) { run(50u); }                          /* DSHOT_TIM_POLL() of the driver */
static void run_us(uint32_t us) { run(us * TICKS_US); }

/* ================================================================ helpers */
static uint32_t W[2][DSHOT_BURST_WORDS];
static void frames(const uint16_t v[8])
{
    dshot_timing_t t;
    uint16_t f[8];
    (void)dshot_timing(CLOCK_TIM_HZ, DSHOT_RATE_DEFAULT, &t);
    for (unsigned i = 0; i < 8u; ++i) f[i] = dshot_frame(v[i], 0u);
    dshot_burst(W[0], &f[0], &t);
    dshot_burst(W[1], &f[4], &t);
}
static const uint16_t FLY[8] = { 1046u, 2047u, 48u, 0u, 1500u, 1u, 999u, 700u };

static void set_up(void)
{
    static const chan_t c0 = { .t = TIM3, .s = DMA1_Stream3, .mux = DMAMUX1_Channel3, .req = 27u, .isr = &s_lisr, .flags = 0x0F400000u, .tcif = DMA_LISR_TCIF3 },
                        c1 = { .t = TIM5, .s = DMA1_Stream4, .mux = DMAMUX1_Channel4, .req = 59u, .isr = &s_hisr, .flags = 0x3Du, .tcif = DMA_HISR_TCIF4 };
    memset((void *)(uintptr_t)TIM2_BASE, 0, 0x1000u);
    memset((void *)(uintptr_t)DMA1_BASE, 0, 0x1000u);
    C[0] = c0; C[1] = c1;
    C[0].clr = &DMA1->LIFCR; C[1].clr = &DMA1->HIFCR;
    memset(E, 0, sizeof E);
    s_lisr = s_hisr = s_errors = s_hang = s_pins = s_pulls = 0u;
    s_mem_ok = 1u;
    CHECK(dshot_tim_init(W, sizeof W) == 0, "init");
    run_us(200u);
}

static void send(const uint16_t v[8])
{
    frames(v);
    CHECK(dshot_tim_ready(), "ready");
    dshot_tim_start(W[0], W[1]);
}
static unsigned wrong(const uint16_t v[8]) { unsigned n = 0; for (unsigned i = 0; i < 8u; ++i) n += E[i].value != v[i]; return n; }

/* ================================================================ tests */
static void test_init(void)
{
    set_up();
    CHECK((RCC->APB1LENR & (RCC_APB1LENR_TIM3EN | RCC_APB1LENR_TIM5EN)) == (RCC_APB1LENR_TIM3EN | RCC_APB1LENR_TIM5EN), "clocks");
    CHECK(__builtin_popcount(s_pins) == 8 && __builtin_popcount(s_pulls) == 8, "pins %x", (unsigned)s_pins);
    CHECK(TIM3->ARR == 666u && TIM5->ARR == 666u, "DShot300");
    for (unsigned i = 0; i < 8u; ++i) CHECK(E[i].n == 0u, "no edge before the first frame");
    /* nothing at all without the clock or the memory */
    s_pins = 0u;
    SystemCoreClock = 64000000u;
    CHECK(dshot_tim_init(W, sizeof W) == -1 && !s_pins && !dshot_tim_ready(), "slow clock");
    SystemCoreClock = CLOCK_CPU_HZ;
    s_mem_ok = 0u;
    CHECK(dshot_tim_init(W, sizeof W) == -1 && !s_pins, "memory");
    TIM3->CR1 = 0u;
    dshot_tim_start(W[0], W[1]);
    dshot_tim_cut();
    CHECK(TIM3->CR1 == 0u, "nothing starts");
}

static void test_frames(uint32_t drop_stale)
{
    set_up();
    s_drop_stale = drop_stale;
    for (unsigned k = 0; k < 2000u; ++k) {
        uint16_t v[8];
        for (unsigned i = 0; i < 8u; ++i) v[i] = (uint16_t)((k * 131u + i * 977u) & 2047u);
        send(v);
        CHECK(!dshot_tim_ready(), "busy");
        run_us(k % 3u ? 2083u : 111u);                       /* the turns of the loop, or as fast as allowed */
        CHECK(wrong(v) == 0u, "frame %u: %u wires wrong", k, wrong(v));
    }
    for (unsigned i = 0; i < 8u; ++i) CHECK(E[i].good == 2000u && E[i].bad == 0u && E[i].n == 0u, "wire %u: %u good, %u bad", i, (unsigned)E[i].good, (unsigned)E[i].bad);
    CHECK(s_errors == 0u, "%u register errors", (unsigned)s_errors);
    /* one shot: with the CPU stopped nothing else leaves */
    run_us(20000u);
    CHECK(E[0].good == 2000u && E[0].n == 0u, "the lines stay low");
    s_drop_stale = 0u;
}

/* the fault handler, at every moment of a frame and of the pause after it */
static void test_cut(void)
{
    for (uint32_t at = 0u; at < 130u; ++at) {
        set_up();
        send(FLY); run_us(1000u);
        send(FLY); run_us(at);
        const uint64_t t0 = s_now;
        dshot_tim_cut();
        CHECK((s_now - t0) <= 400u * TICKS_US, "%u us", (unsigned)((s_now - t0) / TICKS_US));
        for (unsigned i = 0; i < 8u; ++i)
            CHECK(E[i].value == 0 && E[i].bad == 0u && E[i].n == 0u && E[i].good == 4u, "cut at %u us, wire %u: value %d, %u good", (unsigned)at, i, E[i].value, (unsigned)E[i].good);
        run_us(500u);
        CHECK(!dshot_tim_ready() && E[0].good == 4u, "nothing after it");
    }
}

/* why a frame must not be cut: the ESC does not hear the stops that follow */
static void test_why_not_abort(void)
{
    static const uint16_t stop[8] = { 0 };
    set_up();
    send(FLY); run_us(1000u);
    send(FLY); run_us(25u);
    dshot_tim_abort();
    const uint32_t good = E[0].good;
    for (unsigned k = 0; k < 100u; ++k) { run_us(1000u); send(stop); }
    CHECK(E[0].good == good && E[0].value == FLY[0], "the ESC model hears after a cut frame: AM32 does not");
}

static void test_stuck(void)
{
    set_up();
    send(FLY); run_us(1000u);
    s_hang = 1u;                                             /* the DMA does not answer any more */
    send(FLY); run_us(1000u);
    CHECK(!dshot_tim_ready(), "still busy");
    const uint64_t t0 = s_now;
    dshot_tim_cut();
    CHECK(s_now - t0 < 1000u * TICKS_US, "the fault handler always ends");
    set_up();
    s_hang = 1u;
    send(FLY); run_us(1000u);
    dshot_tim_abort();
    s_hang = 0u;
    run_us(200u);
    send(FLY); run_us(200u);
    CHECK(wrong(FLY) == 0u, "after the abort it works again: %u wrong", wrong(FLY));
}

int main(void)
{
    static const uint32_t area[][2] = { { 0x40000000u, 0x30000u }, { 0x58024000u, 0x1000u } };
    for (unsigned i = 0; i < 2u; ++i)
        if (mmap((void *)(uintptr_t)area[i][0], area[i][1], PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) == MAP_FAILED) {
            perror("mmap"); return 1;
        }
    test_init();
    test_frames(0u);
    test_frames(1u);
    test_cut();
    test_why_not_abort();
    test_stuck();
    printf("dshot timers: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail ? 1 : 0;
}
