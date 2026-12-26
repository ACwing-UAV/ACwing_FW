/**
 * @file  i2c_bus.c
 * @brief I2C1, I2C2 and I2C4 as controllers (see i2c_bus.h). Registers of RM0433, chapter 47.
 */
#include "i2c_bus.h"
#include "clock.h"
#include "pins.h"
#include "stm32h7xx.h"

#define LIMIT_US   3000u                    /* of one transaction; longer only when a task above takes the CPU */
#define BYTE_US    50u                      /* more for each byte: twice its time on the wire */
#define HALF_US    5u                       /* half a clock of the recovery: 100 kHz */
#define STUCK_CLOCKS 9u

/* Kernel clocks APB1 and APB4, 100 MHz; prescaler 4 = 40 ns. Low 1.4 us, high 0.8 us: with the rise time of 4.7 kOhm about
 * 380 kHz. Data hold 240 ns, data set-up 440 ns */
#define TIMING ((3u << I2C_TIMINGR_PRESC_Pos) | (10u << I2C_TIMINGR_SCLDEL_Pos) | (6u << I2C_TIMINGR_SDADEL_Pos) | \
                (19u << I2C_TIMINGR_SCLH_Pos) | (34u << I2C_TIMINGR_SCLL_Pos))
_Static_assert(CLOCK_APB_HZ == 100000000u, "TIMING is for this clock");

typedef struct { I2C_TypeDef *r; pin_t scl, sda; volatile uint32_t *en, *rst; uint32_t bit; } bus_def_t;
static const bus_def_t s_bus[I2C_BUS_N] = {
    [I2C_BUS_SENS] = { I2C2, PIN_SENS_SCL, PIN_SENS_SDA, &RCC->APB1LENR, &RCC->APB1LRSTR, RCC_APB1LENR_I2C2EN },
    [I2C_BUS_QWA]  = { I2C1, PIN_QWA_SCL,  PIN_QWA_SDA,  &RCC->APB1LENR, &RCC->APB1LRSTR, RCC_APB1LENR_I2C1EN },
    [I2C_BUS_QWB]  = { I2C4, PIN_QWB_SCL,  PIN_QWB_SDA,  &RCC->APB4ENR,  &RCC->APB4RSTR,  RCC_APB4ENR_I2C4EN },
};
_Static_assert(RCC_APB1LENR_I2C2EN == RCC_APB1LRSTR_I2C2RST && RCC_APB1LENR_I2C1EN == RCC_APB1LRSTR_I2C1RST &&
               RCC_APB4ENR_I2C4EN == RCC_APB4RSTR_I2C4RST, "one bit for clock and reset");

/* one transaction: each bus has its own task, so nothing here is shared */
typedef struct { I2C_TypeDef *r; uint32_t t0, limit; } xfer_t;

static uint32_t cycles_of(uint32_t us) { return SystemCoreClock / 1000000u * us; }
static uint8_t late(const xfer_t *x) { return (uint8_t)(DWT->CYCCNT - x->t0 > x->limit); }

/* ------------------------------------------------------------ set-up */
static void line(pin_t p, uint8_t released)
{
    pin_open_drain(p, released);
    const uint32_t t0 = DWT->CYCCNT;
    while (DWT->CYCCNT - t0 < cycles_of(HALF_US)) { }
}

static void free_the_bus(const bus_def_t *b)
{
    line(b->sda, 1u);
    line(b->scl, 1u);
    for (unsigned i = 0; i < STUCK_CLOCKS && !pin_read(b->sda); ++i) {
        line(b->scl, 0u);
        line(b->scl, 1u);
    }
    line(b->scl, 0u);                       /* a stop condition: every device waits for a start */
    line(b->sda, 0u);
    line(b->scl, 1u);
    line(b->sda, 1u);
}

/* two tasks can come here for two buses: the clock registers are shared */
static void clock_and_reset(const bus_def_t *b)
{
    const uint32_t m = __get_PRIMASK();
    __disable_irq();
    *b->en |= b->bit;
    (void)*b->en;
    *b->rst |= b->bit;
    *b->rst &= ~b->bit;
    (void)*b->rst;
    __set_PRIMASK(m);
}

void i2c_bus_reset(i2c_bus_t i)
{
    const bus_def_t *const b = &s_bus[i];
    /* the resistors are on the boards; these weak ones keep the lines high on a NUCLEO with nothing connected */
    pin_pull(b->scl, PIN_PULL_UP);
    pin_pull(b->sda, PIN_PULL_UP);
    free_the_bus(b);
    clock_and_reset(b);
    b->r->TIMINGR = TIMING;
    pin_to_peripheral(b->scl);              /* they stay open drain */
    pin_to_peripheral(b->sda);
    b->r->CR1 = I2C_CR1_PE;
}

/* ------------------------------------------------------------ transactions */
/* The flag before the time: a task above may have used up the limit while the flag was coming. BERR is not looked at: it can
 * rise without a cause (ES0392) */
static int32_t wait_flag(const xfer_t *x, uint32_t flag)
{
    for (;;) {
        const uint32_t isr = x->r->ISR;
        if (isr & (I2C_ISR_NACKF | I2C_ISR_ARLO)) return -1;
        if (isr & flag) return 0;
        if (late(x)) return -1;
    }
}

/* off and on: the state machine, the flags and both lines are free again. The bit must be read as 0 in between */
static int32_t give_up(const xfer_t *x)
{
    if (x->r->ISR & I2C_ISR_NACKF) while (!(x->r->ISR & I2C_ISR_STOPF) && !late(x)) { }   /* the stop is automatic */
    x->r->CR1 = 0u;
    (void)x->r->CR1;
    (void)x->r->CR1;
    x->r->CR1 = I2C_CR1_PE;
    return -1;
}

static int32_t finish(const xfer_t *x)
{
    if (wait_flag(x, I2C_ISR_STOPF) != 0) return give_up(x);
    x->r->ICR = I2C_ICR_STOPCF;
    return 0;
}

static void start(const xfer_t *x, uint8_t addr7, uint32_t n, uint32_t mode)
{
    x->r->CR2 = ((uint32_t)addr7 << 1) | (n << I2C_CR2_NBYTES_Pos) | mode | I2C_CR2_START;
}

static xfer_t begin(i2c_bus_t b, uint16_t len)
{
    const xfer_t x = { s_bus[b].r, DWT->CYCCNT, cycles_of(LIMIT_US + BYTE_US * len) };
    x.r->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_ARLOCF | I2C_ICR_BERRCF;
    return x;
}

static uint8_t bad(uint8_t reg_size, uint16_t len) { return (uint8_t)(reg_size > 2u || len == 0u || len > I2C_BUS_MAX); }

/* The register number. Its first byte is there before the start: with a late one the transfer can stall (ES0392) */
static int32_t send_reg(const xfer_t *x, uint8_t addr7, uint16_t reg, uint8_t size, uint32_t n, uint32_t mode)
{
    x->r->TXDR = (uint8_t)(size == 2u ? reg >> 8 : reg);
    if (x->r->ISR & I2C_ISR_BUSY) return -1;
    start(x, addr7, n, mode);
    if (size == 1u) return 0;
    if (wait_flag(x, I2C_ISR_TXIS) != 0) return -1;
    x->r->TXDR = (uint8_t)reg;
    return 0;
}

int32_t i2c_bus_read(i2c_bus_t b, uint8_t addr7, uint16_t reg, uint8_t reg_size, uint8_t *d, uint16_t len)
{
    if (bad(reg_size, len)) return -1;
    const xfer_t x = begin(b, len);
    if (reg_size == 0u) { if (x.r->ISR & I2C_ISR_BUSY) return give_up(&x); }
    else if (send_reg(&x, addr7, reg, reg_size, reg_size, 0u) != 0 || wait_flag(&x, I2C_ISR_TC) != 0) return give_up(&x);
    start(&x, addr7, len, I2C_CR2_RD_WRN | I2C_CR2_AUTOEND);
    for (uint16_t i = 0; i < len; ++i) {
        if (wait_flag(&x, I2C_ISR_RXNE) != 0) return give_up(&x);
        d[i] = (uint8_t)x.r->RXDR;
    }
    return finish(&x);
}

int32_t i2c_bus_write(i2c_bus_t b, uint8_t addr7, uint16_t reg, uint8_t reg_size, const uint8_t *d, uint16_t len)
{
    if (reg_size == 0u || bad(reg_size, len)) return -1;
    const xfer_t x = begin(b, len);
    if (send_reg(&x, addr7, reg, reg_size, (uint32_t)len + reg_size, I2C_CR2_AUTOEND) != 0) return give_up(&x);
    for (uint16_t i = 0; i < len; ++i) {
        if (wait_flag(&x, I2C_ISR_TXIS) != 0) return give_up(&x);
        x.r->TXDR = d[i];
    }
    return finish(&x);
}

int32_t i2c_bus_ping(i2c_bus_t b, uint8_t addr7)
{
    const xfer_t x = begin(b, 0u);
    if (x.r->ISR & I2C_ISR_BUSY) return give_up(&x);
    start(&x, addr7, 0u, I2C_CR2_AUTOEND);
    return finish(&x);
}
