/**
 * @file  i2c_sens.c
 * @brief I2C2 as controller (see i2c_sens.h). Registers of RM0433, chapter 47.
 */
#include "i2c_sens.h"
#include "clock.h"
#include "pins.h"
#include "stm32h7xx.h"

#define LIMIT_US   3000u                    /* of one transaction; longer only when a task above takes the CPU */
#define HALF_US    5u                       /* half a clock of the recovery: 100 kHz */
#define STUCK_CLOCKS 9u

/* Kernel clock APB1, 100 MHz; prescaler 4 = 40 ns. Low 1.4 us, high 0.8 us: with the rise time of 4.7 kOhm about 380 kHz.
 * Data hold 240 ns, data set-up 440 ns */
#define TIMING ((3u << I2C_TIMINGR_PRESC_Pos) | (10u << I2C_TIMINGR_SCLDEL_Pos) | (6u << I2C_TIMINGR_SDADEL_Pos) | \
                (19u << I2C_TIMINGR_SCLH_Pos) | (34u << I2C_TIMINGR_SCLL_Pos))
_Static_assert(CLOCK_APB_HZ == 100000000u, "TIMING is for this clock");

static uint32_t s_t0;

static uint8_t late(uint32_t us) { return (uint8_t)(DWT->CYCCNT - s_t0 > SystemCoreClock / 1000000u * us); }
static void pause_us(uint32_t us) { s_t0 = DWT->CYCCNT; while (!late(us)) { } }

/* ------------------------------------------------------------ set-up */
static void line(pin_t p, uint8_t released) { pin_open_drain(p, released); pause_us(HALF_US); }

static void free_the_bus(void)
{
    line(PIN_SENS_SDA, 1u);
    line(PIN_SENS_SCL, 1u);
    for (unsigned i = 0; i < STUCK_CLOCKS && !pin_read(PIN_SENS_SDA); ++i) {
        line(PIN_SENS_SCL, 0u);
        line(PIN_SENS_SCL, 1u);
    }
    line(PIN_SENS_SCL, 0u);                 /* a stop condition: every sensor waits for a start */
    line(PIN_SENS_SDA, 0u);
    line(PIN_SENS_SCL, 1u);
    line(PIN_SENS_SDA, 1u);
}

void i2c_sens_reset(void)
{
    /* the board has 4.7 kOhm; these weak ones keep the lines high on a NUCLEO with nothing connected */
    pin_pull(PIN_SENS_SCL, PIN_PULL_UP);
    pin_pull(PIN_SENS_SDA, PIN_PULL_UP);
    free_the_bus();
    RCC->APB1LENR |= RCC_APB1LENR_I2C2EN;
    (void)RCC->APB1LENR;
    RCC->APB1LRSTR |= RCC_APB1LRSTR_I2C2RST;
    RCC->APB1LRSTR &= ~RCC_APB1LRSTR_I2C2RST;
    (void)RCC->APB1LRSTR;
    I2C2->TIMINGR = TIMING;
    pin_to_peripheral(PIN_SENS_SCL);        /* they stay open drain */
    pin_to_peripheral(PIN_SENS_SDA);
    I2C2->CR1 = I2C_CR1_PE;
}

/* ------------------------------------------------------------ transactions */
/* The flag before the time: a task above may have used up the limit while the flag was coming. BERR is not looked at: it can
 * rise without a cause (ES0392) */
static int32_t wait_flag(uint32_t flag)
{
    for (;;) {
        const uint32_t isr = I2C2->ISR;
        if (isr & (I2C_ISR_NACKF | I2C_ISR_ARLO)) return -1;
        if (isr & flag) return 0;
        if (late(LIMIT_US)) return -1;
    }
}

/* off and on: the state machine, the flags and both lines are free again. The bit must be read as 0 in between */
static int32_t give_up(void)
{
    if (I2C2->ISR & I2C_ISR_NACKF) while (!(I2C2->ISR & I2C_ISR_STOPF) && !late(LIMIT_US)) { }   /* the stop is automatic */
    I2C2->CR1 = 0u;
    (void)I2C2->CR1;
    (void)I2C2->CR1;
    I2C2->CR1 = I2C_CR1_PE;
    return -1;
}

static int32_t finish(void)
{
    if (wait_flag(I2C_ISR_STOPF) != 0) return give_up();
    I2C2->ICR = I2C_ICR_STOPCF;
    return 0;
}

static void start(uint8_t addr7, uint32_t n, uint32_t mode)
{
    I2C2->CR2 = ((uint32_t)addr7 << 1) | (n << I2C_CR2_NBYTES_Pos) | mode | I2C_CR2_START;
}

/* the first byte is there before the start: with a late one the transfer can stall (ES0392) */
static void begin(uint8_t reg)
{
    s_t0 = DWT->CYCCNT;
    I2C2->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_ARLOCF | I2C_ICR_BERRCF;
    I2C2->TXDR = reg;
}

int32_t i2c_sens_read(uint8_t addr7, uint8_t reg, uint8_t *d, uint16_t len)
{
    if (len == 0u || len > I2C_SENS_MAX) return -1;
    begin(reg);
    if (I2C2->ISR & I2C_ISR_BUSY) return give_up();
    start(addr7, 1u, 0u);
    if (wait_flag(I2C_ISR_TC) != 0) return give_up();
    start(addr7, len, I2C_CR2_RD_WRN | I2C_CR2_AUTOEND);
    for (uint16_t i = 0; i < len; ++i) {
        if (wait_flag(I2C_ISR_RXNE) != 0) return give_up();
        d[i] = (uint8_t)I2C2->RXDR;
    }
    return finish();
}

int32_t i2c_sens_write(uint8_t addr7, uint8_t reg, const uint8_t *d, uint16_t len)
{
    if (len == 0u || len > I2C_SENS_MAX) return -1;
    begin(reg);
    if (I2C2->ISR & I2C_ISR_BUSY) return give_up();
    start(addr7, len + 1u, I2C_CR2_AUTOEND);
    for (uint16_t i = 0; i < len; ++i) {
        if (wait_flag(I2C_ISR_TXIS) != 0) return give_up();
        I2C2->TXDR = d[i];
    }
    return finish();
}
