/**
 * @file  pins.c
 * @brief Pin table of the board (see pins.h).
 */
#include "pins.h"
#include "stm32h7xx.h"

#define NO_AF 0xFFu
typedef struct { GPIO_TypeDef *port; uint8_t pin, af, safe; } pin_def_t;

static const pin_def_t s_pin[PIN_COUNT] = {
#define X(net, port, pin, fn, af, safe) [PIN_##net] = { GPIO##port, pin, af, PIN_SAFE_##safe },
    BOARD_PINS(X)
#undef X
};

enum { MODE_IN = 0u, MODE_OUT = 1u, MODE_AF = 2u };

/* tasks of different priority set pins of the same port: nobody in between */
static void change(volatile uint32_t *r, uint32_t clear, uint32_t set)
{
    const uint32_t m = __get_PRIMASK();
    __disable_irq();
    *r = (*r & ~clear) | set;
    __set_PRIMASK(m);
}

static void field2(volatile uint32_t *r, unsigned pin, uint32_t v) { change(r, 3u << (2u * pin), v << (2u * pin)); }

static void clocks_on(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIODEN |
                    RCC_AHB4ENR_GPIOEEN | RCC_AHB4ENR_GPIOHEN;
    (void)RCC->AHB4ENR;                                   /* the clock is on after the read back */
    __DSB();
}

/* the level is written before the direction: no wrong level in between */
static void safe_one(const pin_def_t *d)
{
    const uint32_t bit = 1u << d->pin;
    switch (d->safe) {
    case PIN_SAFE_LOW:      d->port->BSRR = bit << 16; field2(&d->port->MODER, d->pin, MODE_OUT); break;
    case PIN_SAFE_HIGH:     d->port->BSRR = bit;       field2(&d->port->MODER, d->pin, MODE_OUT); break;
    case PIN_SAFE_OPEN:     d->port->BSRR = bit; change(&d->port->OTYPER, 0u, bit); field2(&d->port->MODER, d->pin, MODE_OUT); break;
    case PIN_SAFE_PULLDOWN: field2(&d->port->PUPDR, d->pin, 2u); field2(&d->port->MODER, d->pin, MODE_IN); break;
    default: break;
    }
}

void pins_safe(void)
{
    clocks_on();
    for (unsigned i = 0; i < PIN_COUNT; ++i) safe_one(&s_pin[i]);
}

void pin_to_peripheral(pin_t p)
{
    const pin_def_t *d = &s_pin[p];
    if (d->af == NO_AF) return;
    volatile uint32_t *afr = &d->port->AFR[d->pin >> 3];
    const unsigned sh = 4u * (d->pin & 7u);
    change(afr, 0xFu << sh, (uint32_t)d->af << sh);
    field2(&d->port->OSPEEDR, d->pin, 1u);
    field2(&d->port->MODER, d->pin, MODE_AF);
}

void pin_write(pin_t p, uint8_t high)
{
    s_pin[p].port->BSRR = high ? (1u << s_pin[p].pin) : (1u << (s_pin[p].pin + 16u));
}

void pin_open_drain(pin_t p, uint8_t released)
{
    const pin_def_t *d = &s_pin[p];
    change(&d->port->OTYPER, 0u, 1u << d->pin);           /* before the output: never driven high */
    pin_write(p, released);
    field2(&d->port->MODER, d->pin, MODE_OUT);
}

void pin_input(pin_t p) { field2(&s_pin[p].port->MODER, s_pin[p].pin, MODE_IN); }

uint8_t pin_read(pin_t p) { return (uint8_t)((s_pin[p].port->IDR >> s_pin[p].pin) & 1u); }

void pin_pull(pin_t p, pin_pull_t pull) { field2(&s_pin[p].port->PUPDR, s_pin[p].pin, (uint32_t)pull); }

unsigned pin_irq_rising(pin_t p)
{
    const pin_def_t *d = &s_pin[p];
    const uint32_t bit = 1u << d->pin, port = ((uint32_t)d->port - GPIOA_BASE) / (GPIOB_BASE - GPIOA_BASE);
    const unsigned sh = 4u * (d->pin & 3u);
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    field2(&d->port->MODER, d->pin, MODE_IN);
    SYSCFG->EXTICR[d->pin >> 2] = (SYSCFG->EXTICR[d->pin >> 2] & ~(0xFu << sh)) | (port << sh);
    EXTI->RTSR1 |= bit;
    EXTI->FTSR1 &= ~bit;
    EXTI_D1->PR1 = bit;
    EXTI_D1->IMR1 |= bit;
    return d->pin;
}

static uint8_t motor_off(const pin_def_t *d)
{
    const uint32_t mode = (d->port->MODER >> (2u * d->pin)) & 3u;
    if (d->safe == PIN_SAFE_PULLDOWN) return (uint8_t)(mode == MODE_IN);
    return (uint8_t)(mode == MODE_OUT && (d->port->ODR & (1u << d->pin)) == 0u);
}

uint8_t pins_motors_off(void)
{
    static const uint8_t m[] = { PIN_M1_MCU, PIN_M2_MCU, PIN_M3_MCU, PIN_M4_MCU, PIN_M5_MCU, PIN_M6_MCU, PIN_M7_MCU, PIN_M8_MCU };
    for (unsigned i = 0; i < sizeof m; ++i) if (!motor_off(&s_pin[m[i]])) return 0u;
    return 1u;
}
