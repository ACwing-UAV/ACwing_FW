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

static void field2(volatile uint32_t *r, unsigned pin, uint32_t v)
{
    *r = (*r & ~(3u << (2u * pin))) | (v << (2u * pin));
}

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
    case PIN_SAFE_OPEN:     d->port->BSRR = bit; d->port->OTYPER |= bit; field2(&d->port->MODER, d->pin, MODE_OUT); break;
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
    *afr = (*afr & ~(0xFu << sh)) | ((uint32_t)d->af << sh);
    field2(&d->port->OSPEEDR, d->pin, 1u);
    field2(&d->port->MODER, d->pin, MODE_AF);
}

void pin_write(pin_t p, uint8_t high)
{
    s_pin[p].port->BSRR = high ? (1u << s_pin[p].pin) : (1u << (s_pin[p].pin + 16u));
}
