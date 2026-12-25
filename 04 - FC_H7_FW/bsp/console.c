/**
 * @file  console.c
 * @brief Text output on USART3 (see console.h).
 */
#include "console.h"
#include "clock.h"
#include "pins.h"
#include "stm32h7xx.h"

#if BOARD_CONSOLE
void console_init(void)
{
    RCC->APB1LENR |= RCC_APB1LENR_USART3EN;
    (void)RCC->APB1LENR;
    USART3->BRR = (SystemCoreClock == CLOCK_CPU_HZ ? CLOCK_APB_HZ : SystemCoreClock) / 115200u;
    USART3->CR1 = USART_CR1_TE | USART_CR1_UE;
    pin_to_peripheral(PIN_CONSOLE_TX);
}

static void put(char c)
{
    for (uint32_t i = 0; i < 1000000u && !(USART3->ISR & USART_ISR_TXE_TXFNF); ++i) { }
    USART3->TDR = (uint8_t)c;
}
#else
void console_init(void) { }
static void put(char c) { (void)c; }
#endif

void console_str(const char *s) { while (*s) put(*s++); }

static void number(uint32_t v, uint32_t base)
{
    char b[11];
    unsigned i = sizeof b;
    b[--i] = 0;
    do { b[--i] = "0123456789abcdef"[v % base]; v /= base; } while (v);
    console_str(&b[i]);
}

static void name_eq(const char *n) { put(' '); console_str(n); put('='); }
void console_kv(const char *n, uint32_t v) { name_eq(n); number(v, 10u); }
void console_kd(const char *n, float v)
{
    if (!(v > -2e8f && v < 2e8f)) { name_eq(n); console_str("nan"); return; }
    const uint32_t t = (uint32_t)((v < 0.0f ? -v : v) * 10.0f + 0.5f);
    name_eq(n);
    if (v < 0.0f && t) put('-');
    number(t / 10u, 10u); put('.'); number(t % 10u, 10u);
}
void console_kx(const char *n, uint32_t v) { name_eq(n); console_str("0x"); number(v, 16u); }
