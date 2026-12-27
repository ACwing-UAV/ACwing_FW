/**
 * @file  test_esc_uart.c
 * @brief bsp/esc_uart.c on ST's header, with the memory of USART1, UART5, DMA1 and DMAMUX1 at their real addresses. The test plays
 *        the DMA: it writes the ring and counts NDTR down.
 *
 * It proves the settings against the reference manual as read here, not against the silicon.
 */
#define _GNU_SOURCE
#include "clock.h"
#include "esc_uart.h"
#include "mem.h"
#include "pins.h"
#include "stm32h7xx.h"
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

uint32_t   SystemCoreClock = CLOCK_CPU_HZ;
dwt_stub_t g_dwt;
static uint32_t s_pins, s_pulls;
static uint8_t  s_mem_ok = 1u;
void test_poll(void) { }
void pin_to_peripheral(pin_t p) { s_pins |= (p == PIN_TLM_A ? 1u : p == PIN_TLM_B ? 2u : 4u); }
void pin_pull(pin_t p, pin_pull_t pull) { if (pull == PIN_PULL_UP) s_pulls |= (p == PIN_TLM_A ? 1u : p == PIN_TLM_B ? 2u : 4u); }
uint8_t mem_dma_ok(const void *p, uint32_t len) { (void)p; (void)len; return s_mem_ok; }

typedef struct { USART_TypeDef *u; DMA_Stream_TypeDef *s; DMAMUX_Channel_TypeDef *mux; uint32_t req; } wire_t;
static wire_t W[2];

static void byte(uint8_t k, uint8_t b)
{
    DMA_Stream_TypeDef *s = W[k].s;
    if (!(s->CR & DMA_SxCR_EN)) return;
    ((uint8_t *)(uintptr_t)s->M0AR)[64u - s->NDTR] = b;
    s->NDTR = s->NDTR > 1u ? s->NDTR - 1u : 64u;
}

static void set_up(void)
{
    const wire_t a = { UART5, DMA1_Stream5, DMAMUX1_Channel5, 65u }, b = { USART1, DMA1_Stream6, DMAMUX1_Channel6, 41u };
    W[0] = a; W[1] = b;
    memset((void *)(uintptr_t)UART5_BASE, 0, 0x400u);
    memset((void *)(uintptr_t)USART1_BASE, 0, 0x400u);
    memset((void *)(uintptr_t)DMA1_BASE, 0, 0x1000u);
    s_pins = s_pulls = 0u;
}

static void test_init(void)
{
    uint8_t b[4];
    set_up();
    SystemCoreClock = 64000000u;
    CHECK(esc_uart_init() == -1 && !s_pins && esc_uart_read(0u, b, 4u) == 0u, "slow clock: off");
    SystemCoreClock = CLOCK_CPU_HZ;
    s_mem_ok = 0u;
    CHECK(esc_uart_init() == -1 && !s_pins, "memory");
    s_mem_ok = 1u;
    CHECK(esc_uart_init() == 0 && s_pins == 3u && s_pulls == 3u, "pins %x, pull-ups %x", (unsigned)s_pins, (unsigned)s_pulls);
    CHECK((RCC->APB1LENR & RCC_APB1LENR_UART5EN) && (RCC->APB2ENR & RCC_APB2ENR_USART1EN) && (RCC->AHB1ENR & RCC_AHB1ENR_DMA1EN), "clocks");
    for (unsigned k = 0; k < 2u; ++k) {
        const double baud = 100e6 / W[k].u->BRR;
        CHECK(baud > 115200.0 * 0.995 && baud < 115200.0 * 1.005, "%.0f baud", baud);
        CHECK(W[k].u->CR1 == (USART_CR1_RE | USART_CR1_UE) && (W[k].u->CR3 & USART_CR3_DMAR) && !W[k].u->CR2, "8N1, receives only, no interrupt");
        CHECK(W[k].mux->CCR == W[k].req && W[k].s->PAR == (uint32_t)(uintptr_t)&W[k].u->RDR, "DMA request %u", (unsigned)W[k].mux->CCR);
        CHECK((W[k].s->CR & (DMA_SxCR_EN | DMA_SxCR_CIRC | DMA_SxCR_MINC | DMA_SxCR_TRBUFF)) == (DMA_SxCR_EN | DMA_SxCR_CIRC | DMA_SxCR_MINC | DMA_SxCR_TRBUFF) &&
              !(W[k].s->CR & (DMA_SxCR_DIR | DMA_SxCR_PINC | DMA_SxCR_PSIZE | DMA_SxCR_MSIZE | DMA_SxCR_TCIE | DMA_SxCR_HTIE | DMA_SxCR_TEIE)), "stream %x", (unsigned)W[k].s->CR);
    }
    CHECK(W[0].s->M0AR != W[1].s->M0AR, "two rings");
}

static void test_read(void)
{
    uint8_t b[20], in[2] = { 0u, 100u }, out[2] = { 0u, 100u };
    unsigned bad = 0u;
    set_up();
    (void)esc_uart_init();
    CHECK(esc_uart_read(0u, b, 20u) == 0u && esc_uart_read(1u, b, 20u) == 0u && esc_uart_read(2u, b, 20u) == 0u, "nothing yet");
    for (unsigned t = 0; t < 5000u; ++t) {                              /* 0 to 30 bytes between two turns */
        for (uint8_t k = 0; k < 2u; ++k) {
            for (unsigned i = 0; i < (t * 7u + k * 3u) % 31u; ++i) byte(k, in[k]++);
            for (uint32_t n; (n = esc_uart_read(k, b, 20u)) != 0u;) for (uint32_t i = 0; i < n; ++i) bad += b[i] != out[k]++;
            bad += in[k] != out[k];
        }
    }
    CHECK(!bad, "%u bytes wrong, lost or on the other wire", bad);
}

static void test_errors(void)
{
    uint8_t b[20];
    set_up();
    (void)esc_uart_init();
    const uint32_t e0 = g_esc_uart_errors;
    byte(1u, 7u);
    USART1->ISR = USART_ISR_FE;
    CHECK(esc_uart_read(1u, b, 20u) == 1u && b[0] == 7u && g_esc_uart_errors == e0 + 1u && (USART1->ICR & USART_ICR_FECF), "a wrong stop bit is counted and cleared");
    USART1->ISR = 0u;
    byte(0u, 1u); byte(0u, 2u);
    UART5->ISR = 0u;
    DMA1_Stream5->CR &= ~DMA_SxCR_EN;                                   /* transfer error */
    CHECK(esc_uart_read(0u, b, 20u) == 0u && (DMA1_Stream5->CR & DMA_SxCR_EN) && DMA1->HIFCR == 0xF40u, "the DMA starts again, its flags cleared first");
    byte(0u, 3u);
    CHECK(esc_uart_read(0u, b, 20u) == 1u && b[0] == 3u, "and receives");
}

int main(void)
{
    static const uint32_t area[][2] = { { 0x40000000u, 0x30000u }, { 0x58024000u, 0x1000u } };
    for (unsigned i = 0; i < 2u; ++i)
        if (mmap((void *)(uintptr_t)area[i][0], area[i][1], PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) == MAP_FAILED) {
            perror("mmap"); return 1;
        }
    test_init();
    test_read();
    test_errors();
    printf("esc uart: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail ? 1 : 0;
}
