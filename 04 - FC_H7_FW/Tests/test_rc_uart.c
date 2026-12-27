/**
 * @file  test_rc_uart.c
 * @brief bsp/rc_uart.c on ST's header, with the memory of UART4, DMA1 and DMAMUX1 at their real addresses, and the parsers of the
 *        receivers behind it. The test plays the DMA: it writes the ring and counts NDTR down.
 *
 * It proves the settings against the reference manual as read here, not against the silicon.
 */
#define _GNU_SOURCE
#include "clock.h"
#include "mem.h"
#include "pins.h"
#include "rc_input.h"
#include "rc_uart.h"
#include "stm32h7xx.h"
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

uint32_t   SystemCoreClock = CLOCK_CPU_HZ;
dwt_stub_t g_dwt;
static uint8_t    s_mem_ok = 1u, s_pin;
static pin_pull_t s_pull;
void test_poll(void) { }
void pin_to_peripheral(pin_t p) { s_pin = (uint8_t)(p == PIN_RC_RX_MCU); }
void pin_pull(pin_t p, pin_pull_t pull) { if (p == PIN_RC_RX_MCU) s_pull = pull; }
uint8_t mem_dma_ok(const void *p, uint32_t len) { (void)p; (void)len; return s_mem_ok; }

#define S      DMA1_Stream7
#define RING   512u
static void byte(uint8_t b)
{
    if (!(S->CR & DMA_SxCR_EN) || !(UART4->CR1 & USART_CR1_UE)) return;
    ((uint8_t *)(uintptr_t)S->M0AR)[RING - S->NDTR] = b;
    S->NDTR = S->NDTR > 1u ? S->NDTR - 1u : RING;
}

static int open_as(uint8_t proto)
{
    rc_uart_cfg_t c;
    rc_input_uart_cfg(proto, &c);
    return rc_uart_open(&c);
}

static double baud(void) { return 100e6 / UART4->BRR; }

static void test_settings(void)
{
    static const struct { uint8_t proto; double baud; uint32_t cr1, cr2; pin_pull_t pull; } k[] = {
        { RC_PROTO_CRSF, 420000.0, 0u, 0u, PIN_PULL_UP },
        { RC_PROTO_SBUS, 100000.0, USART_CR1_M0 | USART_CR1_PCE, USART_CR2_STOP_1 | USART_CR2_RXINV, PIN_PULL_DOWN },
        { RC_PROTO_IBUS, 115200.0, 0u, 0u, PIN_PULL_UP },
        { RC_PROTO_DSM,  115200.0, 0u, 0u, PIN_PULL_UP },
    };
    for (unsigned i = 0; i < sizeof k / sizeof *k; ++i) {
        s_pin = 0u;
        CHECK(open_as(k[i].proto) == 0 && s_pin && s_pull == k[i].pull, "protocol %u: pin", k[i].proto);
        CHECK(baud() > k[i].baud * 0.995 && baud() < k[i].baud * 1.005, "protocol %u: %.0f baud", k[i].proto, baud());
        CHECK(UART4->CR1 == (USART_CR1_RE | USART_CR1_UE | k[i].cr1) && UART4->CR2 == k[i].cr2, "protocol %u: %x %x", k[i].proto, (unsigned)UART4->CR1, (unsigned)UART4->CR2);
        CHECK((UART4->CR3 & (USART_CR3_DMAR | USART_CR3_OVRDIS)) == (USART_CR3_DMAR | USART_CR3_OVRDIS), "DMA");
    }
    CHECK((RCC->APB1LENR & RCC_APB1LENR_UART4EN) && (RCC->AHB1ENR & RCC_AHB1ENR_DMA1EN), "clocks");
    CHECK(DMAMUX1_Channel7->CCR == 63u && S->PAR == (uint32_t)(uintptr_t)&UART4->RDR && S->NDTR == RING, "DMA request");
    const uint32_t on = DMA_SxCR_EN | DMA_SxCR_CIRC | DMA_SxCR_MINC | DMA_SxCR_TRBUFF;
    CHECK(S->CR == on, "stream %x: circular, bytes, no interrupt", (unsigned)S->CR);
}

static void test_refused(void)
{
    uint8_t b[4];
    CHECK(open_as(RC_PROTO_CRSF) == 0, "open");
    byte(1u);
    CHECK(open_as(RC_PROTO_NONE) == 0 && !(UART4->CR1 & USART_CR1_UE) && !(S->CR & DMA_SxCR_EN) && rc_uart_read(b, 4u) == 0u, "no protocol: closed");
    SystemCoreClock = 64000000u;
    CHECK(open_as(RC_PROTO_CRSF) == -1 && rc_uart_read(b, 4u) == 0u, "slow clock: off");
    SystemCoreClock = CLOCK_CPU_HZ;
    s_mem_ok = 0u;
    CHECK(open_as(RC_PROTO_CRSF) == -1 && rc_uart_read(b, 4u) == 0u, "memory");
    s_mem_ok = 1u;
}

static void test_ring(void)
{
    uint8_t b[128], in = 0u, out = 0u;
    unsigned bad = 0u;
    (void)open_as(RC_PROTO_CRSF);
    for (unsigned t = 0; t < 3000u; ++t) {                              /* 0 to 100 bytes between two turns */
        for (unsigned i = 0; i < (t * 7u) % 101u; ++i) byte(in++);
        const uint32_t n = rc_uart_read(b, sizeof b);
        for (uint32_t i = 0; i < n; ++i) bad += b[i] != out++;
        bad += in != out;
    }
    CHECK(!bad, "%u bytes wrong or lost", bad);
}

static void test_errors(void)
{
    uint8_t b[4];
    (void)open_as(RC_PROTO_SBUS);
    const uint32_t e = rc_uart_errors();
    byte(7u);
    UART4->ISR = USART_ISR_PE;
    CHECK(rc_uart_read(b, 4u) == 1u && b[0] == 7u && rc_uart_errors() == e + 1u && (UART4->ICR & USART_ICR_PECF), "parity: counted and cleared");
    UART4->ISR = 0u;
    byte(1u);
    S->CR &= ~DMA_SxCR_EN;                                              /* transfer error */
    CHECK(rc_uart_read(b, 4u) == 0u && (S->CR & DMA_SxCR_EN) && DMA1->HIFCR == 0x0F400000u, "the DMA starts again, its flags cleared first");
    byte(3u);
    CHECK(rc_uart_read(b, 4u) == 1u && b[0] == 3u && rc_uart_errors() == e + 2u, "and receives");
}

/* one i-BUS frame through the port, the parser and the sticks: roll right, pitch forward, throttle down, yaw centred */
static void test_sticks(void)
{
    static const uint16_t us[14] = { 1750, 1750, 1000, 1500, 2000, 1000 };
    uint8_t f[32] = { 0x20, 0x40 }, b[64];
    uint16_t sum = 0xFFFFu;
    rc_state_t r;
    for (unsigned i = 0; i < 14u; ++i) { f[2 + 2 * i] = (uint8_t)(us[i] & 0xFFu); f[3 + 2 * i] = (uint8_t)(us[i] >> 8); }
    for (unsigned i = 0; i < 30u; ++i) sum = (uint16_t)(sum - f[i]);
    f[30] = (uint8_t)(sum & 0xFFu); f[31] = (uint8_t)(sum >> 8);
    rc_input_init();
    (void)rc_input_configure(RC_PROTO_IBUS, RC_MAP_AETR);
    (void)open_as(RC_PROTO_IBUS);
    for (uint32_t t = 0; t < 100u; t += 7u) {
        for (unsigned i = 0; i < 32u; ++i) byte(f[i]);
        rc_input_feed(b, rc_uart_read(b, sizeof b), t);
    }
    CHECK(rc_input_read(&r) && r.valid && r.frames >= 14u && r.roll == 500 && r.pitch == 500 && r.thr == -1000 && r.yaw == 0,
          "%u frames: %d %d %d %d", (unsigned)r.frames, r.roll, r.pitch, r.thr, r.yaw);
}

int main(void)
{
    static const uint32_t area[][2] = { { 0x40000000u, 0x30000u }, { 0x58024000u, 0x1000u } };
    for (unsigned i = 0; i < 2u; ++i)
        if (mmap((void *)(uintptr_t)area[i][0], area[i][1], PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) == MAP_FAILED) {
            perror("mmap"); return 1;
        }
    test_settings();
    test_refused();
    test_ring();
    test_errors();
    test_sticks();
    printf("rc uart: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail ? 1 : 0;
}
