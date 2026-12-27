/**
 * @file  rc_uart.c
 * @brief Serial port of the radio receiver: UART4, connector J5 (interface: rc_uart.h of App/bsp). Registers of RM0433,
 *        chapter 48 (USART).
 *
 * No interrupt: DMA1 stream 7 fills a ring and the RcTask reads it every 2 ms. It only receives: the transmit pin is not
 * driven. Settings of the protocol: speed, even parity, two stop bits, inverted level (SBUS).
 */
#include "rc_uart.h"
#include "clock.h"
#include "dma_ring.h"
#include "mem.h"
#include "pins.h"
#include "stm32h7xx.h"

#define REQ_UART4_RX 63u                        /* DMAMUX1 request line */
#define RING         512u                       /* 12 ms of CRSF at 420 kbaud without a pause */
#define UART_ERRORS  (USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)

static MEM_DMA_D2 uint8_t s_ring[RING];
static const dma_ring_t k_rx = { DMA1_Stream7, DMAMUX1_Channel7, REQ_UART4_RX, DMA1_S7_FLAGS, &UART4->RDR, s_ring, RING };
static uint32_t s_pos, s_err;
static uint8_t  s_open;

static void close_port(void)
{
    s_open = 0u;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->APB1LENR |= RCC_APB1LENR_UART4EN;
    (void)RCC->APB1LENR;
    UART4->CR1 = 0u;
    dring_stop(&k_rx);
}

/* the parity bit is the ninth: the DMA takes the eight below it */
static void uart_start(const rc_uart_cfg_t *c)
{
    UART4->BRR = (CLOCK_APB_HZ + c->baud / 2u) / c->baud;
    UART4->CR2 = (c->stop2 ? USART_CR2_STOP_1 : 0u) | (c->inverted ? USART_CR2_RXINV : 0u);
    UART4->CR3 = USART_CR3_DMAR | USART_CR3_OVRDIS;
    UART4->CR1 = USART_CR1_RE | USART_CR1_UE | (c->parity_even ? USART_CR1_M0 | USART_CR1_PCE : 0u);
    UART4->ICR = 0xFFFFFFFFu;
}

int rc_uart_open(const rc_uart_cfg_t *cfg)
{
    close_port();
    if (!cfg->baud) return 0;
    if (SystemCoreClock != CLOCK_CPU_HZ || !mem_dma_ok(s_ring, sizeof s_ring)) return -1;
    pin_pull(PIN_RC_RX_MCU, cfg->inverted ? PIN_PULL_DOWN : PIN_PULL_UP);       /* no receiver: the line is at rest */
    pin_to_peripheral(PIN_RC_RX_MCU);
    dring_start(&k_rx, &s_pos);
    uart_start(cfg);
    s_open = 1u;
    return 0;
}

uint32_t rc_uart_read(uint8_t *dst, uint32_t cap)
{
    if (!s_open) return 0u;
    if (UART4->ISR & UART_ERRORS) {
        s_err++;
        UART4->ICR = USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }
    if (!dring_running(&k_rx)) {                /* a transfer error switches the stream off */
        s_err++;
        dring_start(&k_rx, &s_pos);
        return 0u;
    }
    return dring_read(&k_rx, &s_pos, dst, cap);
}

uint32_t rc_uart_errors(void) { return s_err; }
