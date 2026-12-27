/**
 * @file  esc_uart.c
 * @brief Telemetry wires of the ESCs (see esc_uart.h). Registers of RM0433, chapter 48 (USART).
 */
#include "esc_uart.h"
#include "clock.h"
#include "dma_ring.h"
#include "esc_tlm.h"
#include "mem.h"
#include "pins.h"
#include "stm32h7xx.h"

#define REQ_USART1_RX 41u                       /* DMAMUX1 request lines */
#define REQ_UART5_RX  65u
#define RING          64u                       /* 5.5 ms of a full wire; a turn of the loop takes 2 */
#define UART_ERRORS   (USART_ISR_FE | USART_ISR_NE)

typedef struct { USART_TypeDef *u; dma_ring_t rx; pin_t pin; } port_t;

static MEM_DMA_D2 uint8_t s_ring[2][RING];
static const port_t k_port[2] = {
    { UART5,  { DMA1_Stream5, DMAMUX1_Channel5, REQ_UART5_RX,  DMA1_S5_FLAGS, &UART5->RDR,  s_ring[0], RING }, PIN_TLM_A },
    { USART1, { DMA1_Stream6, DMAMUX1_Channel6, REQ_USART1_RX, DMA1_S6_FLAGS, &USART1->RDR, s_ring[1], RING }, PIN_TLM_B }
};
static uint32_t s_pos[2];
static uint8_t  s_up;
volatile uint32_t g_esc_uart_errors;

/* ------------------------------------------------------------ set-up */
static void uart_start(const port_t *p)
{
    p->u->CR1 = 0u;
    p->u->BRR = (CLOCK_APB_HZ + ETL_BAUD / 2u) / ETL_BAUD;
    p->u->CR2 = 0u;
    p->u->CR3 = USART_CR3_DMAR | USART_CR3_OVRDIS;      /* an overrun does not stop the reception: the checksum finds the loss */
    p->u->CR1 = USART_CR1_RE | USART_CR1_UE;
    p->u->ICR = 0xFFFFFFFFu;
}

int esc_uart_init(void)
{
    s_up = 0u;
    if (SystemCoreClock != CLOCK_CPU_HZ || !mem_dma_ok(s_ring, sizeof s_ring)) return -1;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->APB1LENR |= RCC_APB1LENR_UART5EN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    for (uint8_t k = 0; k < 2u; ++k) {
        pin_pull(k_port[k].pin, PIN_PULL_UP);
        pin_to_peripheral(k_port[k].pin);
        dring_start(&k_port[k].rx, &s_pos[k]);
        uart_start(&k_port[k]);
    }
    s_up = 1u;
    return 0;
}

/* ------------------------------------------------------------ reception */
uint32_t esc_uart_read(uint8_t k, uint8_t *b, uint32_t cap)
{
    if (!s_up || k > 1u) return 0u;
    const port_t *p = &k_port[k];
    if (p->u->ISR & UART_ERRORS) {
        g_esc_uart_errors++;
        p->u->ICR = USART_ICR_FECF | USART_ICR_NECF;
    }
    if (!dring_running(&p->rx)) {               /* a transfer error switches the stream off */
        g_esc_uart_errors++;
        dring_start(&p->rx, &s_pos[k]);
        return 0u;
    }
    return dring_read(&p->rx, &s_pos[k], b, cap);
}
