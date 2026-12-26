/**
 * @file  esc_uart.c
 * @brief Telemetry wires of the ESCs (see esc_uart.h). Registers of RM0433, chapters 48 (USART), 15 (DMA) and 17 (DMAMUX).
 */
#include "esc_uart.h"
#include "clock.h"
#include "esc_tlm.h"
#include "mem.h"
#include "pins.h"
#include "stm32h7xx.h"

#define REQ_USART1_RX 41u                       /* DMAMUX1 request lines */
#define REQ_UART5_RX  65u
#define RING          64u                       /* 5.5 ms of a full wire; a turn of the loop takes 2 */
/* TRBUFF: without it a DMA stream can stop for ever with a USART (errata ES0392) */
#define DMA_RX        (DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_TRBUFF)
#define UART_ERRORS   (USART_ISR_FE | USART_ISR_NE)

typedef struct {
    USART_TypeDef          *u;
    DMA_Stream_TypeDef     *s;                  /* DMAMUX1 channel = number of the stream */
    DMAMUX_Channel_TypeDef *mux;
    uint32_t req, flags;                        /* all the flags of the stream in HIFCR */
    pin_t    pin;
} port_t;
static const port_t k_port[2] = {
    { UART5,  DMA1_Stream5, DMAMUX1_Channel5, REQ_UART5_RX,  0x00000F40u, PIN_TLM_A },
    { USART1, DMA1_Stream6, DMAMUX1_Channel6, REQ_USART1_RX, 0x003D0000u, PIN_TLM_B }
};

static MEM_DMA_D2 uint8_t s_ring[2][RING];
static uint32_t s_pos[2];
static uint8_t  s_up;
volatile uint32_t g_esc_uart_errors;

/* ------------------------------------------------------------ set-up */
static void dma_start(uint8_t k)
{
    const port_t *p = &k_port[k];
    p->s->CR &= ~DMA_SxCR_EN;
    for (uint32_t i = 0; i < 10000u && (p->s->CR & DMA_SxCR_EN); ++i) { }
    DMA1->HIFCR = p->flags;
    p->mux->CCR = p->req;
    p->s->FCR = 0u;                             /* direct mode, bytes */
    p->s->PAR = (uint32_t)&p->u->RDR;
    p->s->M0AR = (uint32_t)s_ring[k];
    p->s->NDTR = RING;
    s_pos[k] = 0u;
    p->s->CR = DMA_RX;
    p->s->CR |= DMA_SxCR_EN;
}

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
        dma_start(k);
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
    if (!(p->s->CR & DMA_SxCR_EN)) {            /* a transfer error switches the stream off */
        g_esc_uart_errors++;
        dma_start(k);
        return 0u;
    }
    const uint32_t end = (RING - p->s->NDTR) % RING;
    uint32_t n = 0u;
    while (n < cap && s_pos[k] != end) {
        b[n++] = s_ring[k][s_pos[k]];
        s_pos[k] = (s_pos[k] + 1u) % RING;
    }
    return n;
}
