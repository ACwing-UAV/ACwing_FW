/**
 * @file  link_uart.c
 * @brief USART with DMA1 (see link_uart.h). Registers of RM0433, chapters 48 (USART), 15 (DMA) and 17 (DMAMUX).
 */
#include "link_uart.h"
#include "clock.h"
#include "mem.h"
#include "pins.h"
#include "stm32h7xx.h"
#include <string.h>

#if BOARD_LINK_USART == 3
#define U            USART3
#define U_IRQn       USART3_IRQn
#define U_IRQHandler USART3_IRQHandler
#define U_CLOCK      RCC_APB1LENR_USART3EN
#define REQ_RX       45u                        /* DMAMUX1 request lines */
#define REQ_TX       46u
#elif BOARD_LINK_USART == 2
#define U            USART2
#define U_IRQn       USART2_IRQn
#define U_IRQHandler USART2_IRQHandler
#define U_CLOCK      RCC_APB1LENR_USART2EN
#define REQ_RX       43u
#define REQ_TX       44u
#else
#error "BOARD_LINK_USART"
#endif

#define RX           DMA1_Stream1               /* DMAMUX1 channels 1 and 2; stream 0 is of the memory self-test */
#define TX           DMA1_Stream2
#define FLAGS_RX     0x00000F40u                /* all flags of stream 1 and of stream 2 in LISR, LIFCR */
#define FLAGS_TX     0x003D0000u
#define RX_SIZE      512u                       /* 2.5 ms; read at every 00, at a pause, at the half and at the end */
#define IRQ_PRIO     6u                         /* below the interrupts that FreeRTOS may not see (5) */
/* TRBUFF: without it a DMA stream can stop for ever with a USART (errata ES0392) */
#define DMA_COMMON   (DMA_SxCR_MINC | DMA_SxCR_PL_1 | DMA_SxCR_TRBUFF)

_Static_assert(CLOCK_APB_HZ % LINK_BAUD == 0u, "the baud rate is exact");

static MEM_DMA_D2 uint8_t s_rx[RX_SIZE];
static MEM_DMA_D2 uint8_t s_tx[LINK_TX_MAX];
static uint32_t s_pos;
volatile uint32_t g_uart_errors;

void link_uart_bridge_reset(uint8_t low) { pin_write(PIN_WB_NRST, (uint8_t)!low); }

/* ------------------------------------------------------------ set-up */
static void stream_stop(DMA_Stream_TypeDef *s)
{
    s->CR &= ~DMA_SxCR_EN;
    for (uint32_t i = 0; i < 10000u && (s->CR & DMA_SxCR_EN); ++i) { }
}

static void dma_setup(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB1ENR;
    stream_stop(RX);
    stream_stop(TX);
    DMA1->LIFCR = FLAGS_RX | FLAGS_TX;
    DMAMUX1_Channel1->CCR = REQ_RX;
    DMAMUX1_Channel2->CCR = REQ_TX;
    RX->FCR = TX->FCR = 0u;                     /* direct mode, bytes */
    RX->PAR = (uint32_t)&U->RDR;
    RX->M0AR = (uint32_t)s_rx;
    TX->PAR = (uint32_t)&U->TDR;
    TX->M0AR = (uint32_t)s_tx;
}

/* A transfer error switches the stream off (RM0433, DMA_SxCR.EN): without TEIE the reception would stop for ever, and
 * with it every command of the app and the link time */
static void rx_start(void)
{
    s_pos = 0u;
    RX->NDTR = RX_SIZE;
    RX->CR = DMA_COMMON | DMA_SxCR_CIRC | DMA_SxCR_HTIE | DMA_SxCR_TCIE | DMA_SxCR_TEIE;
    RX->CR |= DMA_SxCR_EN;
}

static void uart_setup(uint8_t rom)
{
    const uint32_t clock = SystemCoreClock == CLOCK_CPU_HZ ? CLOCK_APB_HZ : SystemCoreClock;
    RCC->APB1LENR |= U_CLOCK;
    (void)RCC->APB1LENR;
    U->CR1 &= ~USART_CR1_UE;                    /* alone: M0 and PCE may change only with the UART already off */
    U->CR1 = 0u;
    U->BRR = clock / (rom ? LINK_ROM_BAUD : LINK_BAUD);
    U->CR2 = 0u;                                /* the character to match is 00: end of a frame */
    U->CR3 = (rom ? 0u : USART_CR3_CTSE | USART_CR3_RTSE) | USART_CR3_DMAR | USART_CR3_DMAT | USART_CR3_EIE;
    /* M0 with PCE: 8 bits of data and the parity, which the DMA does not store */
    U->CR1 = rom ? USART_CR1_M0 | USART_CR1_PCE : 0u;       /* before UE */
    U->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
    U->ICR = 0xFFFFFFFFu;
    /* the pause too: the character match can come before the DMA has stored that byte */
    U->CR1 |= USART_CR1_CMIE | USART_CR1_IDLEIE;
}

static void pins_setup(void)
{
    pin_pull(PIN_BLE_TX, PIN_PULL_UP);          /* high while the UART is off for a moment (link_uart_stop) */
    pin_pull(PIN_BLE_RX, PIN_PULL_UP);
    pin_pull(PIN_BLE_CTS, PIN_PULL_DOWN);       /* bridge in reset: do not wait for it */
    pin_to_peripheral(PIN_BLE_TX);
    pin_to_peripheral(PIN_BLE_RX);
    pin_to_peripheral(PIN_BLE_CTS);
    pin_to_peripheral(PIN_BLE_RTS);
}

/* CTS and RTS are also the USB pins of the bridge, where its bootloader looks for a PC: nobody drives them meanwhile */
void link_uart_rom(uint8_t on)
{
    if (on) { pin_input(PIN_BLE_RTS); pin_input(PIN_BLE_CTS); }
    pin_write(PIN_WB_BOOT0, on);
    uart_setup(on);
    if (!on) { pin_to_peripheral(PIN_BLE_CTS); pin_to_peripheral(PIN_BLE_RTS); }
}

static void irq(IRQn_Type n)
{
    NVIC_SetPriority(n, IRQ_PRIO);
    NVIC_EnableIRQ(n);
}

void link_uart_init(void)
{
    dma_setup();
    rx_start();
    uart_setup(0u);
    pins_setup();
    irq(DMA1_Stream1_IRQn);
    irq(DMA1_Stream2_IRQn);
    irq(U_IRQn);
}

/* ------------------------------------------------------------ reception */
static void drain(void)
{
    const uint32_t end = (RX_SIZE - RX->NDTR) % RX_SIZE;
    if (end < s_pos) {
        link_uart_on_rx(&s_rx[s_pos], RX_SIZE - s_pos);
        s_pos = 0u;
    }
    if (end > s_pos) link_uart_on_rx(&s_rx[s_pos], end - s_pos);
    s_pos = end;
}

void DMA1_Stream1_IRQHandler(void)
{
    const uint32_t f = DMA1->LISR & FLAGS_RX;
    DMA1->LIFCR = f;
    drain();
    if (f & DMA_LISR_TEIF1) {
        g_uart_errors++;
        stream_stop(RX);
        DMA1->LIFCR = FLAGS_RX;
        rx_start();                             /* the frame in progress is lost: its CRC says so */
    }
}

/* ------------------------------------------------------------ transmission */
void link_uart_start(const uint8_t *data, uint16_t n)
{
    if (n > LINK_TX_MAX) n = LINK_TX_MAX;
    memcpy(s_tx, data, n);
    stream_stop(TX);
    DMA1->LIFCR = FLAGS_TX;
    TX->NDTR = n;
    __DSB();                                    /* s_tx written before the DMA reads it */
    TX->CR = DMA_COMMON | DMA_SxCR_DIR_0 | DMA_SxCR_TCIE;
    TX->CR |= DMA_SxCR_EN;
}

void link_uart_stop(void)
{
    const uint32_t off = __get_PRIMASK();
    __disable_irq();
    stream_stop(TX);
    DMA1->LIFCR = FLAGS_TX;                     /* no end for a frame that was cut */
    U->CR1 &= ~USART_CR1_TCIE;
    /* The UART holds one byte that CTS stopped: it can be the last 00, and it would complete the old frame. Only
     * switching the UART off discards it. A frame being received is lost: its CRC says so. */
    U->CR1 &= ~USART_CR1_UE;
    __DSB();
    U->CR1 |= USART_CR1_UE;
    if (!off) __enable_irq();
}

void DMA1_Stream2_IRQHandler(void)
{
    const uint32_t f = DMA1->LISR & FLAGS_TX;
    DMA1->LIFCR = f;
    if (f & DMA_LISR_TCIF2) U->CR1 |= USART_CR1_TCIE;   /* the DMA has ended, the last byte has not left yet */
}

void U_IRQHandler(void)
{
    const uint32_t isr = U->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) g_uart_errors++;    /* an overrun stops the reception until cleared */
    U->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF | USART_ICR_CMCF | USART_ICR_IDLECF;
    drain();
    if ((U->CR1 & USART_CR1_TCIE) && (isr & USART_ISR_TC)) {
        U->CR1 &= ~USART_CR1_TCIE;
        link_uart_on_tx_done();
    }
}
