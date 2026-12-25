/**
 * @file  link_uart.c
 */
#include "link_uart.h"
#include "main.h"
#include "stm32wbxx_ll_bus.h"
#include "stm32wbxx_ll_dma.h"
#include "stm32wbxx_ll_dmamux.h"
#include "stm32wbxx_ll_gpio.h"
#include "stm32wbxx_ll_usart.h"

#define RX_CH    LL_DMA_CHANNEL_1
#define TX_CH    LL_DMA_CHANNEL_2
#define RX_SIZE  512u                   /* 2.5 ms at 2 Mbaud; read at every 00, at the half and at the end */
#define IRQ_PRIO 6u                     /* below the IPCC, still allowed to call the RTOS */

static uint8_t  s_rx[RX_SIZE];
static uint32_t s_pos;
volatile uint32_t g_uart_errors;

static void pin(uint32_t p, uint32_t pull)
{
    LL_GPIO_SetPinPull(GPIOA, p, pull);
    LL_GPIO_SetPinSpeed(GPIOA, p, LL_GPIO_SPEED_FREQ_HIGH);
    LL_GPIO_SetAFPin_8_15(GPIOA, p, LL_GPIO_AF_7);
    LL_GPIO_SetPinMode(GPIOA, p, LL_GPIO_MODE_ALTERNATE);
}

static void dma_init(uint32_t ch, uint32_t request, uint32_t dir_mode, uint32_t reg)
{
    LL_DMA_ConfigTransfer(DMA1, ch, dir_mode | LL_DMA_PERIPH_NOINCREMENT | LL_DMA_MEMORY_INCREMENT
                          | LL_DMA_PDATAALIGN_BYTE | LL_DMA_MDATAALIGN_BYTE | LL_DMA_PRIORITY_HIGH);
    LL_DMA_SetPeriphRequest(DMA1, ch, request);
    LL_DMA_SetPeriphAddress(DMA1, ch, reg);
    LL_DMA_EnableIT_TC(DMA1, ch);
}

static void irq(IRQn_Type n)
{
    HAL_NVIC_SetPriority(n, IRQ_PRIO, 0u);
    HAL_NVIC_EnableIRQ(n);
}

void link_uart_init(void)
{
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1 | LL_AHB1_GRP1_PERIPH_DMAMUX1);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_USART1);

    /* before the UART drives them: while the flight MCU starts, its pins float */
    pin(LL_GPIO_PIN_9,  LL_GPIO_PULL_UP);       /* high while the UART is off for a moment (link_uart_stop) */
    pin(LL_GPIO_PIN_10, LL_GPIO_PULL_UP);
    pin(LL_GPIO_PIN_11, LL_GPIO_PULL_DOWN);     /* CTS not connected = send */
    pin(LL_GPIO_PIN_12, LL_GPIO_PULL_NO);

    dma_init(RX_CH, LL_DMAMUX_REQ_USART1_RX, LL_DMA_DIRECTION_PERIPH_TO_MEMORY | LL_DMA_MODE_CIRCULAR,
             (uint32_t)&USART1->RDR);
    dma_init(TX_CH, LL_DMAMUX_REQ_USART1_TX, LL_DMA_DIRECTION_MEMORY_TO_PERIPH | LL_DMA_MODE_NORMAL,
             (uint32_t)&USART1->TDR);
    LL_DMA_SetMemoryAddress(DMA1, RX_CH, (uint32_t)s_rx);
    LL_DMA_SetDataLength(DMA1, RX_CH, RX_SIZE);
    LL_DMA_EnableIT_HT(DMA1, RX_CH);
    LL_DMA_EnableChannel(DMA1, RX_CH);

    LL_USART_SetTransferDirection(USART1, LL_USART_DIRECTION_TX_RX);
    LL_USART_ConfigCharacter(USART1, LL_USART_DATAWIDTH_8B, LL_USART_PARITY_NONE, LL_USART_STOPBITS_1);
    LL_USART_SetHWFlowCtrl(USART1, LL_USART_HWCONTROL_RTS_CTS);
    LL_USART_SetPrescaler(USART1, LL_USART_PRESCALER_DIV1);
    LL_USART_SetBaudRate(USART1, HAL_RCC_GetPCLK2Freq(), LL_USART_PRESCALER_DIV1, LL_USART_OVERSAMPLING_16, LINK_BAUD);
    LL_USART_ConfigNodeAddress(USART1, LL_USART_ADDRESS_DETECT_7B, 0x00u);      /* character match on 00: end of a frame */
    LL_USART_EnableDMAReq_RX(USART1);
    LL_USART_EnableDMAReq_TX(USART1);
    LL_USART_EnableIT_ERROR(USART1);
    LL_USART_Enable(USART1);
    LL_USART_ClearFlag_CM(USART1);
    LL_USART_EnableIT_CM(USART1);
    LL_USART_ClearFlag_IDLE(USART1);
    LL_USART_EnableIT_IDLE(USART1);             /* the character match can come before the DMA has stored that byte */

    irq(DMA1_Channel1_IRQn);
    irq(DMA1_Channel2_IRQn);
    irq(USART1_IRQn);
}

/* ------------------------------------------------------------ reception */
static void drain(void)
{
    const uint32_t end = (RX_SIZE - LL_DMA_GetDataLength(DMA1, RX_CH)) % RX_SIZE;
    if (end < s_pos) {
        link_uart_on_rx(&s_rx[s_pos], RX_SIZE - s_pos);
        s_pos = 0u;
    }
    if (end > s_pos) link_uart_on_rx(&s_rx[s_pos], end - s_pos);
    s_pos = end;
}

void USART1_IRQHandler(void)
{
    if (USART1->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {      /* an overrun stops the reception until cleared */
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        g_uart_errors++;
    }
    LL_USART_ClearFlag_CM(USART1);
    LL_USART_ClearFlag_IDLE(USART1);
    drain();
    if (LL_USART_IsEnabledIT_TC(USART1) && LL_USART_IsActiveFlag_TC(USART1)) {
        LL_USART_DisableIT_TC(USART1);
        link_uart_on_tx_done();
    }
}

void DMA1_Channel1_IRQHandler(void)
{
    LL_DMA_ClearFlag_HT1(DMA1);
    LL_DMA_ClearFlag_TC1(DMA1);
    drain();
}

/* ------------------------------------------------------------ transmission */
void link_uart_start(const uint8_t *data, uint16_t n)
{
    LL_DMA_DisableChannel(DMA1, TX_CH);
    LL_DMA_SetMemoryAddress(DMA1, TX_CH, (uint32_t)data);
    LL_DMA_SetDataLength(DMA1, TX_CH, n);
    __DMB();                                    /* the frame is in memory before the DMA reads it */
    LL_DMA_EnableChannel(DMA1, TX_CH);
}

void link_uart_stop(void)
{
    const uint32_t irq_off = __get_PRIMASK();
    __disable_irq();
    LL_DMA_DisableChannel(DMA1, TX_CH);
    LL_DMA_ClearFlag_TC2(DMA1);                 /* no end for a frame that was cut */
    LL_USART_DisableIT_TC(USART1);
    /* The UART holds one byte that CTS stopped: it can be the last 00, and it would complete the old frame. Only
     * switching the UART off discards it. A frame being received is lost: its CRC says so. */
    LL_USART_Disable(USART1);
    LL_USART_Enable(USART1);
    if (!irq_off) __enable_irq();
}

void DMA1_Channel2_IRQHandler(void)
{
    if (!LL_DMA_IsActiveFlag_TC2(DMA1)) return;
    LL_DMA_ClearFlag_TC2(DMA1);
    LL_USART_EnableIT_TC(USART1);               /* the DMA has ended, the last byte has not left yet */
}
