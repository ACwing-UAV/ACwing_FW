/**
 * @file  spi_imu.c
 * @brief SPI1 with DMA2 for IMU1 (see spi_imu.h). Registers of RM0433, chapters 50 (SPI), 15 (DMA) and 17 (DMAMUX).
 */
#include "spi_imu.h"
#include "clock.h"
#include "mem.h"
#include "pins.h"
#include "stm32h7xx.h"
#include <string.h>

#define FIFO_BYTES   16u                      /* of SPI1 */
#define DMA_WAIT_MS  3u                       /* the longest transfer takes 0.43 ms */
#define POLL_US      200u
#define REQ_SPI1_RX  37u                      /* DMAMUX1 request lines */
#define REQ_SPI1_TX  38u
#define RX           DMA2_Stream0             /* DMAMUX1 channels 8 and 9 */
#define TX           DMA2_Stream1
#define FLAGS_RX     0x03Du                   /* all flags of stream 0 and of stream 1 in LISR, LIFCR */
#define FLAGS_TX     0xF40u
#define SR_ERRORS    (SPI_SR_UDR | SPI_SR_OVR | SPI_SR_MODF | SPI_SR_TIFRE)

/* 8 bits, kernel clock (PLL1 Q, 100 MHz) / 16 = 6.25 MHz; the LSM6DSV16X accepts 10 MHz */
#define CFG1_BASE    ((3u << SPI_CFG1_MBR_Pos) | (7u << SPI_CFG1_DSIZE_Pos))
_Static_assert(CLOCK_APB_HZ == 100000000u, "PLL1 Q (clock.h) and the prescaler go together");

static MEM_DMA_D2 uint8_t s_tx[SPI_IMU_MAX + 1u];
static MEM_DMA_D2 uint8_t s_rx[SPI_IMU_MAX + 1u];
static spi_imu_wait_t s_w;
static volatile uint8_t s_dma_ok;

/* ------------------------------------------------------------ set-up */
static void spi_setup(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    (void)RCC->APB2ENR;
    RCC->APB2RSTR |= RCC_APB2RSTR_SPI1RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_SPI1RST;
    (void)RCC->APB2RSTR;
    SPI1->CR1 = SPI_CR1_SSI;                  /* chip select by software, inactive: no mode fault */
    SPI1->CFG1 = CFG1_BASE;
    /* mode 3; AFCNTR: the pins stay driven between the transactions, when the SPI is off */
    SPI1->CFG2 = SPI_CFG2_AFCNTR | SPI_CFG2_SSM | SPI_CFG2_CPOL | SPI_CFG2_CPHA | SPI_CFG2_MASTER;
}

static void stream_stop(DMA_Stream_TypeDef *s)
{
    s->CR &= ~DMA_SxCR_EN;
    for (uint32_t i = 0; i < 10000u && (s->CR & DMA_SxCR_EN); ++i) { }
}

static void dma_stop(void)
{
    stream_stop(TX);
    stream_stop(RX);
    DMA2->LIFCR = FLAGS_RX | FLAGS_TX;
}

static void dma_setup(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;
    dma_stop();
    DMAMUX1_Channel8->CCR = REQ_SPI1_RX;
    DMAMUX1_Channel9->CCR = REQ_SPI1_TX;
    RX->PAR = (uint32_t)&SPI1->RXDR;
    TX->PAR = (uint32_t)&SPI1->TXDR;
    RX->M0AR = (uint32_t)s_rx;
    TX->M0AR = (uint32_t)s_tx;
    RX->FCR = TX->FCR = 0u;                   /* direct mode, bytes */
    NVIC_SetPriority(DMA2_Stream0_IRQn, 6u);  /* below the interrupts that FreeRTOS may not see (5) */
    NVIC_EnableIRQ(DMA2_Stream0_IRQn);
}

static void pins_setup(void)
{
    pin_write(PIN_IMU1_CS, 1u);
    pin_pull(PIN_IMU1_MISO, PIN_PULL_UP);     /* nothing connected reads 0xFF, and not noise */
    pin_to_peripheral(PIN_IMU1_SCK);
    pin_to_peripheral(PIN_IMU1_MOSI);
    pin_to_peripheral(PIN_IMU1_MISO);
}

void spi_imu_reset(const spi_imu_wait_t *w)
{
    s_w = *w;
    NVIC_DisableIRQ(DMA2_Stream0_IRQn);
    spi_setup();
    dma_setup();
    pins_setup();
}

/* ------------------------------------------------------------ transfers of n bytes, s_tx -> s_rx */
static int32_t wait_end(void)
{
    const uint32_t t0 = DWT->CYCCNT, limit = SystemCoreClock / 1000000u * POLL_US;
    while (!(SPI1->SR & SPI_SR_EOT)) if (DWT->CYCCNT - t0 > limit) return -1;
    return (SPI1->SR & SR_ERRORS) ? -1 : 0;
}

static void spi_on(void) { SPI1->CR1 |= SPI_CR1_SPE; }
static void go(void)     { SPI1->CR1 |= SPI_CR1_CSTART; }

static int32_t polled(uint16_t n)
{
    spi_on();
    for (uint16_t i = 0; i < n; ++i) *(volatile uint8_t *)&SPI1->TXDR = s_tx[i];
    go();
    if (wait_end() != 0) return -1;
    for (uint16_t i = 0; i < n; ++i) s_rx[i] = *(volatile uint8_t *)&SPI1->RXDR;
    return 0;
}

/* order of the reference manual: reception first, SPI enabled last */
static int32_t by_dma(uint16_t n)
{
    s_dma_ok = 0u;
    s_w.start();
    DMA2->LIFCR = FLAGS_RX | FLAGS_TX;
    RX->NDTR = n;
    TX->NDTR = n;
    __DSB();                                  /* s_tx written before the DMA reads it */
    SPI1->CFG1 = CFG1_BASE | SPI_CFG1_RXDMAEN;
    RX->CR = DMA_SxCR_PL_1 | DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_EN;
    TX->CR = DMA_SxCR_PL_0 | DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_EN;
    SPI1->CFG1 = CFG1_BASE | SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN;
    spi_on();
    go();
    const uint8_t woken = s_w.wait(DMA_WAIT_MS);
    const int32_t st = (woken && s_dma_ok) ? wait_end() : -1;
    dma_stop();
    __DSB();
    return st;
}

/* off after every transaction: clears the FIFOs, and the start bit is never set right after an end of transfer (ES0392) */
static void finish(void)
{
    SPI1->IFCR = 0xFF8u;                      /* EOT .. TSERF, SUSP */
    SPI1->CR1 &= ~SPI_CR1_SPE;
    SPI1->CFG1 = CFG1_BASE;
}

int32_t spi_imu_xfer(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len)
{
    if (len == 0u || len > SPI_IMU_MAX) return -1;
    const uint16_t n = (uint16_t)(len + 1u);
    s_tx[0] = cmd;
    if (wr) memcpy(&s_tx[1], wr, len);
    else    memset(&s_tx[1], 0, len);
    SPI1->CR2 = n;
    pin_write(PIN_IMU1_CS, 0u);
    const int32_t st = (n <= FIFO_BYTES) ? polled(n) : by_dma(n);
    finish();
    pin_write(PIN_IMU1_CS, 1u);
    if (st == 0 && rd) memcpy(rd, &s_rx[1], len);
    return st;
}

void DMA2_Stream0_IRQHandler(void)
{
    const uint32_t f = DMA2->LISR & FLAGS_RX;
    DMA2->LIFCR = f;
    s_dma_ok = (uint8_t)((f & DMA_LISR_TCIF0) != 0u && (f & DMA_LISR_TEIF0) == 0u);
    s_w.done_isr();
}
