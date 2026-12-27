/**
 * @file  spi_imu2.c
 * @brief SPI4 by polling for the second IMU (see spi_imu2.h). Registers of RM0433, chapter 50.
 */
#include "spi_imu2.h"
#include "clock.h"
#include "pins.h"
#include "stm32h7xx.h"

#define FIFO_BYTES   8u                       /* of SPI4; 16 on SPI1 */
#define US_PER_BYTE  3u                       /* 1.28 us, and the interrupts in between */
#define POLL_US      100u
#define SR_ERRORS    (SPI_SR_UDR | SPI_SR_OVR | SPI_SR_MODF | SPI_SR_TIFRE)
/* 8 bits, kernel clock (APB2, 100 MHz: the reset value of SPI45SEL) / 16 = 6.25 MHz; the sensor accepts 10 MHz */
#define CFG1_BASE    ((3u << SPI_CFG1_MBR_Pos) | (7u << SPI_CFG1_DSIZE_Pos))
_Static_assert(CLOCK_APB_HZ == 100000000u, "APB2 and the prescaler go together");

void spi_imu2_reset(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SPI4EN;
    (void)RCC->APB2ENR;
    RCC->APB2RSTR |= RCC_APB2RSTR_SPI4RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_SPI4RST;
    (void)RCC->APB2RSTR;
    SPI4->CR1 = SPI_CR1_SSI;                  /* chip select by software, inactive: no mode fault */
    SPI4->CFG1 = CFG1_BASE;
    /* mode 3; AFCNTR: the pins stay driven between the transactions, when the SPI is off */
    SPI4->CFG2 = SPI_CFG2_AFCNTR | SPI_CFG2_SSM | SPI_CFG2_CPOL | SPI_CFG2_CPHA | SPI_CFG2_MASTER;
    pin_write(PIN_IMU2_CS, 1u);
    pin_pull(PIN_IMU2_MISO, PIN_PULL_UP);     /* nothing connected reads 0xFF, and not noise */
    pin_to_peripheral(PIN_IMU2_SCK);
    pin_to_peripheral(PIN_IMU2_MOSI);
    pin_to_peripheral(PIN_IMU2_MISO);
}

static uint8_t late(uint32_t t0, uint32_t limit) { return (uint8_t)(DWT->CYCCNT - t0 > limit); }

/* At most FIFO_BYTES are on the way: an interrupt in the middle stops the clock (nothing to send) and cannot lose a received
 * byte, however long it takes */
static int32_t exchange(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint32_t n)
{
    const uint32_t t0 = DWT->CYCCNT, limit = SystemCoreClock / 1000000u * (POLL_US + n * US_PER_BYTE);
    uint32_t out = 0u, in = 0u;
    while (in < n) {
        const uint32_t sr = SPI4->SR;
        if (out < n && out - in < FIFO_BYTES && (sr & SPI_SR_TXP)) {
            *(volatile uint8_t *)&SPI4->TXDR = out == 0u ? cmd : wr ? wr[out - 1u] : 0u;
            out++;
        }
        if (sr & SPI_SR_RXP) {
            const uint8_t b = *(volatile uint8_t *)&SPI4->RXDR;
            if (in && rd) rd[in - 1u] = b;
            in++;
        }
        if (late(t0, limit)) return -1;
    }
    while (!(SPI4->SR & SPI_SR_EOT)) if (late(t0, limit)) return -1;
    return (SPI4->SR & SR_ERRORS) ? -1 : 0;
}

int32_t spi_imu2_xfer(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len)
{
    if (len == 0u || len > SPI_IMU2_MAX) return -1;
    SPI4->CR2 = len + 1u;
    pin_write(PIN_IMU2_CS, 0u);
    SPI4->CR1 |= SPI_CR1_SPE;
    SPI4->CR1 |= SPI_CR1_CSTART;
    const int32_t st = exchange(cmd, wr, rd, len + 1u);
    /* off after every transaction: clears the FIFOs, and the start bit is never set right after an end of transfer (ES0392) */
    SPI4->IFCR = 0xFF8u;                      /* EOT .. TSERF, SUSP */
    SPI4->CR1 &= ~SPI_CR1_SPE;
    pin_write(PIN_IMU2_CS, 1u);
    return st;
}
