/**
 * @file  sdmmc.c
 * @brief See sdmmc.h. Registers of RM0433, chapter 58.
 */
#include "sdmmc.h"
#include "pins.h"
#include "stm32h7xx.h"
#include <string.h>

#define BLOCK       512u
#define BLOCK_LOG2  9u
#define DIV_START   125u                    /* kernel clock PLL1 Q, 100 MHz, divided by 2 x DIV */
#define DIV_FULL    4u
#define CK_FULL_HZ  12500000u
#define CMD_US      2000u                   /* the longest answer at 400 kHz: 0.5 ms */
#define DATA_MS     150u                    /* the card has 100 ms to find a block */
#define HALF_FIFO   8u                      /* words */

#define DATA_ERRORS (SDMMC_STA_DCRCFAIL | SDMMC_STA_DTIMEOUT | SDMMC_STA_TXUNDERR | SDMMC_STA_RXOVERR)
#define CLEAR_ALL   0x1FE00FFFu

static void clock_div(uint32_t div) { SDMMC1->CLKCR = (div << SDMMC_CLKCR_CLKDIV_Pos) | SDMMC_CLKCR_HWFC_EN; }

void sdmmc_start(void)
{
    static const uint8_t pin[] = { PIN_SD_CK_MCU, PIN_SD_CMD, PIN_SD_D0 };
    RCC->D1CCIPR &= ~RCC_D1CCIPR_SDMMCSEL;
    const uint32_t m = __get_PRIMASK();
    __disable_irq();
    RCC->AHB3ENR |= RCC_AHB3ENR_SDMMC1EN;
    (void)RCC->AHB3ENR;
    RCC->AHB3RSTR |= RCC_AHB3RSTR_SDMMC1RST;
    RCC->AHB3RSTR &= ~RCC_AHB3RSTR_SDMMC1RST;
    (void)RCC->AHB3RSTR;
    __set_PRIMASK(m);
    pin_pull(PIN_SD_CMD, PIN_PULL_UP);      /* the board has 47 kOhm, a breakout may have none */
    pin_pull(PIN_SD_D0, PIN_PULL_UP);
    for (unsigned i = 0; i < sizeof pin; ++i) pin_to_peripheral(pin[i]);
    clock_div(DIV_START);
    SDMMC1->POWER = SDMMC_POWER_PWRCTRL;
}

void sdmmc_full_speed(void) { clock_div(DIV_FULL); }

/* ------------------------------------------------------------ commands */
static uint32_t wait_sta(uint32_t flags, uint32_t us)
{
    const uint32_t t0 = DWT->CYCCNT, n = us * (SystemCoreClock / 1000000u);
    for (;;) {
        /* the time first: if a task above takes the CPU after it, the flags are read once more */
        const uint8_t late = (uint8_t)(DWT->CYCCNT - t0 > n);
        const uint32_t s = SDMMC1->STA;
        if ((s & flags) || late) return s;
    }
}

static int32_t command(uint8_t cmd, uint32_t arg, uint32_t kind, uint32_t extra)
{
    SDMMC1->ICR = CLEAR_ALL;
    SDMMC1->ARG = arg;
    SDMMC1->CMD = cmd | (kind << SDMMC_CMD_WAITRESP_Pos) | extra | SDMMC_CMD_CPSMEN;
    const uint32_t done = kind ? SDMMC_STA_CMDREND : SDMMC_STA_CMDSENT;
    const uint32_t s = wait_sta(done | SDMMC_STA_CTIMEOUT | SDMMC_STA_CCRCFAIL, CMD_US);
    return (s & done) && !(s & (SDMMC_STA_CTIMEOUT | SDMMC_STA_CCRCFAIL)) ? 0 : -1;
}

int32_t sdmmc_cmd(uint8_t cmd, uint32_t arg, uint32_t kind, uint32_t r[4])
{
    if (command(cmd, arg, kind, 0u) != 0) return -1;
    if (kind == 1u && cmd != SDMMC1->RESPCMD) return -1;
    r[0] = SDMMC1->RESP1; r[1] = SDMMC1->RESP2; r[2] = SDMMC1->RESP3; r[3] = SDMMC1->RESP4;
    return 0;
}

/* ------------------------------------------------------------ one block */
static int32_t data_command(uint8_t cmd, uint32_t arg, uint32_t direction)
{
    SDMMC1->DTIMER = CK_FULL_HZ / 1000u * DATA_MS;
    SDMMC1->DLEN = BLOCK;
    SDMMC1->DCTRL = (BLOCK_LOG2 << SDMMC_DCTRL_DBLOCKSIZE_Pos) | direction;      /* starts with the command, CMDTRANS */
    return command(cmd, arg, 1u, SDMMC_CMD_CMDTRANS);       /* refused by the card: no data follow, and the time runs out */
}

/* no FIFO flag for 150 ms, or an error: the caller starts the card again, and with it the peripheral */
static int32_t fifo_ready(uint32_t flag)
{
    const uint32_t s = wait_sta(flag | DATA_ERRORS, DATA_MS * 1000u);
    return (s & flag) && !(s & DATA_ERRORS) ? 0 : -1;
}

static int32_t finish(void)
{
    const uint32_t s = wait_sta(SDMMC_STA_DATAEND | DATA_ERRORS, DATA_MS * 1000u);
    SDMMC1->CMD = 0u;                                                           /* CMDTRANS off before the next command */
    return (s & SDMMC_STA_DATAEND) && !(s & DATA_ERRORS) ? 0 : -1;
}

int32_t sdmmc_read(uint32_t arg, uint8_t *d)
{
    if (data_command(17u, arg, SDMMC_DCTRL_DTDIR) != 0) return -1;
    for (uint32_t i = 0; i < BLOCK; i += 4u * HALF_FIFO) {
        if (fifo_ready(SDMMC_STA_RXFIFOHF) != 0) return -1;
        for (uint32_t k = 0; k < HALF_FIFO; ++k) {
            const uint32_t w = SDMMC1->FIFO;
            memcpy(&d[i + 4u * k], &w, 4u);
        }
    }
    return finish();
}

int32_t sdmmc_write(uint32_t arg, const uint8_t *d)
{
    if (data_command(24u, arg, 0u) != 0) return -1;
    for (uint32_t i = 0; i < BLOCK; i += 4u * HALF_FIFO) {
        if (fifo_ready(SDMMC_STA_TXFIFOHE) != 0) return -1;
        for (uint32_t k = 0; k < HALF_FIFO; ++k) {
            uint32_t w;
            memcpy(&w, &d[i + 4u * k], 4u);
            SDMMC1->FIFO = w;
        }
    }
    return finish();
}
