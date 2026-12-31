/**
 * @file  sd_card.c
 * @brief SD Physical Layer Simplified Specification, chapter 4 (see sd_card.h).
 */
#include "sd_card.h"

#define R1_ERRORS     0xFDF90008u           /* status bits that report an error of this command or of the last write */
#define R1_READY      (1u << 8)
#define R1_STATE(r)   (((r) >> 9) & 0xFu)
#define STATE_TRAN    4u
#define IF_COND       0x1AAu                /* 2.7..3.6 V and a pattern that the card repeats */
#define OCR_VOLTS     0x00300000u           /* 3.2..3.4 V */
#define OCR_HIGH_CAP  (1u << 30)
#define OCR_READY     (1u << 31)

static sd_hw_t  s_hw;
static uint8_t  s_ok, s_by_block;           /* SDHC and SDXC count blocks, older cards bytes */
static uint32_t s_rca, s_id, s_slowest, s_starts;

void sd_init(const sd_hw_t *hw) { s_hw = *hw; s_ok = 0u; s_id = 0u; s_slowest = 0u; }
uint32_t sd_id(void) { return s_id; }
uint32_t sd_starts(void) { return s_starts; }
uint32_t sd_slowest_ms(void) { return s_slowest; }

static int32_t cmd_r1(uint8_t cmd, uint32_t arg)
{
    uint32_t r[4];
    return s_hw.cmd(cmd, arg, SD_R_SHORT, r) != 0 || (r[0] & R1_ERRORS) ? -1 : 0;
}

/* ------------------------------------------------------------ start */
static int32_t power_up(void)
{
    uint32_t r[4];
    (void)s_hw.cmd(0u, 0u, SD_R_NONE, r);
    const uint8_t v2 = (uint8_t)(s_hw.cmd(8u, IF_COND, SD_R_SHORT, r) == 0 && (r[0] & 0xFFFu) == IF_COND);
    const uint32_t t0 = s_hw.now_ms();
    for (;;) {
        /* the status of CMD55 may still report CMD8, unknown to an old card */
        if (s_hw.cmd(55u, 0u, SD_R_SHORT, r) != 0) return -1;
        if (s_hw.cmd(41u, OCR_VOLTS | (v2 ? OCR_HIGH_CAP : 0u), SD_R_SHORT_NO_CRC, r) != 0) return -1;
        if (r[0] & OCR_READY) break;
        if (s_hw.now_ms() - t0 > SD_START_MS) return -1;
        s_hw.delay_ms(5u);
    }
    s_by_block = (uint8_t)((r[0] & OCR_HIGH_CAP) != 0u);
    return 0;
}

static int32_t select_card(void)
{
    uint32_t r[4];
    if (s_hw.cmd(2u, 0u, SD_R_LONG, r) != 0) return -1;
    s_id = r[0] ^ r[1] ^ r[2] ^ r[3];                   /* serial number, maker, name */
    if (s_hw.cmd(3u, 0u, SD_R_SHORT, r) != 0) return -1;
    s_rca = r[0] & 0xFFFF0000u;
    return cmd_r1(7u, s_rca) != 0 || cmd_r1(16u, SD_BLOCK) != 0 ? -1 : 0;
}

int32_t sd_open(void)
{
    s_ok = 0u;
    s_starts++;
    s_hw.start();
    if (power_up() != 0 || select_card() != 0) return -1;
    s_hw.full_speed();
    s_ok = 1u;
    return sd_present() ? 0 : -1;
}

/* ------------------------------------------------------------ blocks */
static uint32_t arg_of(uint32_t block) { return s_by_block ? block : block * SD_BLOCK; }
static int32_t  gone(void) { s_ok = 0u; return -1; }

/* 1 = ready for a command, 0 = writing, -1 = no answer or the last write failed */
static int32_t status(void)
{
    uint32_t r[4];
    if (s_hw.cmd(13u, s_rca, SD_R_SHORT, r) != 0 || (r[0] & R1_ERRORS)) return -1;
    return (r[0] & R1_READY) && R1_STATE(r[0]) == STATE_TRAN;
}

static int32_t wait_ready(void)
{
    const uint32_t t0 = s_hw.now_ms();
    for (;;) {
        const int32_t s = status();
        const uint32_t dt = s_hw.now_ms() - t0;
        if (dt > s_slowest) s_slowest = dt;
        if (s) return s > 0 ? 0 : -1;
        if (dt > SD_BUSY_MS) return -1;
        s_hw.delay_ms(1u);
    }
}

uint8_t sd_present(void)
{
    if (s_ok && wait_ready() != 0) s_ok = 0u;
    return s_ok;
}

int32_t sd_read(uint32_t block, uint8_t *d)
{
    if (!s_ok) return -1;
    return s_hw.read(arg_of(block), d) == 0 ? 0 : gone();
}

int32_t sd_write(uint32_t block, const uint8_t *d)
{
    if (!s_ok) return -1;
    return s_hw.write(arg_of(block), d) == 0 && wait_ready() == 0 ? 0 : gone();
}
