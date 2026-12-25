/**
 * @file  imu_model.c
 * @brief See imu_model.h.
 */
#include "imu_model.h"
#include "lsm6dsv16x_reg.h"
#include <math.h>
#include <string.h>

#define FIFO_WORDS 511u                      /* the level has 9 bits */
#define US_PER_BYTE 1.28                    /* 6.25 MHz */

imu_model_t g_m;
static uint8_t  s_reg[128];
static uint8_t  s_fifo[FIFO_WORDS][7];
static uint32_t s_head, s_n;
static double   s_next_us, s_boot_us;
static uint8_t  s_int1;

void imu_model_power_on(void)
{
    memset(s_reg, 0, sizeof s_reg);
    s_reg[LSM6DSV16X_WHO_AM_I] = LSM6DSV16X_ID;
    s_reg[LSM6DSV16X_CTRL3] = 0x44u;
    s_head = s_n = 0u;
    s_int1 = 0u;
    s_next_us = g_m.us;
    s_boot_us = g_m.us + 10000.0;            /* no access before the end of the boot */
}

uint8_t imu_model_reg(uint8_t reg) { return s_reg[reg]; }

static void put(uint8_t tag, const float v[3], float lsb)
{
    if (s_n == FIFO_WORDS) { s_head = (s_head + 1u) % FIFO_WORDS; s_n--; }
    uint8_t *w = s_fifo[(s_head + s_n++) % FIFO_WORDS];
    w[0] = (uint8_t)(tag << 3);
    for (unsigned i = 0; i < 3u; ++i) {
        const int16_t r = (int16_t)lrintf(v[i] / lsb);
        w[1u + 2u * i] = (uint8_t)((uint16_t)r & 0xFFu);
        w[2u + 2u * i] = (uint8_t)((uint16_t)r >> 8);
    }
}

static void int1(void)
{
    const uint8_t hi = (uint8_t)((s_reg[LSM6DSV16X_INT1_CTRL] & 0x08u) != 0u && s_n >= s_reg[LSM6DSV16X_FIFO_CTRL1] && s_n > 0u);
    if (hi && !s_int1 && !g_m.no_int1) { g_m.edges++; g_m.edge_us = g_m.us; }
    s_int1 = hi;
}

static void sample(void)
{
    if (g_m.fault == M_SILENT || (s_reg[LSM6DSV16X_FIFO_CTRL4] & 7u) != 6u) return;      /* stream mode */
    const uint8_t batch = s_reg[LSM6DSV16X_FIFO_CTRL3];
    if ((s_reg[LSM6DSV16X_CTRL2] & 0x0Fu) && (batch >> 4))    put(LSM6DSV16X_GY_NC_TAG, g_m.gyro_dps, 0.140f);
    if ((s_reg[LSM6DSV16X_CTRL1] & 0x0Fu) && (batch & 0x0Fu)) put(LSM6DSV16X_XL_NC_TAG, g_m.acc_g, 0.000488f);
    int1();
}

void imu_model_run(double us)
{
    const double end = g_m.us + us;
    while (s_next_us <= end) {
        if (s_next_us > g_m.us) g_m.us = s_next_us;
        sample();
        s_next_us += 1e6 / g_m.odr_hz;
    }
    g_m.us = end;
}

static uint8_t read_byte(uint8_t reg, uint32_t i)
{
    if (reg < LSM6DSV16X_FIFO_DATA_OUT_TAG) {
        const uint8_t a = (uint8_t)(reg + i);
        if (a == LSM6DSV16X_FIFO_STATUS1) return (uint8_t)(s_n & 0xFFu);
        if (a == LSM6DSV16X_FIFO_STATUS2) return (uint8_t)(s_n >> 8);
        return s_reg[a & 0x7Fu];
    }
    if (s_n == 0u) return 0u;
    const uint8_t b = s_fifo[s_head][i % 7u];
    if (i % 7u == 6u) { s_head = (s_head + 1u) % FIFO_WORDS; s_n--; int1(); }
    return b;
}

static void write_byte(uint8_t reg, uint8_t v)
{
    if (reg == LSM6DSV16X_FUNC_CFG_ACCESS && (v & 0x04u)) { imu_model_power_on(); return; }     /* SW_POR */
    if (reg == LSM6DSV16X_WHO_AM_I || reg == 0u) { g_m.bad_bytes++; return; }
    s_reg[reg] = v;
    int1();
}

int32_t imu_model_xfer(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len)
{
    imu_model_run(2.0 + US_PER_BYTE * (len + 1u));
    g_m.transactions++;
    if (g_m.fault == M_BUS_ERROR || (g_m.fail_every && g_m.transactions % g_m.fail_every == 0u)) return -1;
    if (((cmd & 0x80u) != 0u) != (rd != 0) || (rd != 0) == (wr != 0)) g_m.bad_bytes++;
    const uint8_t deaf = (uint8_t)(g_m.fault == M_UNPLUGGED || g_m.us < s_boot_us);
    for (uint32_t i = 0; i < len; ++i) {
        if (rd) rd[i] = deaf ? 0xFFu : read_byte(cmd & 0x7Fu, i);
        else if (!deaf) write_byte((uint8_t)((cmd & 0x7Fu) + i), wr[i]);
    }
    if (rd && g_m.fault == M_WRONG_ID && (cmd & 0x7Fu) == LSM6DSV16X_WHO_AM_I) rd[0] = 0x6Cu;
    return 0;
}
