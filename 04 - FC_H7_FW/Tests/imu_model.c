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

imu_model_t g_m, g_m2;

typedef struct {
    imu_model_t *m;
    float    acc_lsb_2g;                     /* g per LSB with the full-scale code 0 */
    uint8_t  reg[128];
    uint8_t  fifo[FIFO_WORDS][7];
    uint32_t head, n, rnd;
    double   next_us, boot_us;
    uint8_t  int1, last[2][7];
} dev_t;
static dev_t s_dev[2] = { { .m = &g_m, .acc_lsb_2g = 0.000061f, .rnd = 1u }, { .m = &g_m2, .acc_lsb_2g = 0.000122f, .rnd = 7u } };

static void power_on(dev_t *d)
{
    memset(d->reg, 0, sizeof d->reg);
    d->reg[LSM6DSV16X_WHO_AM_I] = LSM6DSV16X_ID;
    d->reg[LSM6DSV16X_CTRL3] = 0x44u;
    d->head = d->n = 0u;
    d->int1 = 0u;
    d->next_us = g_m.us;
    d->boot_us = g_m.us + 10000.0;           /* no access before the end of the boot */
}
uint8_t imu_model_ctrl8(void) { return s_dev[0].reg[LSM6DSV16X_CTRL8]; }
void imu_model_power_on(void)  { power_on(&s_dev[0]); }
void imu_model2_power_on(void) { power_on(&s_dev[1]); }

uint8_t imu_model_reg(uint8_t reg)  { return s_dev[0].reg[reg]; }
uint8_t imu_model2_reg(uint8_t reg) { return s_dev[1].reg[reg]; }

static int dither(dev_t *d)
{
    if (!d->m->noise) return 0;
    d->rnd = d->rnd * 1103515245u + 12345u;
    return (int)((d->rnd >> 16) % 3u) - 1;
}

static void put(dev_t *d, uint8_t tag, const float v[3], float lsb)
{
    if (d->n == FIFO_WORDS) { d->head = (d->head + 1u) % FIFO_WORDS; d->n--; }
    uint8_t *w = d->fifo[(d->head + d->n++) % FIFO_WORDS];
    uint8_t *const last = d->last[tag == LSM6DSV16X_XL_NC_TAG];
    if (d->m->stuck && last[0]) { memcpy(w, last, 7u); return; }
    w[0] = (uint8_t)(tag << 3);
    for (unsigned i = 0; i < 3u; ++i) {
        const long x = lrintf(v[i] / lsb) + dither(d);
        const int16_t r = (int16_t)(x > 32767 ? 32767 : x < -32768 ? -32768 : x);
        w[1u + 2u * i] = (uint8_t)((uint16_t)r & 0xFFu);
        w[2u + 2u * i] = (uint8_t)((uint16_t)r >> 8);
    }
    memcpy(last, w, 7u);
}

static void int1(dev_t *d)
{
    const uint8_t hi = (uint8_t)((d->reg[LSM6DSV16X_INT1_CTRL] & 0x08u) != 0u && d->n >= d->reg[LSM6DSV16X_FIFO_CTRL1] && d->n > 0u);
    if (hi && !d->int1 && !d->m->no_int1) { d->m->edges++; d->m->edge_us = g_m.us; }
    d->int1 = hi;
}

static void sample(dev_t *d)
{
    if (d->m->fault == M_SILENT || (d->reg[LSM6DSV16X_FIFO_CTRL4] & 7u) != 6u) return;      /* stream mode */
    const uint8_t batch = d->reg[LSM6DSV16X_FIFO_CTRL3];
    const float acc_lsb = d->acc_lsb_2g * (float)(1u << (d->reg[LSM6DSV16X_CTRL8] & 3u));
    if ((d->reg[LSM6DSV16X_CTRL2] & 0x0Fu) && (batch >> 4))    put(d, LSM6DSV16X_GY_NC_TAG, d->m->gyro_dps, 0.140f);
    if ((d->reg[LSM6DSV16X_CTRL1] & 0x0Fu) && (batch & 0x0Fu)) put(d, LSM6DSV16X_XL_NC_TAG, d->m->acc_g, acc_lsb);
    int1(d);
}

void imu_model_run(double us)
{
    const double end = g_m.us + us;
    for (;;) {
        dev_t *const d = &s_dev[g_m2.on && s_dev[1].next_us < s_dev[0].next_us];
        if (d->next_us > end) break;
        if (d->next_us > g_m.us) g_m.us = d->next_us;
        sample(d);
        d->next_us += 1e6 / d->m->odr_hz;
    }
    g_m.us = end;
}

static uint8_t read_byte(dev_t *d, uint8_t reg, uint32_t i)
{
    if (reg < LSM6DSV16X_FIFO_DATA_OUT_TAG) {
        const uint8_t a = (uint8_t)(reg + i);
        if (a == LSM6DSV16X_FIFO_STATUS1) return (uint8_t)(d->n & 0xFFu);
        if (a == LSM6DSV16X_FIFO_STATUS2) return (uint8_t)(d->n >> 8);
        const uint16_t t = (uint16_t)(int16_t)((d->m->temp_c - 25.0f) * 256.0f);
        if (a == LSM6DSV16X_OUT_TEMP_L) return (uint8_t)(t & 0xFFu);
        if (a == LSM6DSV16X_OUT_TEMP_H) return (uint8_t)(t >> 8);
        return d->reg[a & 0x7Fu];
    }
    if (d->n == 0u) return 0u;
    const uint8_t b = d->fifo[d->head][i % 7u];
    if (i % 7u == 6u) { d->head = (d->head + 1u) % FIFO_WORDS; d->n--; int1(d); }
    return b;
}

static void write_byte(dev_t *d, uint8_t reg, uint8_t v)
{
    if (reg == LSM6DSV16X_FUNC_CFG_ACCESS && (v & 0x04u)) { power_on(d); return; }     /* SW_POR */
    if (reg == LSM6DSV16X_WHO_AM_I || reg == 0u) { d->m->bad_bytes++; return; }
    d->reg[reg] = v;
    int1(d);
}

static int32_t xfer(dev_t *d, uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len)
{
    imu_model_t *const m = d->m;
    imu_model_run(2.0 + US_PER_BYTE * (len + 1u));
    m->transactions++;
    if (m->fault == M_BUS_ERROR || (m->fail_every && m->transactions % m->fail_every == 0u)) return -1;
    if (((cmd & 0x80u) != 0u) != (rd != 0) || (rd != 0) == (wr != 0)) m->bad_bytes++;
    const uint8_t deaf = (uint8_t)(m->fault == M_UNPLUGGED || g_m.us < d->boot_us);
    for (uint32_t i = 0; i < len; ++i) {
        if (rd) rd[i] = deaf ? 0xFFu : read_byte(d, cmd & 0x7Fu, i);
        else if (!deaf) write_byte(d, (uint8_t)((cmd & 0x7Fu) + i), wr[i]);
    }
    if (rd && m->fault == M_WRONG_ID && (cmd & 0x7Fu) == LSM6DSV16X_WHO_AM_I) rd[0] = 0x6Cu;
    return 0;
}
int32_t imu_model_xfer(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len)  { return xfer(&s_dev[0], cmd, wr, rd, len); }
int32_t imu_model2_xfer(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len) { return xfer(&s_dev[1], cmd, wr, rd, len); }
