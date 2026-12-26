/**
 * @file  lps22df.c
 * @brief LPS22DF on a direct bus (see lps22df.h).
 */
#include "lps22df.h"

static int32_t wr(lps22df_t *b, uint8_t reg, uint8_t v) { return b->bus.write(b->bus.handle, reg, &v, 1u); }
static int32_t rd(lps22df_t *b, uint8_t reg, uint8_t *v) { return b->bus.read(b->bus.handle, reg, v, 1u); }

int32_t lps22df_init(lps22df_t *b, const sensor_bus_t *bus)
{
    uint8_t v = 0u;
    b->bus = *bus;
    if (rd(b, LPS22DF_REG_WHO_AM_I, &v) != 0 || v != LPS22DF_WHO_AM_I_VAL) return -1;
    if (wr(b, LPS22DF_REG_CTRL2, LPS22DF_CTRL2_RESET) != 0) return -1;
    if (b->bus.delay_ms) b->bus.delay_ms(5u);
    if (wr(b, LPS22DF_REG_CTRL3, LPS22DF_CTRL3_INC) != 0 || wr(b, LPS22DF_REG_CTRL2, LPS22DF_CTRL2_RUN) != 0 ||
        wr(b, LPS22DF_REG_CTRL1, LPS22DF_CTRL1_50HZ) != 0) return -1;
    return (rd(b, LPS22DF_REG_CTRL1, &v) == 0 && v == LPS22DF_CTRL1_50HZ) ? 0 : -1;
}

int32_t lps22df_poll(lps22df_t *b, float *pa, float *temp_c)
{
    uint8_t d[6];                                    /* STATUS and the outputs in one transaction: 0x27..0x2C */
    if (b->bus.read(b->bus.handle, LPS22DF_REG_STATUS, d, sizeof d) != 0) return -1;
    if (!(d[0] & 0x01u)) return 0;
    int32_t raw = (int32_t)(d[1] | ((uint32_t)d[2] << 8) | ((uint32_t)d[3] << 16));
    if (raw & 0x800000) raw -= 0x1000000;
    const float p = (float)raw * (100.0f / 4096.0f);
    if (!(p >= LPS22DF_PA_MIN && p <= LPS22DF_PA_MAX)) return -1;
    *pa = p;
    *temp_c = (float)(int16_t)(d[4] | (d[5] << 8)) * 0.01f;
    return 1;
}
