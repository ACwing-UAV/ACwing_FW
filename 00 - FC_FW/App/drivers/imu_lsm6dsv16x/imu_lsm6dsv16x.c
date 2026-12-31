/**
 * @file  imu_lsm6dsv16x.c
 * @brief See imu_lsm6dsv16x.h.
 */
#include "imu_lsm6dsv16x.h"
#include <string.h>

#define DEG2RAD_F           0.017453292519943295f

static void dly(imu_t *imu, uint32_t ms) { if (imu->bus.delay_ms) imu->bus.delay_ms(ms); }

int32_t imu_init(imu_t *imu, const sensor_bus_t *bus, const imu_config_t *cfg)
{
    if (!imu || !bus || !cfg || !bus->read || !bus->write) return IMU_ERR_ARG;
    memset(imu, 0, sizeof *imu);
    imu->bus          = *bus;
    imu->ctx.write_reg = bus->write;
    imu->ctx.read_reg  = bus->read;
    imu->ctx.mdelay    = bus->delay_ms;
    imu->ctx.handle    = bus->handle;
    imu->g_per_lsb     = cfg->xl_32g ? 0.976e-3f : 0.488e-3f;

    uint8_t id = 0;
    if (lsm6dsv16x_device_id_get(&imu->ctx, &id)) return IMU_ERR_BUS;
    if (id != LSM6DSV16X_ID)                      return IMU_ERR_ID;
    if (lsm6dsv16x_sw_por(&imu->ctx))             return IMU_ERR_BUS;
    dly(imu, 10);
    if (lsm6dsv16x_block_data_update_set(&imu->ctx, PROPERTY_ENABLE)) return IMU_ERR_BUS;

    /* 1) full scales and filters */
    int32_t ret = 0;
    ret |= lsm6dsv16x_gy_full_scale_set(&imu->ctx, LSM6DSV16X_4000dps);   /* IMU_GYRO_FS_DPS (ADR 0011) */
    ret |= lsm6dsv16x_xl_full_scale_set(&imu->ctx, LSM6DSV16X_16g);        /* code 3: 32 g on the LSM6DSV32X */
    ret |= lsm6dsv16x_filt_gy_lp1_set(&imu->ctx, PROPERTY_ENABLE);
    ret |= lsm6dsv16x_filt_gy_lp1_bandwidth_set(&imu->ctx,
                (lsm6dsv16x_filt_gy_lp1_bandwidth_t)cfg->gy_lpf1_bw);
    ret |= lsm6dsv16x_filt_xl_lp2_set(&imu->ctx, cfg->xl_lpf2_enable ? PROPERTY_ENABLE : PROPERTY_DISABLE);
    if (cfg->xl_lpf2_enable)
        ret |= lsm6dsv16x_filt_xl_lp2_bandwidth_set(&imu->ctx,
                    (lsm6dsv16x_filt_xl_lp2_bandwidth_t)cfg->xl_lpf2_bw);
    if (ret) return IMU_ERR_BUS;

    /* 2) FIFO in stream mode, gyro + acc */
    const int fast = (cfg->odr == IMU_ODR_1920HZ);
    ret |= lsm6dsv16x_fifo_watermark_set(&imu->ctx, cfg->watermark_words);
    ret |= lsm6dsv16x_fifo_xl_batch_set(&imu->ctx, fast ? LSM6DSV16X_XL_BATCHED_AT_1920Hz
                                                        : LSM6DSV16X_XL_BATCHED_AT_960Hz);
    ret |= lsm6dsv16x_fifo_gy_batch_set(&imu->ctx, fast ? LSM6DSV16X_GY_BATCHED_AT_1920Hz
                                                        : LSM6DSV16X_GY_BATCHED_AT_960Hz);
    ret |= lsm6dsv16x_fifo_mode_set(&imu->ctx, LSM6DSV16X_STREAM_MODE);
    if (ret) return IMU_ERR_BUS;

    /* 3) FIFO threshold on INT1 */
    lsm6dsv16x_pin_int_route_t pin = { 0 };
    pin.fifo_th = PROPERTY_ENABLE;
    if (lsm6dsv16x_pin_int1_route_set(&imu->ctx, &pin)) return IMU_ERR_BUS;

    /* 4) start: high-performance mode, same ODR */
    const lsm6dsv16x_data_rate_t odr = fast ? LSM6DSV16X_ODR_AT_1920Hz : LSM6DSV16X_ODR_AT_960Hz;
    ret |= lsm6dsv16x_xl_mode_set(&imu->ctx, LSM6DSV16X_XL_HIGH_PERFORMANCE_MD);
    ret |= lsm6dsv16x_gy_mode_set(&imu->ctx, LSM6DSV16X_GY_HIGH_PERFORMANCE_MD);
    ret |= lsm6dsv16x_xl_data_rate_set(&imu->ctx, odr);
    ret |= lsm6dsv16x_gy_data_rate_set(&imu->ctx, odr);
    if (ret) return IMU_ERR_BUS;

    imu->odr_nom_hz = fast ? 1920.0f : 960.0f;
    /* the real ODR of this part (its RC oscillator), from the factory trim: a failed read keeps the nominal one */
    imu->odr_fine = 0;
    if (lsm6dsv16x_odr_cal_reg_get(&imu->ctx, &imu->odr_fine)) imu->odr_fine = 0;
    imu->odr_hz = imu_odr_trimmed(imu->odr_nom_hz, imu->odr_fine);
    return IMU_OK;
}

int32_t imu_fifo_level(imu_t *imu, uint16_t *words)
{
    lsm6dsv16x_fifo_status_t s;
    if (lsm6dsv16x_fifo_status_get(&imu->ctx, &s)) return IMU_ERR_BUS;
    *words = s.fifo_level;
    return IMU_OK;
}

int32_t imu_temperature(imu_t *imu, float *degc)
{
    int16_t raw;
    if (lsm6dsv16x_temperature_raw_get(&imu->ctx, &raw)) return IMU_ERR_BUS;
    *degc = 25.0f + (float)raw / 256.0f;
    return IMU_OK;
}

int32_t imu_fifo_read_burst(imu_t *imu, uint8_t *raw, uint16_t words)
{
    if (words > IMU_FIFO_MAX_WORDS) words = IMU_FIFO_MAX_WORDS;
    return imu->bus.read(imu->bus.handle, IMU_FIFO_REG, raw,
                         (uint16_t)(words * IMU_FIFO_WORD_BYTES)) ? IMU_ERR_BUS : IMU_OK;
}

static int16_t le16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

size_t imu_fifo_parse(imu_t *imu, const uint8_t *raw, uint16_t words,
                      imu_event_t *ev, size_t cap, imu_parse_stats_t *st)
{
    /* 4000 dps -> 140 mdps/LSB (as lsm6dsv16x_from_fs*_) */
    const float kg = IMU_GYRO_MDPS_LSB * 1e-3f * DEG2RAD_F;
    const float ka = imu->g_per_lsb;
    size_t n = 0;

    for (uint16_t w = 0; w < words && n < cap; ++w) {
        const uint8_t *p   = &raw[w * IMU_FIFO_WORD_BYTES];
        const uint8_t  tag = (uint8_t)(p[0] >> 3);          /* TAG_SENSOR[4:0] = bit 7..3 */
        const uint8_t *d   = &p[1];
        if (st) st->words++;

        switch (tag) {
        case LSM6DSV16X_GY_NC_TAG:
            ev[n].type = IMU_EV_GYRO;
            for (int i = 0; i < 3; ++i) ev[n].v[i] = (float)le16(&d[2*i]) * kg;
            n++; if (st) st->gyro++;
            break;
        case LSM6DSV16X_XL_NC_TAG:
            ev[n].type = IMU_EV_ACC;
            for (int i = 0; i < 3; ++i) ev[n].v[i] = (float)le16(&d[2*i]) * ka;
            n++; if (st) st->acc++;
            break;
        case LSM6DSV16X_FIFO_EMPTY:
            if (st) st->empty++;
            break;
        default:
            if (st) st->unknown++;
            break;
        }
    }
    return n;
}
