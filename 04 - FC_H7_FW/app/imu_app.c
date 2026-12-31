/**
 * @file  imu_app.c
 * @brief The flight loop on the IMU of this board (see imu_app.h).
 */
#include "imu_app.h"
#include "app_config.h"
#include "est_config.h"
#include "sens_app.h"
#include <string.h>

#define FAST            (IMU_ODR == 1920)
#define GYRO_PER_STEP   (IMU_ODR / APP_STEP_HZ)
#define WATERMARK       (4u * GYRO_PER_STEP)          /* FIFO words: an interrupt every 2 steps */
#define SERVICE_MS      4u                           /* flight core */
#define FIFO_BURSTS     12u                          /* more than the 512 words of the FIFO */
#define EDGE_WAIT_MS    10u
#define SAMPLES_WAIT_MS 20u                          /* first samples after the configuration */

_Static_assert(APP_STEP_HZ / APP_STEPS_PER_ACC == FLOOP_ACC_HZ, "accelerometer window rate of the flight loop");
_Static_assert(APP_XL_LPF2_BW == LSM6DSV16X_XL_STRONG && APP_GY_LPF1_BW == LSM6DSV16X_GY_LIGHT, "other filters: choose the ones for 1920 Hz again (imu_app.h)");
_Static_assert(IMU_FIFO_MAX_WORDS * IMU_FIFO_WORD_BYTES == IMU_SPI_MAX, "the burst of the driver fits one transaction");

static imu_app_board_t s_b;
static imu_t           s_imu, s_imu2;
static imu_spi_t       s_spi, s_spi2;
static uint8_t         s_id, s_up2;

#define CONFIG(part_32g) { \
    .odr = FAST ? IMU_ODR_1920HZ : IMU_ODR_960HZ, .watermark_words = WATERMARK, \
    .gy_lpf1_bw = APP_GY_LPF1_BW, .xl_lpf2_enable = APP_XL_LPF2_ENABLE, .xl_lpf2_bw = IMU_XL_LPF2_BW, \
    .xl_32g = (part_32g) }
static const imu_config_t s_cfg = CONFIG(0), s_cfg2 = CONFIG(1);

uint8_t imu_app_id(void) { return s_id; }
void imu_app_filters(uint8_t *gy_lpf1, uint8_t *xl_lpf2) { *gy_lpf1 = s_cfg.gy_lpf1_bw; *xl_lpf2 = s_cfg.xl_lpf2_bw; }

void imu_app_init(const imu_app_board_t *b)
{
    s_b = *b;
    memset(&s_imu, 0, sizeof s_imu);
    memset(&s_imu2, 0, sizeof s_imu2);
    s_spi.xfer = b->xfer;
    s_spi2.xfer = b->xfer2;
    s_id = s_up2 = 0u;
}

/* the sensor listens to I2C too, on the same pins: off, so that no SPI traffic can look like a start condition */
static int32_t configure(imu_t *imu, imu_spi_t *spi, const imu_config_t *cfg, void (*delay_ms)(uint32_t))
{
    sensor_bus_t bus;
    imu_spi_make_bus(&bus, spi, delay_ms);
    const int32_t st = imu_init(imu, &bus, cfg);
    if (st != IMU_OK) return st;
    return lsm6dsv16x_ui_i2c_i3c_mode_set(&imu->ctx, LSM6DSV16X_I2C_I3C_DISABLE) == 0 ? IMU_OK : IMU_ERR_BUS;
}

static int32_t empty_fifo(void)
{
    static uint8_t raw[IMU_SPI_MAX];
    uint16_t words = 0u;
    if (imu_fifo_level(&s_imu, &words) != IMU_OK) return -1;
    for (uint32_t i = 0; i < FIFO_BURSTS && words >= WATERMARK; ++i) {
        if (imu_fifo_read_burst(&s_imu, raw, words) != IMU_OK || imu_fifo_level(&s_imu, &words) != IMU_OK) return -1;
    }
    return 0;
}

/* The loop measures the sample rate from the interrupt edges and the samples between them. So it must not find an old edge
 * and the samples of this wait: the first measurement would be 1 % wrong, and it settles slowly. */
static uint8_t samples_flow(void)
{
    uint32_t edge;
    uint16_t words = 0u;
    s_b.delay_ms(SAMPLES_WAIT_MS);
    if (imu_fifo_level(&s_imu, &words) != IMU_OK || words == 0u) return 0u;
    if (empty_fifo() != 0) return 0u;
    (void)s_b.wait_samples(0u, &edge);               /* the old interrupt */
    (void)s_b.wait_samples(EDGE_WAIT_MS, &edge);     /* a new one; none if INT1 is not wired */
    return (uint8_t)(empty_fifo() == 0);
}

imu_link_t imu_app_start(void)
{
    s_b.bus_reset();
    const int32_t st = configure(&s_imu, &s_spi, &s_cfg, s_b.delay_ms);
    if (imu_spi_read(&s_spi, LSM6DSV16X_WHO_AM_I, &s_id, 1u) != 0) s_id = 0u;
    if (st == IMU_ERR_ID || s_id != LSM6DSV16X_ID) return IMU_LINK_ABSENT;
    if (st != IMU_OK) return IMU_LINK_ERROR;
    return samples_flow() ? IMU_LINK_OK : IMU_LINK_SILENT;
}

static imu_link_t link_of(int32_t st)
{
    return st == IMU_OK ? IMU_LINK_OK : st == IMU_ERR_ID ? IMU_LINK_ABSENT : IMU_LINK_ERROR;
}

imu_link_t imu_app_start_spare(void)
{
    if (!s_b.xfer2) return IMU_LINK_ABSENT;
    s_b.bus_reset2();
    const imu_link_t l = link_of(configure(&s_imu2, &s_spi2, &s_cfg2, s_b.delay_ms));
    s_up2 = (uint8_t)(l == IMU_LINK_OK);
    return l;
}

/* ---- bindings of the flight loop ---- */
/* its delays feed the watchdog only while the loop allows it: a sensor lost for too long ends in a reset */
static void delay_loop(uint32_t ms)
{
    floop_wdg_feed();
    s_b.delay_ms(ms);
    floop_wdg_feed();
}

static int32_t imu_restart(void)
{
    s_b.bus_reset();
    return configure(&s_imu, &s_spi, &s_cfg, delay_loop);
}

static int32_t spare_restart(void)
{
    s_b.bus_reset2();
    return configure(&s_imu2, &s_spi2, &s_cfg2, delay_loop);
}

static int32_t fifo_read(uint8_t *raw, uint16_t len)  { return imu_spi_read(&s_spi, IMU_FIFO_REG, raw, len); }
static int32_t fifo_read2(uint8_t *raw, uint16_t len) { return imu_spi_read(&s_spi2, IMU_FIFO_REG, raw, len); }

void imu_app_loop_init(uint8_t no_mag)
{
    const floop_board_t board = {
        .now_ms = s_b.now_ms, .cycles = s_b.cycles, .idle_cycles = s_b.idle_cycles,
        .wait_samples = s_b.wait_samples, .fifo_read = fifo_read,
        .imu_restart = imu_restart, .wdg_feed = s_b.wdg_feed, .on_state = s_b.on_state, .on_init = s_b.on_init,
        .more_events = s_b.more_events, .raw = s_b.raw
    };
    static floop_spare_t spare;
    spare = (floop_spare_t){ .imu = &s_imu2, .imu_map = s_b.imu2_map, .up = s_up2, .wait_samples = s_b.wait_samples2,
                             .fifo_read = fifo_read2, .imu_restart = spare_restart };
    est_config_t ec;
    app_est_config(&ec);
    ec.gyro_per_step = GYRO_PER_STEP;
    ec.no_mag = no_mag;
    memcpy(ec.mag_map, s_b.mag_map, sizeof ec.mag_map);
    ec.mag_latency_s = SENS_MAG_LATENCY_S;
    ec.mag_latency_std_s = APP_COMPARE_ORIGINAL ? 0.0f : SENS_MAG_LATENCY_STD_S;       /* the original filter does not have it */
    const floop_cfg_t cfg = {
        .imu = &s_imu, .imu_map = s_b.imu_map, .spare = s_b.xfer2 ? &spare : NULL, .est = &ec, .step_hz = APP_STEP_HZ, .watermark_words = WATERMARK,
        .cycles_hz = s_b.cycles_hz, .service_ms = SERVICE_MS, .trace = APP_TLM_REPLAY
    };
    floop_init(&board, &cfg);
}
