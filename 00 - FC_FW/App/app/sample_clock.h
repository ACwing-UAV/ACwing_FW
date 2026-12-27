/**
 * @file  sample_clock.h
 * @brief Sample period of the IMU measured against the MCU clock, and the jitter of its interrupt.
 *
 * The LSM6DSV16X runs on its own RC oscillator, a few % off the nominal ODR (916 Hz measured on the board instead of
 * 960): integrating the gyro with the nominal dt scales every rotation by that error. The period is the time between
 * two INT1 edges >= 2 s apart divided by the gyro samples read in between (counted from the FIFO tags), smoothed.
 * Until the first window the ODR of the factory trim is used (INTERNAL_FREQ_FINE, read by imu_init: 0.13 % per LSB),
 * so the first 2 s, the static calibration, are integrated with the right period too.
 *
 * A per-read measurement is not used: drain reads have no edge of their own and fell back to the nominal dt (filter
 * time 1.3 % behind real time).
 *
 * Times are counts of a free-running 32-bit counter (DWT CYCCNT): the 2 s window must stay below its wrap. Portable,
 * host-tested.
 */
#ifndef SAMPLE_CLOCK_H
#define SAMPLE_CLOCK_H

#include <stdint.h>

typedef struct {
    float    period_nom;     /**< s, 1 / ODR given at init                               */
    float    period;         /**< s, in use                                              */
    float    odr_hz;         /**< last measured ODR (the given one until then)           */
    float    jitter_us;      /**< mean deviation of the edge period, smoothed            */
    float    s_per_cyc;
    float    edge_samples;   /**< gyro samples between two edges                         */
    uint32_t window;         /**< cycles, 2 s                                            */
    uint32_t ref_cyc;        /**< first edge of the window                               */
    uint32_t n;              /**< gyro samples read since                                */
    uint32_t last_cyc;       /**< edge seen at the last read                             */
    uint32_t prev_edge;
    uint8_t  have_ref, measured;
} sample_clock_t;

/** cycles_hz: rate of the counter; edge_samples: gyro samples per interrupt (FIFO watermark / 2) */
void sclk_init(sample_clock_t *c, float odr_hz, uint32_t cycles_hz, uint32_t edge_samples);
/** the samples stopped (IMU configured again): the measurement starts again from the given ODR */
void sclk_restart(sample_clock_t *c);
/** the FIFO held old samples, now read: the next edge is the first one that counts. edge_cyc: the last one, too old */
void sclk_skip(sample_clock_t *c, uint32_t edge_cyc);
/** after every FIFO read: time of the last interrupt edge, gyro samples of the read. The period to integrate them with
 *  is c->period */
void sclk_read(sample_clock_t *c, uint32_t edge_cyc, uint32_t gyro);

#endif /* SAMPLE_CLOCK_H */
