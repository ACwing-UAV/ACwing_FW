/**
 * @file  dshot.c
 * @brief DShot frames (see dshot.h).
 */
#include "dshot.h"

int dshot_timing(uint32_t timer_hz, uint32_t rate_kbit, dshot_timing_t *t)
{
    t->period = t->t0h = t->t1h = 0u;
    if (rate_kbit != 150u && rate_kbit != 300u && rate_kbit != 600u) return -1;
    const uint32_t bit_hz = rate_kbit * 1000u;
    const uint32_t period = (timer_hz + bit_hz / 2u) / bit_hz;
    if (period < 8u || period > 0xFFFFu) return -1;
    const uint64_t real = (uint64_t)period * bit_hz;
    const uint64_t err = real > timer_hz ? real - timer_hz : timer_hz - real;
    if (err * 100u > timer_hz) return -1;
    t->period = period;
    t->t0h = (period * 3u + 4u) / 8u;
    t->t1h = (period * 3u + 2u) / 4u;
    return 0;
}

uint16_t dshot_frame(uint16_t value, uint8_t telemetry)
{
    if (value > DSHOT_THROTTLE_MAX) value = DSHOT_STOP;
    const uint16_t v = (uint16_t)((value << 1) | (telemetry ? 1u : 0u));
    const uint16_t sum = (uint16_t)((v ^ (v >> 4) ^ (v >> 8)) & 0xFu);
    return (uint16_t)((v << 4) | sum);
}

uint16_t dshot_throttle(float duty)
{
    if (!(duty > 0.0f)) return DSHOT_STOP;                        /* NaN too */
    if (duty >= 1.0f)   return DSHOT_THROTTLE_MAX;
    return (uint16_t)((float)DSHOT_THROTTLE_MIN + duty * (float)(DSHOT_THROTTLE_MAX - DSHOT_THROTTLE_MIN) + 0.5f);
}

uint8_t dshot_cmd_allowed(uint8_t cmd)
{
    switch (cmd) {
    case DSHOT_CMD_BEEP1: case DSHOT_CMD_BEEP2: case DSHOT_CMD_BEEP3: case DSHOT_CMD_BEEP4: case DSHOT_CMD_BEEP5:
    case DSHOT_CMD_SPIN_DIR_1: case DSHOT_CMD_SPIN_DIR_2: case DSHOT_CMD_3D_OFF: case DSHOT_CMD_SAVE_SETTINGS:
    case DSHOT_CMD_SPIN_NORMAL: case DSHOT_CMD_SPIN_REVERSED:
        return 1u;
    default:
        return 0u;
    }
}

void dshot_burst(uint32_t out[DSHOT_BURST_WORDS], const uint16_t frame[DSHOT_CHANNELS], const dshot_timing_t *t)
{
    for (unsigned ch = 0; ch < DSHOT_CHANNELS; ++ch) {
        for (unsigned b = 0; b < DSHOT_BITS; ++b)
            out[b * DSHOT_CHANNELS + ch] = (frame[ch] & (0x8000u >> b)) ? t->t1h : t->t0h;
        for (unsigned s = DSHOT_BITS; s < DSHOT_SLOTS; ++s) out[s * DSHOT_CHANNELS + ch] = 0u;
    }
}

void dshot_burst_stop(uint32_t out[DSHOT_BURST_WORDS], const dshot_timing_t *t)
{
    static const uint16_t stop[DSHOT_CHANNELS] = { 0u, 0u, 0u, 0u };   /* value 0, checksum 0 */
    dshot_burst(out, stop, t);
}
