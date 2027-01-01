/**
 * @file  dshot_out.c
 * @brief Motor outputs over DShot (see dshot_out.h).
 */
#include "dshot_out.h"
#include <string.h>

int dso_init(dso_t *o, dso_mem_t *mem, uint8_t n, uint32_t timer_hz, uint32_t rate_kbit)
{
    memset(o, 0, sizeof *o);
    if (!mem || (n != 4u && n != 8u) || dshot_timing(timer_hz, rate_kbit, &o->t) != 0) return -1;
    memset(mem, 0, sizeof *mem);
    o->mem = mem;
    o->n = n;
    o->need_ms = DSO_ZEROS_MS;
    return 0;
}

/* ------------------------------------------------------------ frames */
void dso_lost(dso_t *o)
{
    o->zeros = 0u;
    o->esc_ready = 0u;
}

/* the time between two steps; a pause means that the ESCs may have timed out: they need their stops again */
static void step_time(dso_t *o, uint32_t now)
{
    if (o->stepped && (now - o->last_ms) > DSO_GAP_MS) {
        o->gaps++;
        dso_lost(o);
    }
    o->stepped = 1u;
    o->last_ms = now;
}

static void count_zeros(dso_t *o, uint8_t all_stop, uint32_t now)
{
    if (!all_stop) { o->zeros = 0u; o->need_ms = DSO_ZEROS_MS; return; }
    if (!o->zeros) { o->zeros = 1u; o->zero_ms = now; }
    if (o->last_ms - o->zero_ms >= DSO_START_MS) o->esc_ready = 1u;
}

static void emit(dso_t *o, const uint16_t frame[DSO_MOTORS_MAX])
{
    o->side ^= 1u;
    for (unsigned k = 0; k < o->n / DSHOT_CHANNELS; ++k) {
        dshot_burst(o->mem->w[k][o->side], &frame[k * DSHOT_CHANNELS], &o->t);
        o->fresh[k] = 1u;
    }
}

/* value[]: DShot values of the n motors; telem: request bit, one bit for each motor */
static void send(dso_t *o, const uint16_t value[DSO_MOTORS_MAX], uint8_t telem, uint32_t now)
{
    uint16_t frame[DSO_MOTORS_MAX] = { 0 };
    uint8_t all_stop = 1u;
    for (unsigned i = 0; i < o->n; ++i) {
        if (value[i] != DSHOT_STOP) all_stop = 0u;
        frame[i] = dshot_frame(value[i], (uint8_t)((telem >> i) & 1u));
    }
    o->ask = 0u;
    count_zeros(o, all_stop, now);
    emit(o, frame);
}

static void send_stop(dso_t *o, uint32_t now)
{
    static const uint16_t z[DSO_MOTORS_MAX] = { 0 };
    send(o, z, o->ask, now);
}

/* ------------------------------------------------------------ arming */
uint8_t dso_ready(const dso_t *o)
{
    return (uint8_t)(o->mem && o->esc_ready && o->zeros && (o->last_ms - o->zero_ms) >= o->need_ms);
}

uint8_t dso_arm(dso_t *o, uint8_t on)
{
    if (!on) { o->armed = o->cmd_left = 0u; return 1u; }
    if (!o->armed && !dso_ready(o)) return 0u;
    o->cmd_left = 0u;
    o->armed = 1u;
    return 1u;
}

/* ------------------------------------------------------------ steps */
void dso_throttle(dso_t *o, const float *duty, uint8_t kill, uint32_t now)
{
    if (!o->mem) return;
    step_time(o, now);
    if (kill) o->armed = 0u;
    if (!o->armed || !duty) { send_stop(o, now); return; }
    uint16_t v[DSO_MOTORS_MAX] = { 0 };
    for (unsigned i = 0; i < o->n; ++i) v[i] = dshot_throttle(duty[i]);
    send(o, v, o->ask, now);
}

void dso_test(dso_t *o, uint8_t motor, float duty, uint8_t kill, uint32_t now)
{
    if (!o->mem) return;
    step_time(o, now);
    if (kill) o->armed = 0u;
    if (kill || o->armed || !o->esc_ready || motor == 0u || motor > o->n) { send_stop(o, now); return; }
    o->cmd_left = 0u;
    uint16_t v[DSO_MOTORS_MAX] = { 0 };
    v[motor - 1u] = dshot_throttle(duty > DSO_TEST_MAX ? DSO_TEST_MAX : duty);
    send(o, v, o->ask, now);
}

static uint8_t is_tone(uint8_t cmd) { return (uint8_t)(cmd >= DSHOT_CMD_BEEP1 && cmd <= DSHOT_CMD_BEEP5); }

void dso_idle(dso_t *o, uint32_t now)
{
    if (!o->mem) return;
    step_time(o, now);
    if (o->armed || !o->cmd_left || !o->esc_ready) { o->cmd_left = 0u; send_stop(o, now); return; }
    o->cmd_left--;
    uint16_t v[DSO_MOTORS_MAX] = { 0 };
    uint8_t bits = 0u;                                 /* commands carry the telemetry bit */
    for (unsigned i = 0; i < o->n; ++i) if (o->cmd_motor == 0u || o->cmd_motor == i + 1u) { v[i] = o->cmd; bits |= (uint8_t)(1u << i); }
    send(o, v, is_tone(o->cmd) ? 0u : bits, now);
    if (!is_tone(o->cmd)) return;
    o->need_ms = DSO_TONE_MS;
    if (!o->cmd_left && (o->cmd == DSHOT_CMD_BEEP3 || o->cmd == DSHOT_CMD_BEEP4)) dso_lost(o);
}

uint8_t dso_command(dso_t *o, uint8_t motor, dshot_cmd_t cmd)
{
    if (!o->mem || o->armed || !o->esc_ready || o->cmd_left || motor > o->n) return 0u;
    if (!dshot_cmd_allowed((uint8_t)cmd) || (is_tone((uint8_t)cmd) && !dso_ready(o))) return 0u;
    o->cmd = (uint8_t)cmd;
    o->cmd_motor = motor;
    o->cmd_left = DSO_CMD_REPEAT;
    return 1u;
}

uint8_t dso_request(dso_t *o, uint8_t mask)
{
    if (!o->mem || o->cmd_left) return 0u;
    o->ask = mask;
    return 1u;
}

const uint32_t *dso_take(dso_t *o, uint8_t timer)
{
    if (timer >= DSO_TIMERS || !o->fresh[timer]) return 0;
    o->fresh[timer] = 0u;
    return o->mem->w[timer][o->side];
}
