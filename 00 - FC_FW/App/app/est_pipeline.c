/**
 * @file  est_pipeline.c
 */
#include "est_pipeline.h"
#include "control_hooks.h"
#include "so3.h"
#include <string.h>
#include <math.h>

#define NO_MAG_WINDOWS 5u        /* accelerometer windows per sample of the static calibration: 48 Hz, as with a magnetometer */

static void trace_put(est_t *e, uint8_t op, const float *v, int nf, int trusted)
{
    if (!e->trace_enable || !e->running) return;
    est_trace_t *t = &e->trace;
    const uint16_t need = (uint16_t)(1u + 4u*(unsigned)nf + (op == EST_OP_ACC ? 1u : 0u));
    if (t->len + need > EST_TRACE_MAX) { t->overflow = 1; return; }
    t->buf[t->len++] = op;
    memcpy(&t->buf[t->len], v, 4u*(unsigned)nf);
    t->len = (uint16_t)(t->len + 4u*(unsigned)nf);
    if (op == EST_OP_ACC) t->buf[t->len++] = (uint8_t)(trusted ? 1 : 0);
    t->nops++;
}

void est_init(est_t *e, const est_config_t *cfg, est_cb_t on_state, est_cb_t on_init, void *user)
{
    memset(e, 0, sizeof *e);
    e->cfg      = *cfg;
    e->on_state = on_state;
    e->on_init  = on_init;
    e->user     = user;
    calib_reset(&e->cal);
    accwin_reset(&e->win);
}

/* a float of seconds loses the microseconds after a few minutes, and a step of 1 ms after some hours */
static void advance_time(est_t *e, float h)
{
    e->t_rest += h * 1e6f;
    const uint32_t n = (uint32_t)e->t_rest;
    e->t_us += n;
    e->t_rest -= (float)n;
}

static void on_step(est_t *e, float h)
{
    float gm[3];
    const float inv = 1.0f / (float)e->k;
    for (int i = 0; i < 3; ++i) {
        gm[i] = e->gsum[i] * inv;
        e->gwin_sum[i] += gm[i];
    }
    e->gwin_n++;

    if (e->running) {
        const float pv[4] = { e->dth[0], e->dth[1], e->dth[2], h };
        trace_put(e, EST_OP_PROP, pv, 4, 0);
        iekf_propagate_dtheta(&e->f, e->dth, h);
        accwin_rotate(&e->win, e->f.E_last);
        advance_time(e, h);

        ctrl_rate_in_t in;
        for (int i = 0; i < 3; ++i) in.gyro[i] = e->omega[i] = gm[i] - e->f.b[i];
        in.dt = h; in.step = e->step;
        ctrl_rate_step(&in);
    }
    e->step++;
    memset(e->dth, 0, sizeof e->dth);
    memset(e->gsum, 0, sizeof e->gsum);
    e->k = 0;
}

/* average of the gyro while the board is at rest */
static void rest_average(est_t *e, float h_win)
{
    const float *w = e->gyro_mean;
    const float dev = fabsf(vec3_norm(e->acc_mean) - e->f.nom_acc) / e->f.nom_acc;
    uint8_t rest = (uint8_t)(dev < e->cfg.still_acc_tol && vec3_norm(w) < e->cfg.still_gyro_thr);
    for (int i = 0; rest && e->rest_n && i < 3; ++i)
        rest = (uint8_t)(fabsf(w[i] - e->rest_sum[i] / (float)e->rest_n) < EST_REST_BAND);
    if (!rest) { e->rest_n = 0u; memset(e->rest_sum, 0, sizeof e->rest_sum); return; }
    for (int i = 0; i < 3; ++i) e->rest_sum[i] += w[i];
    e->rest_n++;
    if ((float)e->rest_n * h_win >= EST_REST_MAX_S) {
        const float k = (float)(e->rest_n / 2u) / (float)e->rest_n;
        e->rest_n /= 2u;
        for (int i = 0; i < 3; ++i) e->rest_sum[i] *= k;
    }
}

void est_mag_hold(est_t *e, uint8_t on)
{
    if (on && !e->mag_hold && e->running) {
        const float h = (e->win_s > 0.0f) ? e->win_s : 1.0f;
        if (e->f.cfg.estimate_bias && (float)e->rest_n * h >= EST_REST_S) {
            float b[3];
            for (int i = 0; i < 3; ++i) b[i] = e->rest_sum[i] / (float)e->rest_n;
            iekf_set_bias(&e->f, b, EST_REST_SIGMA * EST_REST_SIGMA);
        }
    }
    e->mag_hold = on;
}

void est_set_compass(est_config_t *cfg, const est_compass_t *c)
{
    memcpy(cfg->mag_map, c->map, sizeof cfg->mag_map);
    memcpy(cfg->mag_hard_iron, c->hard_iron, sizeof cfg->mag_hard_iron);
    memcpy(cfg->mag_scale, c->scale, sizeof cfg->mag_scale);
    cfg->mag_latency_s = c->latency_s;
    cfg->mag_latency_std_s = c->latency_std_s;
}

void est_align_mag(est_t *e, float yaw, float gain)
{
    e->mag_turn[0] = cosf(yaw);
    e->mag_turn[1] = sinf(yaw);
    e->mag_gain = gain;
    e->mag_turned = 1u;
}

/* rotation about z of the drone, not about the vertical: two compasses differ because of how they are mounted, and that turns
 * with the drone */
static void turn_mag(const est_t *e, float m[3])
{
    const float c = e->mag_turn[0], s = e->mag_turn[1], x = m[0], y = m[1];
    m[0] = e->mag_gain * (c * x - s * y);
    m[1] = e->mag_gain * (s * x + c * y);
    m[2] *= e->mag_gain;
}

static void static_calibration(est_t *e, const float mag[3]);

/* no magnetometer: the horizontal direction in which the board points takes its place, only for the static calibration.
 * Body x, or body z when x is close to the vertical */
static void calibrate_without_mag(est_t *e)
{
    if ((e->step % (NO_MAG_WINDOWS * e->cfg.steps_per_acc)) != 0u) return;
    const float *a = e->acc_mean;
    const float n2 = vec3_dot(a, a);
    if (n2 < 1e-6f) return;
    const int i = (a[0] * a[0] < 0.5f * n2) ? 0 : 2;
    float m[3] = { 0.0f, 0.0f, 0.0f };
    m[i] = 1.0f;
    for (int k = 0; k < 3; ++k) m[k] -= a[i] / n2 * a[k];
    static_calibration(e, m);
}

static void on_acc_window(est_t *e, float h_win)
{
    if (accwin_mean(&e->win, e->acc_mean) == 0) e->have_acc_mean = 1;
    accwin_reset(&e->win);
    if (e->gwin_n) {
        for (int i = 0; i < 3; ++i) e->gyro_mean[i] = e->gwin_sum[i] / (float)e->gwin_n;
    }
    memset(e->gwin_sum, 0, sizeof e->gwin_sum);
    e->gwin_n = 0;

    if (!e->have_acc_mean) return;
    if (!e->running) {
        if (e->cfg.no_mag) calibrate_without_mag(e);
        return;
    }
    e->win_s = h_win;
    rest_average(e, h_win);

    if (e->cfg.still_time_s > 0.0f) {
        /* RAW gyro, not corrected with the estimated bias: after a large error the
         * bias estimate is itself perturbed and would blind the detector.
         * The real LSM6DSV16X bias is well below the threshold. */
        const float *w = e->gyro_mean;
        const float dev = fabsf(vec3_norm(e->acc_mean) - e->f.nom_acc) / e->f.nom_acc;
        if (dev < e->cfg.still_acc_tol && vec3_norm(w) < e->cfg.still_gyro_thr)
            e->still_t += h_win;
        else
            e->still_t = 0.0f;
        if (e->still_t >= e->cfg.still_time_s) {
            e->f.acc_trusted = 1;            /* applies to the next update */
            e->flags |= EST_F_STILL;
        }
    }

    if (!e->vector_hold) {                /* a manoeuvre (flip): gyro only, the vector updates wait */
        trace_put(e, EST_OP_ACC, e->acc_mean, 3, e->f.acc_trusted);
        if (iekf_update_acc(&e->f, e->acc_mean)) e->flags |= EST_F_ACC_GATED;
    }

    ctrl_att_in_t in;
    iekf_get_quat(&e->f, in.q);
    in.dt = h_win; in.step = e->step;
    ctrl_attitude_step(&in);

    e->flags |= EST_F_RUNNING;
    if (e->on_state) e->on_state(e, e->user);
    e->flags = 0;
    memset(&e->trace, 0, sizeof e->trace);
    e->win_count++;
}

void est_flight(est_t *e, uint8_t on)
{
    if (!e->running) return;
    const float rest = e->cfg.ekf.sigma_acc, model = on ? e->cfg.sigma_acc_flight : 0.0f;
    e->f.cfg.sigma_acc = sqrtf(rest * rest + model * model);
}

/* one sample of the static calibration; the last one starts the filter */
static void static_calibration(est_t *e, const float mag[3])
{
    if (calib_add(&e->cal, e->acc_mean, e->gyro_mean, mag, e->cfg.calib_gyro_still) != 0) {
        calib_reset(&e->cal);                       /* it moved: start over       */
        return;
    }
    if (calib_count(&e->cal) < e->cfg.calib_samples) return;

    if (calib_finish(&e->cal, e->cfg.sigma_vec_min, &e->calres) != 0) {
        calib_reset(&e->cal);
        return;
    }
    iekf_config_t c = e->cfg.ekf;
    c.sigma_acc = e->calres.sigma_acc;
    c.sigma_mag = e->calres.sigma_mag;
    e->cfg.ekf  = c;
    iekf_init(&e->f, &c, &e->calres.seed);
    accwin_reset(&e->win);
    e->running = 1;
    e->t_us = 0u;
    e->t_rest = 0.0f;
    e->win_count = 0;
    memset(&e->trace, 0, sizeof e->trace);
    if (e->on_init) e->on_init(e, e->user);
}

static void on_mag(est_t *e, const float m_sensor[3])
{
    if (e->cfg.no_mag) return;                      /* the north of the calibration is not the magnetic one */
    const float *M = e->cfg.mag_map;
    for (int i = 0; i < 3; ++i) {
        const float k = (e->cfg.mag_scale[i] > 0.0f) ? e->cfg.mag_scale[i] : 1.0f;
        e->mag[i] = k * (M[3*i]*m_sensor[0] + M[3*i + 1]*m_sensor[1] + M[3*i + 2]*m_sensor[2]
                         - e->cfg.mag_hard_iron[i]);
    }
    if (e->mag_turned) turn_mag(e, e->mag);

    if (e->running) {
        /* A world-fixed vector seen from the body evolves as v' = -omega x v:
         * a measurement tau seconds old is brought to "now" with y - tau*(omega x y). */
        float y[3], wxy[3];
        vec3_cross(e->omega, e->mag, wxy);
        for (int i = 0; i < 3; ++i) y[i] = e->mag[i] - e->cfg.mag_latency_s * wxy[i];
        const float nm  = vec3_norm(e->mag);
        const float wxu = (nm > 1e-6f) ? vec3_norm(wxy) / nm : 0.0f;  /* |omega x u| */
        const float sd  = wxu * e->cfg.mag_latency_std_s;
        e->flags |= EST_F_MAG_NEW;
        if (e->vector_hold || e->mag_hold) return;
        const float mv[4] = { y[0], y[1], y[2], sd*sd };
        trace_put(e, EST_OP_MAG, mv, 4, 0);
        if (iekf_update_mag_ex(&e->f, y, sd*sd)) e->flags |= EST_F_MAG_GATED;
        return;
    }

    /* one sample per new mag reading */
    if (e->have_acc_mean) static_calibration(e, e->mag);
}

void est_process(est_t *e, const imu_event_t *ev, size_t n, float dt)
{
    for (size_t j = 0; j < n; ++j) {
        switch (ev[j].type) {
        case IMU_EV_GYRO:
            for (int i = 0; i < 3; ++i) {
                e->dth[i]  += ev[j].v[i] * dt;
                e->gsum[i] += ev[j].v[i];
            }
            if (++e->k >= e->cfg.gyro_per_step) {
                const float h = (float)e->k * dt;
                on_step(e, h);
                if ((e->step % e->cfg.steps_per_acc) == 0)
                    on_acc_window(e, h * (float)e->cfg.steps_per_acc);
            }
            break;
        case IMU_EV_ACC:
            accwin_add(&e->win, ev[j].v);
            break;
        case IMU_EV_MAG:
            on_mag(e, ev[j].v);
            break;
        default:
            break;
        }
    }
}
