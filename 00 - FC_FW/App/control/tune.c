/**
 * @file  tune.c
 * @brief see tune.h
 */
#include "tune.h"
#include "clampf.h"
#include <math.h>

void tune_weak(float amp[3]) { amp[0] = amp[1] = 0.006f; amp[2] = 0.012f; }

tune_result_t tune_amplitude(const tune_sig_t *weak, float rate_hz, float sat, float amp[3])
{
    static const float accel[3] = { 60.0f, 60.0f, 9.0f };        /* rad/s^2 at the peak of the signal */
    static const float top[3] = { 0.025f, 0.025f, 0.080f };      /* yaw: guard B doubles its inertia */
    if (!(sat <= TUNE_SAT_MAX)) return TUNE_SATURATED;
    for (uint8_t a = 0; a < 3u; ++a) {
        tune_model_t m = { 0.0f, 0.0f, 0.0f };
        float err;
        /* a lag at the end of its range does not matter here, the gain does */
        (void)tune_fit(weak, a, rate_hz, &m, &err);
        if (!(m.gain > 0.0f)) return TUNE_NO_MODEL;
        amp[a] = clampf(accel[a] / m.gain, 0.004f, top[a]);
    }
    return TUNE_OK;
}

tune_result_t tune_axis(const tune_sig_t *s, uint8_t axis, float rate_hz, float sat, tune_model_t *m, float *err)
{
    *err = INFINITY;
    if (!(sat <= TUNE_SAT_MAX)) return TUNE_SATURATED;
    if (!tune_fit(s, axis, rate_hz, m, err)) return TUNE_NO_MODEL;
    return *err <= (axis < 2u ? TUNE_ERR_TILT : TUNE_ERR_YAW) ? TUNE_OK : TUNE_BAD_FIT;
}

tune_result_t tune_solve(const tune_sig_t *s, float rate_hz, float sat, att_gains_t *g, tune_report_t *r, tune_work_t *work)
{
    for (uint8_t a = 0; a < 3u; ++a) {
        const tune_result_t q = tune_axis(s, a, rate_hz, sat, &r->model[a], &r->err[a]);
        if (q != TUNE_OK) return q;
    }
    return tune_design(r->model, g, work) ? TUNE_OK : TUNE_NO_GAINS;
}
