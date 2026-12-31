/**
 * Host test of the time step of the rate loop: the IMU has its own oscillator, a few % off the nominal rate (916 Hz on
 * the only one measured). Attitude and rate loops, mixer and the 6-DOF plant of the Mech B1 (plant6.h, ASSUMED numbers),
 * with the loop run at the rate of the sensor and told either the nominal step or the measured one.
 * rate_dt_test -v prints the table.
 */
#include "att_ctrl.h"
#include "mixer.h"
#include "plant6.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int s_fail, s_pass, s_verbose;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define D2R 0.0174533f
#define PLANT_DT (1.0 / 15360.0)
#define N_ANG 2000                           /* 2 s, one angle per ms */

typedef struct { float fs; uint8_t measured; float noise; float skip_at; } case_t;
typedef struct { float ang[N_ANG]; float peak, torque_rms, d_jump; } run_t;

static float roll_of(const float q[4]) { return atan2f(2 * (q[0]*q[1] + q[2]*q[3]), 1 - 2 * (q[1]*q[1] + q[2]*q[2])); }

/* roll step of 20 deg at 0.5 s with the centre of mass off to one side. skip_at: one sample missing at that time */
static void fly(const case_t *k, run_t *r)
{
    plant_t pl; plant_init_b1(&pl, PLANT_B1_MASS, 4.0f);
    att_gains_t g; att_gains_default(&g);
    att_ctrl_t ac; att_ctrl_init(&ac, &g);
    const mixer_cfg_t mc = { 0.05f, 1.0f, 1.0f, NULL };
    const float coll = pl.mass * G0 / (4.0f * pl.tmax);
    for (int i = 0; i < 4; ++i) pl.T[i] = pl.mass * G0 / 4.0f;
    memset(r, 0, sizeof *r);
    srand(3);
    float duty[4] = { 0 }, tq[3] = { 0 }, last = 0.0f;
    double next = 0.0, prev = -1.0 / k->fs, sq = 0.0;
    uint32_t n = 0;
    uint8_t skipped = 0;
    for (long i = 0; i * PLANT_DT < N_ANG * 1e-3; ++i) {
        const double t = i * PLANT_DT;
        if (t >= next) {
            next += 1.0 / k->fs;
            if (k->skip_at > 0.0f && !skipped && t >= k->skip_at) skipped = 1u;
            else {
                att_sp_t sp; memset(&sp, 0, sizeof sp);
                sp.roll = t < 0.5 ? 0.0f : 20.0f * D2R;
                if (n % 4u == 0u) att_ctrl_attitude(&ac, pl.q, &sp);
                float gy[3];
                for (int a = 0; a < 3; ++a) gy[a] = pl.w[a] + k->noise * ((float)rand() / (float)RAND_MAX - 0.5f);
                att_ctrl_rate(&ac, gy, k->measured ? (float)(next - 1.0 / k->fs - prev) : 0.0f, 1u, tq);
                prev = next - 1.0 / k->fs;
                if (skipped == 1u) { r->d_jump = fabsf(tq[0] - last); skipped = 2u; }
                last = tq[0];
                sq += tq[0] * tq[0]; n++;
                mixer_out_t mo; mixer_run(coll, tq, 4.0f, &mc, &mo);
                memcpy(duty, mo.duty, sizeof duty);
            }
        }
        plant_step(&pl, duty, (float)PLANT_DT);
        pl.w[0] += 2.0f * (float)PLANT_DT;                                   /* constant torque: 2 rad/s^2 */
        const int m = (int)(t * 1e3);
        r->ang[m] = roll_of(pl.q);
        if (r->ang[m] > r->peak) r->peak = r->ang[m];
    }
    r->torque_rms = (float)sqrt(sq / n);
}

static float rms_diff(const run_t *a, const run_t *b)
{
    double s = 0;
    for (int i = 0; i < N_ANG; ++i) s += (a->ang[i] - b->ang[i]) * (a->ang[i] - b->ang[i]);
    return (float)sqrt(s / N_ANG) / D2R;
}

static void test_sensor_rate(void)
{
    static run_t ref, nom, mea;
    const case_t r0 = { 960.0f, 1u, 0.0f, 0.0f };
    fly(&r0, &ref);
    static const float fs[] = { 864.0f, 916.0f, 960.0f, 1008.0f, 1056.0f };
    for (unsigned i = 0; i < sizeof fs / sizeof *fs; ++i) {
        const case_t a = { fs[i], 0u, 0.0f, 0.0f }, b = { fs[i], 1u, 0.0f, 0.0f };
        fly(&a, &nom); fly(&b, &mea);
        const float dn = rms_diff(&nom, &ref), dm = rms_diff(&mea, &ref);
        if (s_verbose) printf("  sensor at %4.0f Hz: roll against 960 Hz %.4f deg rms with the nominal step, %.4f with the measured one; peak %.2f / %.2f\n",
                              (double)fs[i], (double)dn, (double)dm, (double)(nom.peak / D2R), (double)(mea.peak / D2R));
        CHECK(fabsf(mea.ang[N_ANG - 1] / D2R - 20.0f) < 1.0f, "%.0f Hz: at the target (%.2f deg)", (double)fs[i], (double)(mea.ang[N_ANG - 1] / D2R));
        CHECK(fs[i] == 960.0f ? dm < 1e-3f : dm < dn, "%.0f Hz: nearer to the design with the measured step (%.4f, %.4f deg)", (double)fs[i], (double)dm, (double)dn);
    }
}

/* one sample missing in the middle of the roll: with the nominal step the D term sees twice the acceleration. The firmware
 * does not lose samples (they wait in the FIFO); this is for a law that is called with the real time */
static void test_missing_sample(void)
{
    static run_t nom, mea, none;
    const case_t a = { 960.0f, 0u, 0.0f, 0.55f }, b = { 960.0f, 1u, 0.0f, 0.55f }, c = { 960.0f, 1u, 0.0f, 0.0f };
    fly(&a, &nom); fly(&b, &mea); fly(&c, &none);
    if (s_verbose) printf("  one sample missing: torque step %.5f nominal, %.5f measured; roll against none missing %.4f / %.4f deg rms\n",
                          (double)nom.d_jump, (double)mea.d_jump, (double)rms_diff(&nom, &none), (double)rms_diff(&mea, &none));
    CHECK(mea.d_jump <= nom.d_jump, "missing sample: torque step %.5f, nominal %.5f", (double)mea.d_jump, (double)nom.d_jump);
}

/* a step that is not a time does not reach the loop */
static void test_limits(void)
{
    static const struct { float dt, same_as; } k[] = { { 0.0f, 1.0f }, { -1.0f, 1.0f }, { NAN, 1.0f }, { 1.0f, 2.0f }, { 1e-9f, 0.5f }, { INFINITY, 2.0f } };
    att_gains_t g; att_gains_default(&g);
    for (unsigned i = 0; i < sizeof k / sizeof *k; ++i) {
        att_ctrl_t a, b; att_ctrl_init(&a, &g); att_ctrl_init(&b, &g);
        float ta[3], tb[3];
        const float nom = 1.0f / g.rate_hz, w0[3] = { 0.1f, 0, 0 }, w1[3] = { 0.4f, -0.2f, 0.1f };
        att_ctrl_rate(&a, w0, nom, 1u, ta); att_ctrl_rate(&b, w0, nom, 1u, tb);
        att_ctrl_rate(&a, w1, k[i].dt, 1u, ta); att_ctrl_rate(&b, w1, k[i].same_as * nom, 1u, tb);
        CHECK(isfinite(ta[0]) && fabsf(ta[0] - tb[0]) < 1e-7f && fabsf(a.i[1] - b.i[1]) < 1e-9f, "step %g: as %.1f nominal steps", (double)k[i].dt, (double)k[i].same_as);
    }
}

int main(int argc, char **argv)
{
    s_verbose = argc > 1 && !strcmp(argv[1], "-v");
    test_sensor_rate();
    test_missing_sample();
    test_limits();
    printf("rate loop step: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail != 0;
}
