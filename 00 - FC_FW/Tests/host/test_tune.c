/**
 * Host test of the autotuning calculations (tune*.h, ADR 0030): test signal, model of each axis and gains, on the real attitude control and
 * mixer with the 6-DOF plant of the Mech B1 and random vehicles (plant6.h, ASSUMED numbers), in free hover and on a stand with one axis.
 * The margins are judged on the true plant with a calculation of their own, in double. tune_test -v prints the tables.
 */
#include "mixer.h"
#include "plant6.h"
#include "tune.h"
#include <complex.h>
#include <stdio.h>
#include <stdlib.h>

static int s_fail, s_pass, s_verbose;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
typedef double complex cd;
#define PI 3.14159265358979
#define FS 960.0
#define SUB 4                                /* plant steps per half step of the loop */

static double uni(void) { return rand() / (double)RAND_MAX; }
static double gauss(void) { return sqrt(-2.0 * log(uni() + 1e-12)) * cos(2.0 * PI * uni()); }

/* ------------------------------------------------------------------ vehicles */
typedef struct { double J[3], lag, kappa, delay, k_thrust, noise, vib, wind; } veh_t;

/* inertia of the Mech B1 from its CAD model and calculated masses, +-10 %: outdoor, indoor with guard B */
static const double k_cad[2][3] = { { 4.33e-4, 4.28e-4, 4.75e-4 }, { 5.85e-4, 5.68e-4, 1.05e-3 } };
enum { B1 = 0, ANY = 1, CAD_OUT = 2, CAD_IN = 3 };

static veh_t draw(int kind)
{
    veh_t v;
    v.J[0] = 2e-4 + 2e-4 * uni(); v.J[1] = v.J[0] * (0.9 + 0.4 * uni()); v.J[2] = (v.J[0] + v.J[1]) * (0.75 + 0.1 * uni());
    v.lag = 0.020 + 0.020 * uni(); v.kappa = 0.005 + 0.005 * uni();
    v.delay = floor((0.003 + 0.003 * uni()) * 2.0 * FS + 0.5) / (2.0 * FS);
    v.k_thrust = 0.85 + 0.3 * uni(); v.noise = 0.03 + 0.05 * uni(); v.vib = 0.1 + 0.5 * uni(); v.wind = 1.0 + 4.0 * uni();
    if (kind >= CAD_OUT) for (int a = 0; a < 3; ++a) v.J[a] = k_cad[kind - CAD_OUT][a] * (0.9 + 0.2 * uni());
    if (kind == ANY) { const double k = pow(10.0, -0.6 + uni()); for (int a = 0; a < 3; ++a) v.J[a] /= k; v.lag = 0.012 + 0.05 * uni(); }
    return v;
}
static tune_model_t truth(const veh_t *v, int a)
{
    return (tune_model_t){ (float)((a < 2 ? 4 * 0.0605 : 4 * v->kappa) * 3.43 * v->k_thrust / v->J[a]), (float)v->lag, (float)v->delay };
}

/* ------------------------------------------------------------------ margins on the true plant */
typedef struct { double ms, ms_tilt; int stable; } margin_t;
static cd bq(const biquad_t *f, cd z) { return (f->b0 + f->b1 * z + f->b2 * z * z) / (1 + f->a1 * z + f->a2 * z * z); }

static margin_t margins(const att_gains_t *g, int a, const tune_model_t *m)
{
    biquad_t gl, dl;
    biquad_lowpass(&gl, g->gyro_lpf_hz, (float)FS); biquad_lowpass(&dl, g->dterm_lpf_hz, (float)FS);
    margin_t r = { 0, 0, 1 };
    double ph[2] = { 0, 0 }, prev[2] = { 0, 0 };
    for (int k = 0; k < 400; ++k) {
        const double w = pow(700.0, k / 399.0) * 1.2;
        const cd z = cexp(-I * w / FS), P = m->gain * cexp(-I * w * (m->delay + 0.5 / FS)) / (I * w * (1 + I * w * m->lag));
        const cd pi = g->rate_p[a] + g->rate_i[a] / (I * w), d = g->rate_d[a] * (1 - z) * FS * bq(&dl, z);
        cd L[2]; L[0] = P * bq(&gl, z) * (pi + d); L[1] = g->att_p / (I * w) * cexp(-I * w * 0.0021) * P * pi / (1 + L[0]);
        for (int i = 0; i < 2; ++i) {
            const double p = carg(L[i]);
            if (k == 0) ph[i] = p > 0 ? p - 2 * PI : p; else ph[i] += remainder(p - prev[i], 2 * PI);
            prev[i] = p;
            if (cabs(L[i]) > 1 && ph[i] < -PI && (i == 0 || a < 2)) r.stable = 0;
            const double s = 1 / cabs(1 + L[i]);
            if (i == 0) r.ms = fmax(r.ms, s); else r.ms_tilt = fmax(r.ms_tilt, s);
        }
    }
    return r;
}

/* ------------------------------------------------------------------ flight, free or on a stand that leaves one axis */
typedef struct { int axis; double j_add, friction, below, side; float amp; } stand_t;   /* kg m^2, N m; centre of mass under / beside the axis, m */
typedef struct {
    veh_t v; const stand_t *st; plant_t pl; att_ctrl_t ac;
    float late[16][3]; double gust[3], t, tilt, drift; long n, sat;
} sim_t;

static void sim_init(sim_t *s, const veh_t *v, const att_gains_t *g, const stand_t *st)
{
    memset(s, 0, sizeof *s);
    s->v = *v; s->st = st;
    plant_init_b1(&s->pl, PLANT_B1_MASS, 4.2f);
    s->pl.tau = (float)v->lag; s->pl.kappa = (float)v->kappa; s->pl.tmax *= (float)v->k_thrust;
    for (int a = 0; a < 3; ++a) s->pl.J[a] = (float)v->J[a];
    if (st) s->pl.J[st->axis] += (float)st->j_add;
    for (int i = 0; i < 4; ++i) s->pl.T[i] = s->pl.mass * G0 / 4.0f;
    att_ctrl_init(&s->ac, g);
}
static double angle(const sim_t *s, int a) { const float *q = s->pl.q; return 2.0 * atan2(q[a + 1], q[0]); }
static double tilt_deg(const sim_t *s)
{
    const float *q = s->pl.q;
    return acos(fmin(1.0, 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))) * 180.0 / PI;
}
static void on_stand(sim_t *s, double dt)
{
    const stand_t *st = s->st;
    const int a = st->axis;
    for (int i = 0; i < 3; ++i) { s->pl.p[i] = s->pl.v[i] = 0.0f; if (i != a) s->pl.w[i] = 0.0f; }
    const double th = angle(s, a), mg = a < 2 ? s->pl.mass * G0 : 0.0;
    double tq = -mg * (st->below * sin(th) + st->side * cos(th));
    const double stop = s->pl.w[a] * s->pl.J[a] / dt + tq;                   /* what would stop it in this step */
    tq -= fmax(-st->friction, fmin(st->friction, stop));
    s->pl.w[a] += (float)(tq / s->pl.J[a] * dt);
}

static void step(sim_t *s, tune_sig_t *sig)
{
    const int d = (int)(s->v.delay * 2.0 * FS + 0.5);
    att_sp_t sp; memset(&sp, 0, sizeof sp);
    if (s->n % 4 == 0) att_ctrl_attitude(&s->ac, s->pl.q, &sp);
    float gy[3], tq[3], add[3] = { 0 };
    for (int a = 0; a < 3; ++a) gy[a] = (float)(s->late[d][a] + s->v.noise * gauss() + s->v.vib * sin(2 * PI * 188 * s->t + a));
    att_ctrl_rate(&s->ac, gy, (float)(1 / FS), 1, tq);
    if (sig) tune_sig_next(sig, add);
    for (int a = 0; a < 3; ++a) tq[a] = s->st && a != s->st->axis ? 0.0f : tq[a] + add[a];      /* the held axes get nothing */
    if (sig) tune_sig_take(sig, tq, gy);
    const mixer_cfg_t mc = { 0.05f, 1.0f, 0.8f, NULL };
    mixer_out_t mo;
    const double lean = s->st ? 1.0 : fmax(cos(tilt_deg(s) * PI / 180), 0.7);
    mixer_run((float)(s->pl.mass * G0 / (4 * s->pl.tmax) / lean), tq, 4.2f, &mc, &mo);
    s->sat += mo.sat_rp || mo.sat_col || mo.sat_yaw;
    for (int a = 0; a < 3; ++a) s->gust[a] += -s->gust[a] * 2 * PI / FS + s->v.wind * (a == 2 ? 0.3 : 1) * sqrt(4 * PI / FS) * gauss();
    for (int h = 0; h < 2; ++h) {
        const float dt = (float)(0.5 / FS / SUB);
        for (int k = 0; k < SUB; ++k) {
            plant_step(&s->pl, mo.duty, dt);
            for (int a = 0; a < 3; ++a) s->pl.w[a] += (float)(s->gust[a] * dt);
            if (s->st) on_stand(s, dt);
        }
        memmove(s->late[1], s->late[0], 15 * sizeof s->late[0]);
        memcpy(s->late[0], s->pl.w, sizeof s->late[0]);
    }
    s->tilt = fmax(s->tilt, s->st && s->st->axis == 2 ? 0.0 : tilt_deg(s));
    s->drift = fmax(s->drift, hypot(s->pl.p[0], s->pl.p[1]));
    s->t += 1 / FS; s->n++;
}

static float excite(sim_t *s, tune_sig_t *sig, const float amp[3], uint8_t periods)
{
    tune_sig_start(sig, amp, periods);
    const long n = s->n, sat = s->sat;
    while (!sig->done && (s->st || s->tilt <= 12)) step(s, sig);                        /* the limit, at every step */
    return (float)(s->sat - sat) / (float)(s->n - n);
}

/* ------------------------------------------------------------------ many vehicles */
typedef struct { double v[400]; int n; } list_t;
static void put(list_t *l, double x) { l->v[l->n++] = x; }
static int cmp(const void *a, const void *b) { const double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }
static double at(list_t *l, double q) { if (!l->n) return 0; qsort(l->v, (size_t)l->n, sizeof *l->v, cmp); return l->v[(int)(q * (l->n - 1) + 0.5)]; }

typedef struct { const char *name; int n, kind; double start, wind; } case_t;
typedef struct { int good, tilted, reason[5]; double ms_max, tilt_max; } sum_t;
static tune_work_t s_work;

static sum_t many(const case_t *c)
{
    static list_t eb, el, ey, ms, my, mt, f0, tilt, drift, p;
    list_t *all[] = { &eb, &el, &ey, &ms, &my, &mt, &f0, &tilt, &drift, &p };
    for (unsigned i = 0; i < sizeof all / sizeof *all; ++i) all[i]->n = 0;
    sum_t r; memset(&r, 0, sizeof r);
    srand(1);
    for (int i = 0; i < c->n; ++i) {
        veh_t v = draw(c->kind);
        if (c->wind > 0) v.wind = c->wind;
        att_gains_t g; att_gains_default(&g);
        tune_model_t m[3]; for (int a = 0; a < 3; ++a) m[a] = truth(&v, a);
        put(&f0, fmax(margins(&g, 0, &m[0]).ms, margins(&g, 1, &m[1]).ms));
        for (int a = 0; a < 2; ++a) { g.rate_p[a] *= (float)c->start; g.rate_i[a] *= (float)c->start; g.rate_d[a] *= (float)c->start; }
        static sim_t s; static tune_sig_t sig;
        sim_init(&s, &v, &g, NULL);
        for (int k = 0; k < 500; ++k) step(&s, NULL);
        s.tilt = s.drift = 0; for (int a = 0; a < 3; ++a) s.pl.p[a] = s.pl.v[a] = 0;
        float amp[3]; tune_weak(amp);
        tune_report_t rep;
        const att_gains_t before = g;
        tune_result_t q = tune_amplitude(&sig, (float)FS, excite(&s, &sig, amp, TUNE_WEAK_PER), amp);
        if (s.tilt > 12) { r.tilted++; continue; }
        if (q == TUNE_OK) { const float sat = excite(&s, &sig, amp, TUNE_MAX_PER); q = tune_solve(&sig, (float)FS, sat, &g, &rep, &s_work); }
        if (s.tilt > 12) { r.tilted++; continue; }
        r.reason[q]++;
        if (q != TUNE_OK) { CHECK(!memcmp(&before, &g, sizeof g), "%s: refused, but the gains changed", c->name); continue; }
        r.good++;
        const margin_t x = margins(&g, 0, &m[0]), y = margins(&g, 1, &m[1]), z = margins(&g, 2, &m[2]);
        CHECK(x.stable && y.stable && z.stable, "%s, vehicle %d: unstable gains accepted", c->name, i);
        put(&eb, fmax(fabs(rep.model[0].gain / m[0].gain - 1), fabs(rep.model[1].gain / m[1].gain - 1)) * 100);
        put(&el, fabs(rep.model[0].lag - m[0].lag) * 1e3); put(&ey, fabs(rep.model[2].gain / m[2].gain - 1) * 100);
        put(&ms, fmax(x.ms, y.ms)); put(&my, z.ms); put(&mt, fmax(x.ms_tilt, y.ms_tilt));
        put(&tilt, s.tilt); put(&drift, s.drift); put(&p, g.rate_p[0]);
        r.ms_max = fmax(r.ms_max, fmax(ms.v[ms.n - 1], z.ms)); r.tilt_max = fmax(r.tilt_max, s.tilt);
    }
    if (s_verbose) {
        printf("%s: accepted %d of %d; tilt %d, saturated %d, no model %d, fit %d, no gains %d\n", c->name, r.good, c->n, r.tilted,
               r.reason[1], r.reason[2], r.reason[3], r.reason[4]);
        const char *nm[] = { "error of the gain, %", "error of the lag, ms", "error of the yaw gain, %", "Ms roll/pitch", "Ms yaw", "Ms tilt loop",
                             "Ms with factory gains", "tilt, deg", "drift, m", "rateP" };
        for (unsigned i = 0; i < 10; ++i) printf("   %-26s median %7.3f  95 %% %7.3f  worst %7.3f\n", nm[i], at(all[i], 0.5), at(all[i], 0.95), at(all[i], 1));
    }
    return r;
}

static void flights(void)
{
    const case_t c[] = { { "Mech B1", 60, 0, 1.0, 0 }, { "start gains x 1.8", 30, 0, 1.8, 0 }, { "start gains x 0.4", 30, 0, 0.4, 0 },
                         { "any frame", 60, 1, 1.0, 0 }, { "strong gusts", 30, 0, 1.0, 15 },
                         { "CAD, outdoor", 30, CAD_OUT, 1.0, 0 }, { "CAD, guard B", 30, CAD_IN, 1.0, 0 } };
    sum_t r[7];
    for (int i = 0; i < 7; ++i) {
        r[i] = many(&c[i]);
        CHECK(r[i].ms_max < 1.75, "%s: accepted gains with Ms %.2f", c[i].name, r[i].ms_max);
        CHECK(r[i].tilt_max <= 12, "%s: tilt %.1f deg", c[i].name, r[i].tilt_max);
    }
    CHECK(r[0].good >= 55, "Mech B1: only %d of 60 accepted", r[0].good);
    CHECK(r[5].good >= 27 && r[6].good >= 27, "inertia of the CAD model: %d and %d of 30 accepted", r[5].good, r[6].good);
    CHECK(r[4].good <= 10, "strong gusts: %d of 30 accepted", r[4].good);
}

/* ------------------------------------------------------------------ one axis on a stand */
typedef struct { const char *name; stand_t st; int kind; } rig_t;
/* printed stand of ACwing_Mechs: two hinges of crossed strips. Their spring with gravity, N m/rad, as a distance under the axis */
#define SPRING(k) ((k) / (0.25 * 9.81))
#define HUBS 7.6e-5                                          /* inertia of its moving parts */

static void stand(void)
{
    const rig_t c[] = {
        { "roll, ideal",                    { 0, 0,      0,    0,      0,     0.03f }, B1 },
        { "roll, +10 % J, 0.2 mNm, 1 mm",   { 0, 3e-5,   2e-4, 0.001,  0.001, 0.03f }, B1 },
        { "roll, friction 0.5 mNm",         { 0, 3e-5,   5e-4, 0.001,  0.001, 0.03f }, B1 },
        { "roll, friction 1 mNm",           { 0, 3e-5,   1e-3, 0.001,  0.001, 0.03f }, B1 },
        { "the same, twice the signal",     { 0, 3e-5,   1e-3, 0.001,  0.001, 0.06f }, B1 },
        { "roll, friction 3 mNm",           { 0, 3e-5,   3e-3, 0.001,  0.001, 0.03f }, B1 },
        { "roll, 5 mm under the axis",      { 0, 3e-5,   2e-4, 0.005,  0.001, 0.03f }, B1 },
        { "roll, 5 mm over the axis",       { 0, 3e-5,   2e-4, -0.005, 0.001, 0.03f }, B1 },
        { "roll, ball joint 50 mm below",   { 0, 6.1e-4, 2e-4, -0.050, 0.001, 0.03f }, B1 },
        { "yaw, friction 0.05 mNm",         { 2, 3e-5,   5e-5, 0,      0,     0.04f }, B1 },
        { "yaw, friction 0.2 mNm",          { 2, 3e-5,   2e-4, 0,      0,     0.04f }, B1 },
        { "the same, twice the signal",     { 2, 3e-5,   2e-4, 0,      0,     0.08f }, B1 },
        { "yaw, friction 1 mNm",            { 2, 3e-5,   1e-3, 0,      0,     0.08f }, B1 },
        { "printed stand, outdoor",         { 0, HUBS,   1e-5, SPRING(0.027), 0.0016, 0.03f }, CAD_OUT },
        { "printed stand, guard B",         { 0, HUBS,   1e-5, SPRING(0.048), 0.0016, 0.03f }, CAD_IN },
    };
    if (s_verbose) printf("stand, 30 vehicles: error of the gain referred to the whole inertia, lag, delay (95 %%), error of the fit (median)\n");
    for (unsigned i = 0; i < sizeof c / sizeof *c; ++i) {
        if (!s_verbose && i != 1 && i != 3 && i != 5 && i < 13) continue;      /* the others only for the table */
        static list_t eb, bias, el, ed, ef, ti; eb.n = bias.n = el.n = ed.n = ef.n = ti.n = 0;
        const int a = c[i].st.axis;
        int fitted = 0;
        srand(2);
        for (int k = 0; k < 30; ++k) {
            veh_t v = draw(c[i].kind); v.wind = 1;                  /* indoors, but in its own air */
            att_gains_t g; att_gains_default(&g);
            static sim_t s; static tune_sig_t sig;
            sim_init(&s, &v, &g, &c[i].st);
            for (int n = 0; n < 1500; ++n) step(&s, NULL);
            s.tilt = 0;
            float amp[3] = { 0, 0, 0 }; amp[a] = c[i].st.amp;
            excite(&s, &sig, amp, TUNE_MAX_PER);
            tune_model_t m = { 0 }, t = truth(&v, a); float err;
            const int ok = tune_fit(&sig, (uint8_t)a, (float)FS, &m, &err);
            t.gain *= (float)(v.J[a] / (v.J[a] + c[i].st.j_add));
            fitted += ok && err <= (a < 2 ? TUNE_ERR_TILT : TUNE_ERR_YAW);
            put(&eb, fabs(m.gain / t.gain - 1) * 100); put(&bias, (m.gain / t.gain - 1) * 100);
            put(&el, fabs(m.lag - t.lag) * 1e3); put(&ed, fabs(m.delay - t.delay) * 1e3); put(&ef, err * 100); put(&ti, s.tilt);
        }
        if (s_verbose) printf("   %-32s gain %5.1f %% (median %+5.1f)  lag %4.1f ms  delay %4.2f ms  fit %4.1f %%  accepted %2d  angle %5.1f deg\n",
                              c[i].name, at(&eb, 0.95), at(&bias, 0.5), at(&el, 0.95), at(&ed, 0.95), at(&ef, 0.5), fitted, at(&ti, 1));
        if (i == 3) CHECK(at(&bias, 0.5) < -5, "friction 1 mNm: gain %+.1f %%, the documents say that it comes out too low", at(&bias, 0.5));
        if (i == 5) CHECK(fitted == 0, "friction 3 mNm: %d of 30 accepted", fitted);
        if (i >= 13) CHECK(fitted == 30 && at(&eb, 0.95) < 15 && at(&bias, 0.5) > 0, "%s: %d accepted, gain %.1f %%, median %+.1f %%", c[i].name, fitted,
                           at(&eb, 0.95), at(&bias, 0.5));
        if (i == 1) CHECK(fitted == 30 && at(&eb, 0.95) < 10 && at(&el, 0.95) < 4, "good stand: gain %.1f %%, lag %.1f ms", at(&eb, 0.95), at(&el, 0.95));
    }
}

/* ------------------------------------------------------------------ the parts alone */
static void signal_parts(void)
{
    static tune_sig_t s;
    const float amp[3] = { 1, 1, 1 }, zero[3] = { 0, 0, 0 };
    uint8_t used[64] = { 0 }; int twice = 0;
    for (uint8_t a = 0; a < 3; ++a) for (uint8_t k = 0; k < TUNE_NF; ++k) twice += used[tune_sig_cycles(a, k)]++;
    CHECK(!twice, "a frequency is used twice");
    tune_sig_start(&s, amp, 2);
    float top[3] = { 0 }; long n = 0;
    while (!s.done) { float add[3]; tune_sig_next(&s, add); for (int a = 0; a < 3; ++a) top[a] = fmaxf(top[a], fabsf(add[a])); tune_sig_take(&s, add, zero); n++; }
    CHECK(n == 3 * (long)TUNE_PERIOD, "%ld steps", n);
    for (int a = 0; a < 3; ++a) CHECK(top[a] > 0.85f && top[a] < 1.005f, "axis %d: peak %.2f of the amplitude", a, (double)top[a]);
    float add[3]; tune_sig_next(&s, add);
    CHECK(add[0] == 0 && add[1] == 0 && add[2] == 0, "torque after the end");
    for (uint8_t k = 0; k < TUNE_NF; ++k) CHECK(fabsf(hypotf(s.u[0][k][0].re, s.u[0][k][0].im) / (TUNE_PERIOD / 2.0f / 3.92f) - 1) < 0.01f, "sum %d", k);
    CHECK(tune_sig_take(&s, add, zero) == 1, "not over");
}

/* sums filled from a known model */
static void fill(tune_sig_t *s, const tune_model_t m[3], float rate)
{
    memset(s, 0, sizeof *s); s->periods = 3;
    for (uint8_t a = 0; a < 3; ++a) for (uint8_t k = 0; k < TUNE_NF; ++k) {
        const tune_c_t u = { 1.0f + 0.1f * k, 0.3f }, w = tune_mul(u, tune_model_at(&m[a], (float)(2 * PI) * tune_sig_cycles(a, k) * rate / TUNE_PERIOD, rate));
        for (int i = 0; i < 3; ++i) { s->u[a][k][i] = u; s->w[a][k][i] = w; }
    }
}

static void solve_parts(void)
{
    static tune_sig_t s;
    const tune_model_t m[3] = { { 3000, 0.030f, 0.005f }, { 2500, 0.030f, 0.005f }, { 210, 0.030f, 0.005f } };
    const float rates[3] = { 864, 960, 1056 };
    att_gains_t g, g0; att_gains_default(&g0);
    tune_report_t r;
    for (int i = 0; i < 3; ++i) {                                /* the sensor has its own clock */
        fill(&s, m, rates[i]);
        g = g0;
        CHECK(tune_solve(&s, rates[i], 0, &g, &r, &s_work) == TUNE_OK, "known model refused at %.0f Hz", (double)rates[i]);
        for (int a = 0; a < 3; ++a)
            CHECK(fabsf(r.model[a].gain / m[a].gain - 1) < 0.01f && fabsf(r.model[a].lag - m[a].lag) < 0.0006f && fabsf(r.model[a].delay - m[a].delay) < 0.0003f && r.err[a] < 0.01f,
                  "axis %d: %.0f, %.4f, %.5f", a, (double)r.model[a].gain, (double)r.model[a].lag, (double)r.model[a].delay);
    }
    CHECK(g.rate_p[0] == g.rate_p[1] && g.rate_i[0] == g.rate_i[1] && g.rate_d[0] == g.rate_d[1] && g.rate_d[2] == 0, "gains that the parameters cannot hold");
    CHECK(g.gyro_lpf_hz == g0.gyro_lpf_hz && g.out_lim == g0.out_lim, "something else changed");

    fill(&s, m, 960); g = g0;
    CHECK(tune_solve(&s, 960, 0.2f, &g, &r, &s_work) == TUNE_SATURATED, "saturation not seen");
    CHECK(tune_solve(&s, 960, NAN, &g, &r, &s_work) == TUNE_SATURATED, "share not a number");
    s.w[1][4][0].re = NAN;
    CHECK(tune_solve(&s, 960, 0, &g, &r, &s_work) == TUNE_NO_MODEL, "a sum that is not a number");
    fill(&s, m, 960); memset(s.w[2], 0, sizeof s.w[2]);
    CHECK(tune_solve(&s, 960, 0, &g, &r, &s_work) == TUNE_NO_MODEL, "no motion");
    fill(&s, m, 960); for (int i = 0; i < 3; ++i) for (int k = 0; k < (int)TUNE_NF; ++k) { s.w[0][k][i].re *= -1; s.w[0][k][i].im *= -1; }
    CHECK(tune_solve(&s, 960, 0, &g, &r, &s_work) != TUNE_OK, "motors that push the wrong way");
    fill(&s, m, 960); for (int i = 0; i < 3; ++i) for (int k = 0; k < (int)TUNE_NF; k += 2) s.w[0][k][i].re *= 2;
    CHECK(tune_solve(&s, 960, 0, &g, &r, &s_work) != TUNE_OK, "a response of another form");
    const tune_model_t slow[3] = { { 3000, 0.090f, 0.005f }, m[1], m[2] };
    fill(&s, slow, 960);
    CHECK(tune_solve(&s, 960, 0, &g, &r, &s_work) == TUNE_NO_MODEL, "lag out of range");
    const tune_model_t strong[3] = { { 60000, 0.030f, 0.005f }, { 60000, 0.030f, 0.005f }, m[2] };
    fill(&s, strong, 960);
    CHECK(tune_solve(&s, 960, 0, &g, &r, &s_work) == TUNE_NO_GAINS, "P under the range of the parameter");
    CHECK(!memcmp(&g, &g0, sizeof g), "refused, but the gains changed");
}

int main(int argc, char **argv)
{
    s_verbose = argc > 1 && !strcmp(argv[1], "-v");
    signal_parts(); solve_parts(); flights(); stand();
    printf("tune_test: %d ok, %d failed\n", s_pass, s_fail);
    return s_fail != 0;
}
