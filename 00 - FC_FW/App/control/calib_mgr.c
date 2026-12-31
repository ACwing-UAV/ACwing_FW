/**
 * @file  calib_mgr.c
 * @brief Calibration state machines (see calib_mgr.h, HANDOVER_FW.md §10).
 *        Behavioural reference: calStart/calCapture/stepCal in simDrone.ts.
 */
#include "calib_mgr.h"
#include "cal_motors.h"
#include "proto_v2.h"
#include <math.h>
#include <string.h>

#define D2R                 0.017453292519943295f
#define R2D                 57.29577951308232f
#define STILL_GYRO          (3.0f * D2R)     /* rad/s: "still" */
#define ACCEL_STILL_MS      2000u            /* still window per position */
#define LEVEL_MS            5000u
#define GYRO_MS             5000u
#define GYRO_MAX_RESTARTS   3u

static cal_config_t s_cfg;
static cal_set_t   *s_active;       /* set in effect (caller-owned)            */
static cal_set_t    s_prev;         /* active set before this calibration      */
static cal_set_t    s_res;          /* active set with this calibration's result */
static uint8_t      s_applied;      /* s_res was applied (DONE)                */

static uint8_t  s_type, s_state, s_step, s_progress, s_quality, s_reason;
static uint8_t  s_changed, s_failed_type;
static uint32_t s_t0;               /* start of the current window (ms)        */
static uint32_t s_now;
static cs_proc_t S;                 /* STICKS procedure (cal_sticks.c)            */
static cm_proc_t M;                 /* MOTORS procedure (cal_motors.c)            */

/* ---- per-type working data ---- */
static struct {                      /* ACCEL */
    uint8_t done_mask, current, still_pct, pos;
    float   sum[3]; uint32_t n; uint32_t t_still;
    float   cap[6][3];               /* captured raw mean per position */
    float   last_g;                  /* |gyro| of the last sample */
    float   last_a[3];
    float   fit_err_pct;
} A;
static struct {                      /* LEVEL */
    double sr, sp, sr2, sp2; uint32_t n;
    float  roll, pitch; uint16_t remaining;
} L;
static struct {                      /* GYRO */
    double s[3], s2[3]; uint32_t n; uint8_t restarts;
    float  bias[3], noise, temp_c; uint16_t remaining;
} G;
static struct {                      /* BATTERY */
    float vbat, used, scale_i_used;
} B;
static struct {                      /* COMPASS */
    cal_compass_fit_t fit[2];        /* flight controller, GPS board */
    uint8_t           sel;           /* CAL_COMPASS_* being calibrated */
} C;

/* ================================================================== */
void cal_set_defaults(cal_set_t *s, const float hi[3])
{
    memset(s, 0, sizeof *s);
    for (int i = 0; i < 3; ++i) {
        s->accel.scale[i] = 1.0f;
        s->compass.scale[i] = 1.0f;
        s->compass.hi[i] = hi ? hi[i] : 0.0f;
        s->compass_gps.scale[i] = 1.0f;
    }
    s->battery.scale_v = 110.0f;          /* 100k/10k divider of the ACwing FC */
    s->battery.scale_i = 1.0f;
}

void cal_copy_type(cal_set_t *d, const cal_set_t *s, uint8_t type)
{
    switch (type) {
    case PV2_CAL_ACCEL:   d->accel   = s->accel;   break;
    case PV2_CAL_LEVEL:   d->level   = s->level;   break;
    case PV2_CAL_GYRO:    d->gyro    = s->gyro;    break;
    case PV2_CAL_COMPASS: d->compass = s->compass; d->compass_gps = s->compass_gps; d->compass_done = s->compass_done; break;
    case PV2_CAL_MOTORS:  d->motors  = s->motors;  break;
    case PV2_CAL_BATTERY: d->battery = s->battery; break;
    case PV2_CAL_STICKS:  d->sticks  = s->sticks;  break;
    default: return;
    }
    const uint32_t bit = 1u << (type - 1u);
    d->done_mask = (d->done_mask & ~bit) | (s->done_mask & bit);
}

void cal_set_sensors(uint16_t sensors) { s_cfg.sensors = sensors; }

void cal_init(const cal_config_t *cfg, cal_set_t *active)
{
    s_cfg = *cfg;
    s_active = active;
    s_type = 0; s_state = PV2_CS_IDLE;
    s_changed = 0; s_failed_type = 0; s_applied = 0;
}

static void set_state(uint8_t st, uint8_t step)
{
    if (st != s_state || step != s_step) s_changed = 1;
    s_state = st; s_step = step;
}

static void apply(const cal_set_t *set)
{
    cal_copy_type(s_active, set, s_type);
    if (s_cfg.apply) s_cfg.apply(s_type, s_active);
}

static void revert(void)
{
    if (s_applied) { apply(&s_prev); s_applied = 0; }
}

static void fail(uint8_t reason)
{
    revert();
    s_reason = reason;
    set_state(PV2_CS_FAILED, s_step);
    s_failed_type = s_type;
}

static void done(uint8_t step)
{
    s_progress = 100;
    set_state(PV2_CS_DONE, step);
    apply(&s_res);
    s_applied = 1;
}

/* ================================================================== */
uint8_t cal_active(void)  { return s_state != PV2_CS_IDLE; }
/* FAILED is finished too: the values were put back by fail(), so it blocks neither a new start (the wizard's
 * "Retry"), nor CAL_RESTORE, nor arming (issue: "Retry" answered BUSY/CALIBRATING after a failed gyro) */
uint8_t cal_running(void) { return s_state != PV2_CS_IDLE && s_state != PV2_CS_DONE && s_state != PV2_CS_FAILED; }
uint8_t cal_type(void)    { return s_type; }
const cal_set_t *cal_result(void) { return &s_res; }

uint8_t cal_wants_samples(void)
{
    return (uint8_t)(s_state == PV2_CS_RUNNING || s_state == PV2_CS_WAITING_USER);
}

uint8_t cal_take_changed(void) { const uint8_t c = s_changed; s_changed = 0; return c; }

uint8_t cal_take_failed(void)
{
    const uint8_t t = s_failed_type;
    s_failed_type = 0;
    return t;
}

static uint8_t compass_select(uint8_t option);

uint8_t cal_start(uint8_t type, uint8_t option, uint8_t armed, uint32_t now, uint8_t *reason)
{
    *reason = PV2_R_NONE;
    if (type < PV2_CAL_ACCEL || type > PV2_CAL_STICKS) return PV2_ACK_INVALID;
    if (armed) { *reason = PV2_R_ARMED; return PV2_ACK_REJECTED; }
    if (cal_running()) { *reason = PV2_R_CALIBRATING; return PV2_ACK_BUSY; }
    switch (type) {
    case PV2_CAL_FLOW_TOF:
        if (!(s_cfg.sensors & PV2_S_FLOW)) { *reason = PV2_R_SENSOR_MISSING; return PV2_ACK_REJECTED; }
        break;
    case PV2_CAL_BATTERY:
        if (!(s_cfg.sensors & PV2_S_CURRENT) || !s_cfg.batt) { *reason = PV2_R_SENSOR_MISSING; return PV2_ACK_REJECTED; }
        break;
    case PV2_CAL_STICKS:
        if (!(s_cfg.sensors & PV2_S_ELRS) || !s_cfg.rc) { *reason = PV2_R_SENSOR_MISSING; return PV2_ACK_REJECTED; }
        break;
    case PV2_CAL_MOTORS:
        if (!s_cfg.motors_built) { *reason = PV2_R_MOTORS_DISABLED; return PV2_ACK_REJECTED; }
        break;
    case PV2_CAL_COMPASS:
        if (!compass_select(option)) { *reason = PV2_R_SENSOR_MISSING; return PV2_ACK_REJECTED; }
        break;
    default:
        break;
    }
    /* the sensor exists but this firmware has no procedure for it yet */
    if (type == PV2_CAL_FLOW_TOF) return PV2_ACK_UNSUPPORTED;

    /* a previous calibration left in DONE (not saved) is discarded */
    if (s_state == PV2_CS_DONE) revert();

    s_type = type; s_now = now; s_t0 = now;
    s_prev = *s_active;
    s_res  = *s_active;
    s_applied = 0;
    s_progress = 0; s_quality = 0xFF; s_reason = 0;
    s_state = PV2_CS_IDLE; s_step = 0;
    switch (type) {
    case PV2_CAL_ACCEL:
        memset(&A, 0, sizeof A);
        set_state(PV2_CS_WAITING_USER, 2);
        break;
    case PV2_CAL_LEVEL:
        memset(&L, 0, sizeof L);
        L.remaining = LEVEL_MS;
        L.roll  = s_active->level.roll_deg;      /* shown until the first sample */
        L.pitch = s_active->level.pitch_deg;
        set_state(PV2_CS_RUNNING, 2);
        break;
    case PV2_CAL_GYRO:
        memset(&G, 0, sizeof G);
        G.remaining = GYRO_MS;
        set_state(PV2_CS_RUNNING, 1);
        break;
    case PV2_CAL_COMPASS:
        cc_start(&C.fit[0]); cc_start(&C.fit[1]);
        C.sel = compass_select(option);
        set_state(PV2_CS_RUNNING, 2);
        break;
    case PV2_CAL_BATTERY:
        memset(&B, 0, sizeof B);
        s_cfg.batt(&B.vbat, &B.used, &B.scale_i_used);
        set_state(PV2_CS_WAITING_USER, 1);
        break;
    case PV2_CAL_STICKS:
        cs_start(&S);
        set_state(PV2_CS_WAITING_USER, 1);
        break;
    case PV2_CAL_MOTORS:
        cm_start(&M);
        set_state(PV2_CS_WAITING_USER, 1);
        break;
    default:
        break;
    }
    s_changed = 1;
    return PV2_ACK_OK;
}

uint8_t cal_abort(uint8_t *reason)
{
    if (!cal_active()) { *reason = PV2_R_NOT_CALIBRATING; return PV2_ACK_REJECTED; }
    revert();
    s_state = PV2_CS_IDLE; s_type = 0;
    *reason = PV2_R_NONE;
    return PV2_ACK_OK;
}

uint8_t cal_save_check(uint8_t *reason)
{
    *reason = PV2_R_NONE;
    if (!cal_active() || (s_state != PV2_CS_DONE && s_type != PV2_CAL_MOTORS)) {
        *reason = PV2_R_NOT_CALIBRATING;
        return PV2_ACK_REJECTED;
    }
    s_res.done_mask |= 1u << (s_type - 1u);
    s_active->done_mask |= 1u << (s_type - 1u);
    return PV2_ACK_OK;
}

void cal_saved(void)
{
    s_applied = 0;                       /* the new values stay in effect */
    set_state(PV2_CS_SAVED, s_step);     /* one frame in SAVED, then IDLE (cal_frame) */
}

/* ================================================================== */
/* ACCEL                                                               */
/* ================================================================== */
/* positions, body FLU: 0 +Z up, 1 -Z, 2 nose down (-X), 3 nose up (+X), 4 left down (-Y), 5 right down (+Y) */
static int accel_position(const float a[3])
{
    int ax = 0;
    for (int i = 1; i < 3; ++i) if (fabsf(a[i]) > fabsf(a[ax])) ax = i;
    if (fabsf(a[ax]) < 0.8f) return -1;
    const int pos = (a[ax] > 0.0f);
    switch (ax) {
    case 2:  return pos ? 0 : 1;
    case 0:  return pos ? 3 : 2;
    default: return pos ? 5 : 4;
    }
}

static int first_missing(uint8_t mask)
{
    for (int i = 0; i < 6; ++i) if (!(mask & (1u << i))) return i;
    return 0;
}

static void accel_fit(void)
{
    /* per axis: + and - 1 g positions */
    static const int pplus[3] = { 3, 5, 0 }, pminus[3] = { 2, 4, 1 };
    float off[3], sc[3];
    for (int k = 0; k < 3; ++k) {
        const float p = A.cap[pplus[k]][k], m = A.cap[pminus[k]][k];
        off[k] = 0.5f * (p + m);
        sc[k]  = (p - m) > 1e-3f ? 2.0f / (p - m) : 0.0f;
    }
    double e2 = 0.0;
    for (int i = 0; i < 6; ++i) {
        float n2 = 0.0f;
        for (int k = 0; k < 3; ++k) { const float c = sc[k] * (A.cap[i][k] - off[k]); n2 += c * c; }
        const double e = sqrt((double)n2) - 1.0;
        e2 += e * e;
    }
    A.fit_err_pct = (float)(100.0 * sqrt(e2 / 6.0));
    for (int k = 0; k < 3; ++k) {
        if (sc[k] < 0.90f || sc[k] > 1.10f || fabsf(off[k]) > 0.25f) { fail(PV2_R_OUT_OF_RANGE); return; }
        s_res.accel.off[k] = off[k];
        s_res.accel.scale[k] = sc[k];
    }
    const float q = 100.0f - 20.0f * A.fit_err_pct;
    s_quality = (uint8_t)(q < 0.0f ? 0.0f : (q > 100.0f ? 100.0f : q));
    done(3);
}

static void accel_capture_pos(int pos)
{
    if (A.n) for (int k = 0; k < 3; ++k) A.cap[pos][k] = A.sum[k] / (float)A.n;
    else     for (int k = 0; k < 3; ++k) A.cap[pos][k] = A.last_a[k];
    A.done_mask |= (uint8_t)(1u << pos);
    A.sum[0] = A.sum[1] = A.sum[2] = 0.0f; A.n = 0; A.still_pct = 0;
    A.pos = 0xFF;
    s_changed = 1;
    uint8_t cnt = 0;
    for (int i = 0; i < 6; ++i) cnt += (A.done_mask >> i) & 1u;
    s_progress = (uint8_t)(100u * cnt / 6u);
    if (A.done_mask == 0x3Fu) { accel_fit(); return; }
    A.current = (uint8_t)first_missing(A.done_mask);
}

static void accel_feed(const cal_sample_t *s, uint32_t now)
{
    const float g = sqrtf(s->gyro[0]*s->gyro[0] + s->gyro[1]*s->gyro[1] + s->gyro[2]*s->gyro[2]);
    A.last_g = g;
    memcpy(A.last_a, s->acc, sizeof A.last_a);
    const int pos = accel_position(s->acc);
    if (g >= STILL_GYRO || pos < 0 || (A.done_mask & (1u << pos))) {
        A.sum[0] = A.sum[1] = A.sum[2] = 0.0f; A.n = 0; A.still_pct = 0; A.pos = 0xFF;
        return;
    }
    if (pos != A.pos) {                       /* a new still position: start its window */
        A.pos = (uint8_t)pos; A.current = (uint8_t)pos;
        A.sum[0] = A.sum[1] = A.sum[2] = 0.0f; A.n = 0; A.t_still = now;
        s_changed = 1;
    }
    for (int k = 0; k < 3; ++k) A.sum[k] += s->acc[k];
    A.n++;
    const uint32_t el = now - A.t_still;
    A.still_pct = (uint8_t)(el >= ACCEL_STILL_MS ? 100u : el * 100u / ACCEL_STILL_MS);
    if (el >= ACCEL_STILL_MS) accel_capture_pos(pos);
}

/* ================================================================== */
/* LEVEL / GYRO                                                        */
/* ================================================================== */
static void level_feed(const cal_sample_t *s, uint32_t now)
{
    if (!s->running) return;
    const float g = sqrtf(s->gyro[0]*s->gyro[0] + s->gyro[1]*s->gyro[1] + s->gyro[2]*s->gyro[2]);
    if (g >= STILL_GYRO) { fail(PV2_R_NOT_STILL); return; }
    const float w = s->q[0], x = s->q[1], y = s->q[2], z = s->q[3];
    const float roll = atan2f(2.0f*(w*x + y*z), 1.0f - 2.0f*(x*x + y*y)) * R2D;
    float sp = 2.0f*(w*y - z*x);
    sp = sp > 1.0f ? 1.0f : (sp < -1.0f ? -1.0f : sp);
    const float pitch = asinf(sp) * R2D;
    L.sr += roll; L.sp += pitch; L.sr2 += (double)roll*roll; L.sp2 += (double)pitch*pitch; L.n++;
    L.roll = (float)(L.sr / L.n); L.pitch = (float)(L.sp / L.n);
    const uint32_t el = now - s_t0;
    L.remaining = (uint16_t)(el >= LEVEL_MS ? 0u : LEVEL_MS - el);
    s_progress = (uint8_t)(el >= LEVEL_MS ? 100u : el * 100u / LEVEL_MS);
    if (el >= LEVEL_MS) {
        const double vr = L.sr2 / L.n - (double)L.roll * L.roll, vp = L.sp2 / L.n - (double)L.pitch * L.pitch;
        const float sd = (float)sqrt((vr > 0 ? vr : 0) + (vp > 0 ? vp : 0));
        const float q = 100.0f - 100.0f * sd;            /* 0.05 deg rms -> 95 */
        s_quality = (uint8_t)(q < 0.0f ? 0.0f : q);
        s_res.level.roll_deg  = -L.roll;
        s_res.level.pitch_deg = -L.pitch;
        done(3);
    }
}

static void gyro_feed(const cal_sample_t *s, uint32_t now)
{
    const float g = sqrtf(s->gyro[0]*s->gyro[0] + s->gyro[1]*s->gyro[1] + s->gyro[2]*s->gyro[2]);
    if (g >= STILL_GYRO) {                     /* movement restarts the window */
        if (G.n) {
            if (++G.restarts > GYRO_MAX_RESTARTS) { fail(PV2_R_NOT_STILL); return; }
            memset(G.s, 0, sizeof G.s); memset(G.s2, 0, sizeof G.s2); G.n = 0;
        }
        s_t0 = now; G.remaining = GYRO_MS; s_progress = 0;
        return;
    }
    for (int k = 0; k < 3; ++k) { G.s[k] += s->gyro[k]; G.s2[k] += (double)s->gyro[k]*s->gyro[k]; }
    G.n++;
    const uint32_t el = now - s_t0;
    G.remaining = (uint16_t)(el >= GYRO_MS ? 0u : GYRO_MS - el);
    G.temp_c = s->temp_c;
    s_progress = (uint8_t)(el >= GYRO_MS ? 100u : el * 100u / GYRO_MS);
    if (el >= GYRO_MS) {
        double var = 0.0;
        for (int k = 0; k < 3; ++k) {
            const double m = G.s[k] / G.n;
            G.bias[k] = (float)m;
            const double v = G.s2[k] / G.n - m*m;
            var += v > 0 ? v : 0;
            s_res.gyro.bias[k] = (float)m;
        }
        G.noise = (float)sqrt(var / 3.0);
        const float q = 100.0f - 100.0f * (G.noise * R2D);   /* 0.03 deg/s rms -> 97 */
        s_quality = (uint8_t)(q < 0.0f ? 0.0f : q);
        done(2);
    }
}

/* ================================================================== */
/* COMPASS                                                             */
/* ================================================================== */
/* the two compasses are calibrated with one movement: a sector counts when all the selected ones have seen it */
static uint8_t selected(unsigned k) { return (uint8_t)((C.sel >> k) & 1u); }

static void compass_coverage(uint8_t cov[5])
{
    memset(cov, 0xFF, 5);
    for (unsigned k = 0; k < 2u; ++k)
        for (int i = 0; selected(k) && i < 5; ++i) cov[i] &= C.fit[k].cov[i];
}

static uint8_t compass_ready(void)
{
    for (unsigned k = 0; k < 2u; ++k) if (selected(k) && !cc_ready(&C.fit[k])) return 0u;
    return 1u;
}

static void compass_finish(void)
{
    uint8_t q = 100u;
    for (unsigned k = 0; k < 2u; ++k) {
        if (!selected(k)) continue;
        if (cc_finish(&C.fit[k], k ? &s_res.compass_gps : &s_res.compass) != 0) { fail(PV2_R_OUT_OF_RANGE); return; }
        if (C.fit[k].qual < q) q = C.fit[k].qual;
    }
    s_res.compass_done |= C.sel;
    s_quality = q;
    done(3);
}

static void compass_feed(const cal_sample_t *s)
{
    if (s->mag_new && selected(0u)) cc_add(&C.fit[0], s->mag, &s_prev.compass);
    if (s->mag_gps_new && selected(1u)) cc_add(&C.fit[1], s->mag_gps, &s_prev.compass_gps);
    uint8_t cov[5];
    compass_coverage(cov);
    s_progress = (uint8_t)(cc_count(cov) * 100u / CC_SECTORS);
    if (compass_ready()) compass_finish();
}

/* option of CAL_START: 0 = all there are, 1 = flight controller, 2 = GPS board. 0 = nothing to calibrate */
static uint8_t compass_select(uint8_t option)
{
    const uint8_t here = (uint8_t)(((s_cfg.sensors & PV2_S_MAG_FC) ? CAL_COMPASS_FC : 0u) |
                                   ((s_cfg.sensors & PV2_S_MAG_GPS) ? CAL_COMPASS_GPS : 0u));
    return option == 0u ? here : (uint8_t)(here & (option == 1u ? CAL_COMPASS_FC : option == 2u ? CAL_COMPASS_GPS : 0u));
}

/* ================================================================== */
void cal_feed(const cal_sample_t *s, uint32_t now)
{
    s_now = now;
    if (!cal_wants_samples()) return;
    switch (s_type) {
    case PV2_CAL_ACCEL:   accel_feed(s, now); break;
    case PV2_CAL_LEVEL:   level_feed(s, now); break;
    case PV2_CAL_GYRO:    gyro_feed(s, now); break;
    case PV2_CAL_COMPASS: compass_feed(s); break;
    default: break;
    }
}

void cal_tick(uint32_t now)
{
    s_now = now;
    if (s_type == PV2_CAL_BATTERY && s_cfg.batt &&
        (s_state == PV2_CS_WAITING_USER || s_state == PV2_CS_DONE))
        s_cfg.batt(&B.vbat, &B.used, &B.scale_i_used);      /* vbat live, with the new scale once applied */
    if (s_type == PV2_CAL_STICKS && s_cfg.rc && (s_state == PV2_CS_WAITING_USER || s_state == PV2_CS_RUNNING)) {
        uint16_t st[4], aux[4];
        if (s_cfg.rc(st, aux)) cs_sample(&S, st, aux);
        s_progress = cs_progress(&S);
    }
    if (s_type == PV2_CAL_MOTORS && s_state == PV2_CS_WAITING_USER && s_cfg.motor &&
        cm_sample(&M, s_cfg.motor())) s_changed = 1;                 /* a frame per start / stop of a test */
}

uint8_t cal_capture(uint32_t now, uint8_t *reason)
{
    (void)now;
    *reason = PV2_R_NONE;
    if (!cal_active()) { *reason = PV2_R_NOT_CALIBRATING; return PV2_ACK_REJECTED; }
    if (s_type == PV2_CAL_BATTERY && s_state == PV2_CS_WAITING_USER) {
        set_state(PV2_CS_DONE, 3);          /* skip the current step (§10.6) */
        return PV2_ACK_OK;
    }
    if (s_type == PV2_CAL_STICKS && (s_state == PV2_CS_WAITING_USER || s_state == PV2_CS_RUNNING)) {
        const uint8_t first = (uint8_t)(s_state == PV2_CS_WAITING_USER);
        if (!cs_capture(&S)) { *reason = PV2_R_OUT_OF_RANGE; return PV2_ACK_REJECTED; }  /* sticks not moved enough */
        if (first) { set_state(PV2_CS_RUNNING, 2); return PV2_ACK_OK; }
        s_res.sticks = S.r;
        s_quality = 100;
        done(3);
        return PV2_ACK_OK;
    }
    if (s_type == PV2_CAL_ACCEL && s_state == PV2_CS_WAITING_USER) {
        const int pos = accel_position(A.last_a);
        if (pos < 0 || A.last_g >= 2.0f * STILL_GYRO) { *reason = PV2_R_NOT_STILL; return PV2_ACK_REJECTED; }
        if (A.pos != (uint8_t)pos) { A.sum[0] = A.sum[1] = A.sum[2] = 0.0f; A.n = 0; }
        accel_capture_pos(pos);
        return PV2_ACK_OK;
    }
    return PV2_ACK_INVALID;                    /* no capture step in this calibration/state */
}

uint8_t cal_set_ref(uint8_t type, uint8_t index, float v, uint8_t *reason)
{
    *reason = PV2_R_NONE;
    if (!cal_active() || type != s_type) { *reason = PV2_R_NOT_CALIBRATING; return PV2_ACK_REJECTED; }
    if (type == PV2_CAL_LEVEL && s_state == PV2_CS_DONE && index <= 1u) {
        if (!isfinite(v) || fabsf(v) > 5.0f) { *reason = PV2_R_OUT_OF_RANGE; return PV2_ACK_INVALID; }
        if (index == 0u) s_res.level.roll_deg = v; else s_res.level.pitch_deg = v;
        apply(&s_res);
        s_applied = 1;
        s_changed = 1;
        return PV2_ACK_OK;
    }
    if (type == PV2_CAL_BATTERY && s_state == PV2_CS_WAITING_USER && index == 0u) {
        /* measured pack voltage: scaleV = scaleV * measured / read */
        if (!isfinite(v) || v < 2.5f || v > 30.0f) { *reason = PV2_R_OUT_OF_RANGE; return PV2_ACK_INVALID; }
        if (!(B.vbat > 1.0f)) { *reason = PV2_R_SENSOR_MISSING; return PV2_ACK_REJECTED; }   /* no battery */
        const float k = v / B.vbat;
        if (k < 0.7f || k > 1.3f) { *reason = PV2_R_OUT_OF_RANGE; return PV2_ACK_INVALID; }
        s_res.battery.scale_v *= k;
        apply(&s_res);
        s_applied = 1;
        B.vbat = v;
        set_state(PV2_CS_WAITING_USER, 2);
        return PV2_ACK_OK;
    }
    if (type == PV2_CAL_BATTERY && s_state == PV2_CS_WAITING_USER && index == 1u) {
        /* charge put back by the charger after the last flight:
         * scaleI = (scale the flight was counted with) * mAh / counted mAh */
        if (!isfinite(v) || v < 50.0f || v > 20000.0f) { *reason = PV2_R_OUT_OF_RANGE; return PV2_ACK_INVALID; }
        if (!(B.used >= 20.0f) || !(B.scale_i_used > 0.0f)) { *reason = PV2_R_OUT_OF_RANGE; return PV2_ACK_REJECTED; }
        const float si = B.scale_i_used * v / B.used;
        if (si < 0.5f * B.scale_i_used || si > 2.0f * B.scale_i_used) { *reason = PV2_R_OUT_OF_RANGE; return PV2_ACK_INVALID; }
        s_res.battery.scale_i = si;
        apply(&s_res);
        s_applied = 1;
        set_state(PV2_CS_DONE, 3);
        return PV2_ACK_OK;
    }
    return PV2_ACK_INVALID;
}

/* ================================================================== */
static int16_t  cl16(float v)  { return (int16_t)(v > 32767.f ? 32767 : (v < -32768.f ? -32768 : lrintf(v))); }
static uint16_t clu16(float v) { return (uint16_t)(v > 65535.f ? 65535 : (v < 0.f ? 0 : lrintf(v))); }

size_t cal_frame(uint8_t *out, size_t cap)
{
    if (!cal_active()) return 0;
    pv2_calib_hdr_t h = { s_type, s_state, s_step, s_progress, s_quality, s_reason };
    union {
        pv2_cal_accel_t a; pv2_cal_level_t l; pv2_cal_gyro_t g; pv2_cal_compass_t c;
        pv2_cal_battery_t b; pv2_cal_sticks_t s; pv2_cal_motors_t m;
    } d;
    uint8_t n = 0;
    memset(&d, 0, sizeof d);
    switch (s_type) {
    case PV2_CAL_ACCEL: {
        const cal_accel_t *r = (s_state == PV2_CS_DONE || s_state == PV2_CS_SAVED) ? &s_res.accel : &s_active->accel;
        d.a.done_mask = A.done_mask; d.a.current = A.current; d.a.still_pct = A.still_pct;
        int16_t  o[3]; uint16_t sc[3];
        for (int k = 0; k < 3; ++k) { o[k] = cl16(r->off[k] * 1000.0f); sc[k] = clu16(r->scale[k] * 1e4f); }
        memcpy(d.a.offset_mg, o, sizeof o);
        memcpy(d.a.scale_e4, sc, sizeof sc);
        const uint16_t fe = clu16(A.fit_err_pct * 100.0f);
        memcpy(&d.a.fit_err_x100, &fe, 2);
        n = sizeof d.a;
        break;
    }
    case PV2_CAL_LEVEL: {
        const int16_t v[2] = { cl16(L.roll * 100.0f), cl16(L.pitch * 100.0f) };
        const int16_t t[2] = { cl16(s_res.level.roll_deg * 100.0f), cl16(s_res.level.pitch_deg * 100.0f) };
        memcpy(&d.l.roll_cdeg, &v[0], 2); memcpy(&d.l.pitch_cdeg, &v[1], 2);
        memcpy(&d.l.remaining_ms, &L.remaining, 2);
        memcpy(&d.l.trim_roll_cdeg, &t[0], 2); memcpy(&d.l.trim_pitch_cdeg, &t[1], 2);
        n = sizeof d.l;
        break;
    }
    case PV2_CAL_GYRO: {
        int16_t b[3];
        for (int k = 0; k < 3; ++k) b[k] = cl16(G.bias[k] * R2D * 1000.0f);
        const uint16_t nz = clu16(G.noise * R2D * 1000.0f);
        const int16_t  tc = cl16(G.temp_c * 100.0f);
        memcpy(&d.g.remaining_ms, &G.remaining, 2);
        memcpy(d.g.bias_mdps, b, sizeof b);
        memcpy(&d.g.noise_mdps, &nz, 2);
        memcpy(&d.g.temp_cc, &tc, 2);
        n = sizeof d.g;
        break;
    }
    case PV2_CAL_COMPASS: {
        compass_coverage(d.c.coverage);
        d.c.coverage[4] &= 0x0Fu;
        const uint8_t fin = (s_state == PV2_CS_DONE || s_state == PV2_CS_SAVED);
        d.c.interf_fc   = (fin && selected(0u)) ? C.fit[0].interf : 0u;
        d.c.quality_fc  = (fin && selected(0u)) ? C.fit[0].qual : 0xFFu;
        d.c.interf_gps  = selected(1u) ? (fin ? C.fit[1].interf : 0u) : 0xFFu;
        d.c.quality_gps = (fin && selected(1u)) ? C.fit[1].qual : 0xFFu;
        n = sizeof d.c;
        break;
    }
    case PV2_CAL_BATTERY: {
        const uint16_t b[4] = { clu16(B.vbat * 1000.0f), clu16(s_res.battery.scale_v * 10.0f),
                                clu16(s_res.battery.scale_i * 1e4f), clu16(B.used) };
        memcpy(&d.b, b, sizeof b);
        n = sizeof d.b;
        break;
    }
    case PV2_CAL_STICKS: {
        /* step 1: the live values as centres; then the centres, min, max being tracked */
        const cal_sticks_t *r = &S.r;
        memcpy(d.s.centre, S.step == 1u ? S.live : r->centre, sizeof d.s.centre);
        memcpy(d.s.min, S.step == 1u ? S.live : r->min, sizeof d.s.min);
        memcpy(d.s.max, S.step == 1u ? S.live : r->max, sizeof d.s.max);
        memcpy(d.s.aux_pos, r->aux_pos, sizeof d.s.aux_pos);
        n = sizeof d.s;
        break;
    }
    case PV2_CAL_MOTORS:
        d.m.motor = M.motor; d.m.spinning = M.spinning;
        d.m.rev_mask = s_res.motors.rev_mask; d.m.ok_mask = M.ok_mask;
        n = sizeof d.m;
        break;
    default:
        break;
    }
    const size_t len = pv2_calib(&h, &d, n, out, cap);
    if (s_state == PV2_CS_SAVED) { s_state = PV2_CS_IDLE; s_type = 0; }   /* SAVED is sent once */
    return len;
}
