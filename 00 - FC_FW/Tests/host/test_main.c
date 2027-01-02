/**
 * Host tests of the protocol-v2 firmware: flight core (arming, TAKEOFF / LAND,
 * app-link failsafe), vertical estimator, ToF/flow drivers, AppTask protocol
 * (subscribe order, ACK cache, parameters, flash), BLE ring priorities.
 * Every frame the drone sends is also written to frames.bin for the
 * cross-check with the app decoders (decode_frames.test.ts).
 */
#include "proto_v2.h"
#include "test_frame.h"
#include "telemetry.h"
#include "tlm_ble.h"
#include "app_link.h"
#include "ack_cache.h"
#include "indoor_rules.h"
#include "fc_core.h"
#include "hover_timeout.h"
#include "imu_watch.h"
#include "launch.h"
#include "flip.h"
#include "ctl_api.h"
#include "params.h"
#include "cfg_store.h"
#include "fc_shared.h"
#include "app_task.h"
#include "app_int.h"
#include "alt_est.h"
#include "alt_ctrl.h"
#include "vl53l1x.h"
#include "flow_bridge.h"
#include "checks.h"
#include "control_hooks.h"
#include "mixer.h"
#include "restart.h"
#include "ctl_io.h"
#include "rc_input.h"
#include "rc_crsf.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

extern int      g_flash_fail, g_flash_writes;
extern void   (*g_flash_during)(void);
extern uint16_t g_ext_sensors;
void host_flash_erase(void);

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint32_t now;
static FILE    *s_bin;

/* ------------------------------------------------------------ frames out */
typedef struct { uint8_t type, len; uint8_t p[255]; } frm_t;
static frm_t   s_f[4096];
static int     s_nf;

static void drain(void)
{
    static uint8_t acc[8192];
    static size_t  na;
    uint8_t buf[244];
    for (;;) {
        const uint16_t n = tlm_ble_peek(buf, sizeof buf);
        if (!n) break;
        tlm_ble_consume(n);
        memcpy(acc + na, buf, n); na += n;
        if (s_bin) fwrite(buf, 1, n, s_bin);
    }
    size_t i = 0;
    while (na - i >= 6) {
        if (acc[i] != 0xA5 || acc[i + 1] != 0x5A) { i++; continue; }
        const uint8_t len = acc[i + 3];
        if (na - i < (size_t)len + 6u) break;
        if (s_nf < (int)(sizeof s_f / sizeof s_f[0])) {
            s_f[s_nf].type = acc[i + 2]; s_f[s_nf].len = len;
            memcpy(s_f[s_nf].p, &acc[i + 4], len); s_nf++;
        }
        i += len + 6u;
    }
    memmove(acc, acc + i, na - i); na -= i;
}

static int count_type(int from, uint8_t type)
{
    int n = 0;
    for (int i = from; i < s_nf; ++i) n += (s_f[i].type == type);
    return n;
}

/* state of an item in the last CHECKS frame since `from`, -1 none */
static int chk_state(int from, uint8_t id)
{
    int st = -1;
    for (int i = from; i < s_nf; ++i) {
        if (s_f[i].type != PV2_FT_CHECKS) continue;
        for (uint8_t k = 0; k < s_f[i].p[1]; ++k) if (s_f[i].p[2 + 4 * k] == id) st = s_f[i].p[3 + 4 * k];
    }
    return st;
}
static const pv2_ack_t *find_ack(int from, uint8_t op, uint8_t seq, int *count)
{
    const pv2_ack_t *a = NULL;
    int n = 0;
    for (int i = from; i < s_nf; ++i)
        if (s_f[i].type == PV2_FT_ACK) {
            const pv2_ack_t *x = (const pv2_ack_t *)s_f[i].p;
            if (x->op == op && x->seq == seq) { if (!a) a = x; n++; }
        }
    if (count) *count = n;
    return a;
}

static int find_event(int from, uint16_t code)
{
    int n = 0;
    for (int i = from; i < s_nf; ++i)
        if (s_f[i].type == PV2_FT_EVENT) {
            pv2_event_hdr_t h; memcpy(&h, s_f[i].p, sizeof h);
            if (h.code == code) n++;
        }
    return n;
}

/* text of the last event with this code */
static uint8_t event_says(int from, uint16_t code, const char *text)
{
    for (int i = s_nf - 1; i >= from; --i) {
        pv2_event_hdr_t h; memcpy(&h, s_f[i].p, sizeof h);
        if (s_f[i].type == PV2_FT_EVENT && h.code == code) return (uint8_t)(s_f[i].len == sizeof h + strlen(text) && !memcmp(s_f[i].p + sizeof h, text, strlen(text)));
    }
    return 0u;
}

/* ------------------------------------------------------------ commands in */
static void cmd(uint8_t op, uint8_t seq, const void *p, uint8_t n)
{
    uint8_t b[20];
    b[0] = op; b[1] = seq;
    if (n) memcpy(b + 2, p, n);
    appl_on_cmd_write(b, (uint16_t)(2 + n), now);
}
static void heartbeat(void) { cmd(PV2_OP_HEARTBEAT, 0, NULL, 0); }
/* the app with the cockpit open: centred sticks in the air */
static void cockpit(void)
{
    static const uint8_t centred[9];
    fc_state_t s; fc_snapshot(&s);
    if (s.in_air) cmd(PV2_OP_RC, 0, centred, sizeof centred); else heartbeat();
}

/* ------------------------------------------------------------ vertical plant */
typedef struct { float h, vz, hover, a; } plant_t;
static void plant_step(plant_t *pl, float thrust, uint8_t armed, float dt)
{
    float a = armed ? 9.81f * (thrust / pl->hover - 1.0f) - 0.6f * pl->vz : -9.81f;
    pl->vz += a * dt;
    pl->h  += pl->vz * dt;
    if (pl->h <= 0.0f) { pl->h = 0.0f; if (pl->vz < 0.0f) pl->vz = 0.0f; a = 0.0f; }   /* resting: no acceleration */
    pl->a = a;                          /* what the accelerometer gives (vertical, gravity removed) */
}

/* ============================================================ tests */
static void test_ack_cache(void)
{
    ackc_reset();
    uint8_t r, w;
    CHECK(ackc_begin(0x12, 7, &r, &w) == ACKC_NEW, "new");
    CHECK(ackc_begin(0x12, 7, &r, &w) == ACKC_PENDING, "pending");
    ackc_finish(0x12, 7, 1, 8);
    CHECK(ackc_begin(0x12, 7, &r, &w) == ACKC_DONE && r == 1 && w == 8, "done cached");
    for (int i = 0; i < 31; ++i) { (void)ackc_begin(0x20, (uint8_t)i, &r, &w); ackc_finish(0x20, (uint8_t)i, 0, 0); }
    CHECK(ackc_begin(0x12, 7, &r, &w) == ACKC_DONE, "kept with 32 entries (>= 16 required)");
}

static void fc_setup(uint16_t sensors)
{
    appl_reset();
    const fc_config_t c = { sensors, 4, 0, NULL, NULL, NULL, 0, NULL, NULL, NULL };
    fc_init(&c);
    params_defaults();
    test_frame();
    { uint8_t why; (void)params_set(80, 0.42f, &why); }   /* hoverThr of the test vehicle (plant hover 0.40-0.42), as the app sets it */
    { uint8_t why; (void)params_set(34, 2.0f, &why); }    /* flightArea: outdoor. The indoor rules (no ToF: no ARM) have their own test */
    fc_set_ground_info(1, 0, 0);
}

static fc_res_t post(uint8_t op, uint8_t seq, const void *p, uint8_t n, const fc_vert_t *v)
{
    fc_cmd_t c; memset(&c, 0, sizeof c);
    c.op = op; c.seq = seq; c.len = n; if (n) memcpy(c.p, p, n);
    (void)fc_post(&c);
    fc_service(now, 1, v);
    fc_res_t r; memset(&r, 0xEE, sizeof r);
    (void)fc_take_result(&r);
    return r;
}

static int drain_events(uint16_t code)
{
    fc_event_t e; int n = 0;
    while (fc_take_event(&e)) n += (e.code == code);
    return n;
}

/* the internal flash and the arming exclude each other: an erase stops the CPU for some 22 ms */
static void test_flash_or_armed(void)
{
    static const uint8_t magic[2] = { 0xA5, 0x5A };
    fc_setup(PV2_S_IMU);
    now += 1000;
    heartbeat();
    fc_vert_t v; memset(&v, 0, sizeof v);
    v.valid = 1; v.cos_tilt = 1; v.v_cell = 4.0f;
    CHECK(fc_flash_begin() == 0, "disarmed: the flash may be written");
    fc_res_t r = post(PV2_OP_ARM, 1, magic, 2, &v);
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_CHECKS_FAILING, "ARM during the write refused %d/%d", r.result, r.reason);
    fc_flash_end();
    r = post(PV2_OP_ARM, 2, magic, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "ARM after the write %d/%d", r.result, r.reason);
    CHECK(fc_flash_begin() == -1, "armed: no write");
    r = post(PV2_OP_DISARM, 3, NULL, 0, &v);
    r = post(PV2_OP_ARM, 4, magic, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "a refused write does not block the next ARM %d/%d", r.result, r.reason);
}

static int s_during;                         /* 1 = ARM refused while the page was being written, -1 = accepted */
static void during_write(void)
{
    static const uint8_t magic[2] = { 0xA5, 0x5A };
    fc_vert_t v; memset(&v, 0, sizeof v);
    v.valid = 1; v.cos_tilt = 1; v.v_cell = 4.0f;
    fc_set_ground_info(1, 0, 0);             /* nothing else refuses */
    const fc_res_t r = post(PV2_OP_ARM, 99, magic, 2, &v);
    s_during = (r.result == PV2_ACK_REJECTED && r.reason == PV2_R_CHECKS_FAILING) ? 1 : -1;
}

/* indoor rules (indoor_rules.h) through the commands: default flightArea = auto */
static fc_res_t arm_in(uint16_t sensors, float area, uint8_t tof_valid, uint8_t tof_ground)
{
    uint8_t why;
    fc_setup(sensors);
    (void)params_set(34, area, &why);
    now += 1000;
    fc_vert_t v; memset(&v, 0, sizeof v);
    v.valid = 1; v.cos_tilt = 1; v.v_cell = 4.0f; v.tof_valid = tof_valid; v.tof_ground = tof_ground;
    const uint8_t magic[2] = { 0xA5, 0x5A };
    heartbeat();                          /* a silent app disarms on the ground */
    return post(PV2_OP_ARM, 1, magic, 2, &v);
}

/* roll asked for with maxTilt at 45 deg and the roll stick at the end, armed in ANGLE; deg */
static float roll_asked_full_stick(uint16_t sensors, float area)
{
    uint8_t why;
    fc_setpoint_t sp;
    (void)arm_in(sensors, area, 0, 1);
    (void)params_set(4, 45, &why);
    fc_vert_t v; memset(&v, 0, sizeof v);
    v.valid = 1; v.cos_tilt = 1; v.v_cell = 4.0f; v.tof_ground = 1;
    const int16_t rc[4] = { -1000, 0, 0, 1000 };
    uint8_t b[9] = { 0 }; memcpy(b, rc, sizeof rc);
    cmd(PV2_OP_RC, 0, b, sizeof b);
    now += 4; fc_service(now, 1, &v);
    fc_setpoint(&sp);
    return fabsf(sp.roll) * 57.29578f;
}

static void test_indoor_rules(void)
{
    const uint16_t base = PV2_S_IMU | PV2_S_BARO, tof = base | PV2_S_TOF;
    const uint8_t acro = PV2_MODE_ACRO, angle = PV2_MODE_ANGLE, axis = 0, magic[2] = { 0xA5, 0x5A };
    uint8_t why;
    fc_res_t r;
    CHECK(g_param_def[P_FLIGHT_AREA].id == 34 && g_param_def[P_FLIGHT_AREA].def == 0.0f, "flightArea: id 34, auto by default");
    CHECK(indr_active(0, base) && !indr_active(0, base | PV2_S_GNSS), "auto: indoor without a GNSS board");
    CHECK(indr_active(1, base | PV2_S_GNSS) && !indr_active(2, base), "indoor and outdoor set by hand");

    r = arm_in(base, 0, 0, 0); CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_NO_TOF, "auto, no ToF: ARM refused %d/%d", r.result, r.reason);
    r = arm_in(base, 0, 1, 0); CHECK(r.reason == PV2_R_NO_TOF, "ToF not fitted: a stray flag does not count");
    r = arm_in(tof, 0, 0, 0);  CHECK(r.reason == PV2_R_NO_TOF, "ToF fitted, no answer: ARM refused");
    r = arm_in(tof, 0, 0, 1);  CHECK(r.result == PV2_ACK_OK, "ToF on the floor: ARM %d/%d", r.result, r.reason);
    r = arm_in(tof, 0, 1, 0);  CHECK(r.result == PV2_ACK_OK, "ToF measures: ARM %d/%d", r.result, r.reason);
    r = arm_in(base, 2, 0, 0); CHECK(r.result == PV2_ACK_OK, "outdoor, no ToF: ARM %d/%d", r.result, r.reason);
    r = arm_in(base | PV2_S_GNSS, 0, 0, 0); CHECK(r.result == PV2_ACK_OK, "auto with a GNSS board: ARM");
    r = arm_in(base | PV2_S_GNSS, 1, 0, 0); CHECK(r.reason == PV2_R_NO_TOF, "indoor by hand, with a GNSS board: ToF needed");

    CHECK(indr_limit(1, 45, INDR_MAX_TILT_DEG) == 30.0f && indr_limit(1, 20, INDR_MAX_TILT_DEG) == 20.0f &&
          indr_limit(0, 45, INDR_MAX_TILT_DEG) == 45.0f, "room limit: only indoors, only when lower");

    /* armRequireChecks = 0 does not open it */
    fc_setup(base); (void)params_set(34, 0, &why); (void)params_set(50, 0, &why); now += 1000;
    r = post(PV2_OP_ARM, 1, magic, 2, NULL); CHECK(r.reason == PV2_R_NO_TOF, "checks off: ToF still needed");

    /* disarmed, indoors: the hand launch and ACRO */
    fc_setup(tof); (void)params_set(34, 0, &why); now += 1000;
    r = post(PV2_OP_LAUNCH, 1, magic, 2, NULL);  CHECK(r.reason == PV2_R_INDOOR, "LAUNCH refused %d/%d", r.result, r.reason);
    r = post(PV2_OP_SET_MODE, 2, &acro, 1, NULL); CHECK(r.reason == PV2_R_INDOOR, "ACRO refused %d/%d", r.result, r.reason);
    r = post(PV2_OP_SET_MODE, 3, &angle, 1, NULL); CHECK(r.result == PV2_ACK_OK, "ANGLE accepted");

    /* ACRO chosen outdoors, then the drone is set to indoor: no ARM until the mode changes */
    fc_setup(tof); now += 1000;
    r = post(PV2_OP_SET_MODE, 1, &acro, 1, NULL); CHECK(r.result == PV2_ACK_OK, "outdoor: ACRO accepted");
    (void)params_set(34, 1, &why);
    fc_vert_t v; memset(&v, 0, sizeof v);
    v.valid = 1; v.cos_tilt = 1; v.v_cell = 4.0f; v.tof_ground = 1;
    r = post(PV2_OP_ARM, 2, magic, 2, &v); CHECK(r.reason == PV2_R_INDOOR, "ARM in ACRO indoors refused %d/%d", r.result, r.reason);

    /* armed: the rules of the arming stay, whatever changes in flight */
    r = arm_in(tof, 1, 0, 1);
    (void)params_set(34, 2, &why);
    r = post(PV2_OP_SET_MODE, 2, &acro, 1, &v); CHECK(r.reason == PV2_R_INDOOR, "armed indoors, then outdoor: ACRO still refused");
    r = post(PV2_OP_FLIP, 3, &axis, 1, &v);     CHECK(r.reason == PV2_R_INDOOR, "FLIP refused %d/%d", r.result, r.reason);
    r = post(PV2_OP_DISARM, 4, NULL, 0, &v);    CHECK(r.result == PV2_ACK_OK, "DISARM always");
    r = post(PV2_OP_SET_MODE, 5, &acro, 1, &v); CHECK(r.result == PV2_ACK_OK, "disarmed: the new setting counts");
    CHECK(fabsf(roll_asked_full_stick(tof | PV2_S_GNSS, 1) - 30.0f) < 0.1f, "maxTilt 45, indoor by hand with a GNSS board: 30 deg");
    CHECK(fabsf(roll_asked_full_stick(tof, 2) - 45.0f) < 0.1f, "maxTilt 45, outdoor by hand without GNSS: 45 deg");
    r = arm_in(base, 2, 0, 0);
    (void)params_set(34, 1, &why);
    r = post(PV2_OP_SET_MODE, 2, &acro, 1, &v); CHECK(r.result == PV2_ACK_OK, "armed outdoors: ACRO stays available");
    fc_setup(0);
}

/* no magnetometer from ARM to DISARM with the indoor rules of the arming (HANDOVER_INDOOR F9) */
static void test_mag_hold(void)
{
    uint8_t why;
    CHECK(!fc_mag_hold(), "disarmed: the magnetometer counts");
    fc_res_t r = arm_in(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF, 1, 0, 1);
    CHECK(r.result == PV2_ACK_OK && fc_mag_hold(), "armed indoors: hold");
    (void)params_set(34, 2, &why); now += 4; fc_service(now, 1, NULL);
    CHECK(fc_mag_hold(), "flightArea changed while armed: the rules of the arming");
    r = post(PV2_OP_DISARM, 2, NULL, 0, NULL);
    CHECK(r.result == PV2_ACK_OK && !fc_mag_hold(), "DISARM: the magnetometer counts again");
    r = arm_in(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF, 1, 0, 1);
    r = post(PV2_OP_KILL, 3, "KILL", 4, NULL);
    CHECK(!fc_mag_hold(), "KILL too");
    r = arm_in(PV2_S_IMU | PV2_S_BARO, 2, 0, 0);
    CHECK(r.result == PV2_ACK_OK && !fc_mag_hold(), "armed outdoors: as before");
    (void)params_set(34, 1, &why); now += 4; fc_service(now, 1, NULL);
    CHECK(!fc_mag_hold(), "also when flightArea changes");
    fc_setup(0);
}

/* frame profile (control/frame.h) */
static void test_frame_profile(void)
{
    uint8_t why;
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_vert_t v; memset(&v, 0, sizeof v); v.valid = 1; v.cos_tilt = 1; v.v_cell = 4.0f;
    static const struct { float frame, cells; uint8_t want; } k[] = {
        { 0, 0, PV2_R_NO_FRAME }, { 0, 4, PV2_R_NO_FRAME }, { 3, 0, PV2_R_NO_FRAME }, { 3, 4, PV2_R_NONE }, { 1, 4, PV2_R_NONE } };
    for (unsigned i = 0; i < sizeof k / sizeof k[0]; ++i) {
        fc_setup(PV2_S_IMU | PV2_S_BARO);
        (void)params_set(110, k[i].frame, &why); (void)params_set(24, k[i].cells, &why); (void)params_set(50, 0.0f, &why);
        now += 1000; heartbeat();
        const fc_res_t r = post(PV2_OP_ARM, 1, arm, 2, &v);
        CHECK(r.reason == k[i].want && (r.result == PV2_ACK_OK) == (k[i].want == PV2_R_NONE), "frame %.0f, %.0f cells: ARM %d/%d", k[i].frame, k[i].cells, r.result, r.reason);
    }
    /* the pack denies the number of cells: a full 6S declared 4S has 6.3 V per cell */
    static const struct { float v; uint8_t want; } vc[] = { { 0.0f, PV2_R_NONE }, { 4.36f, PV2_R_NONE }, { 4.6f, PV2_R_NO_FRAME }, { 6.3f, PV2_R_NO_FRAME } };
    for (unsigned i = 0; i < sizeof vc / sizeof vc[0]; ++i) {
        fc_setup(PV2_S_IMU | PV2_S_BARO);
        (void)params_set(50, 0.0f, &why);
        now += 1000; heartbeat(); v.v_cell = vc[i].v;
        CHECK(post(PV2_OP_ARM, 1, arm, 2, &v).reason == vc[i].want, "%.2f V per cell", vc[i].v);
    }
    v.v_cell = 4.0f;
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    params_defaults(); now += 1000; heartbeat();
    CHECK(post(PV2_OP_ARM, 1, arm, 2, &v).reason == PV2_R_NO_FRAME && PARAM(P_MOTOR_MAX) == 0.80f, "after a reset of the settings: no arming, motors limited");
    uint8_t n;
    static const uint8_t none[] = { FRAME_NONE, FRAME_CUSTOM, 200 };
    for (unsigned i = 0; i < sizeof none; ++i) CHECK(!frame_values(none[i], &n) && n == 0u, "nothing written for the others");
    for (unsigned i = 0; frame_values(FRAME_B1, &n) && i < n; ++i) {
        const frame_param_t *p = &frame_values(FRAME_B1, &n)[i];
        CHECK(params_set(g_param_def[p->param].id, p->value, &why) == PV2_ACK_OK, "Mech B1, value %u accepted", i);
    }
    /* 2, the old brushed bench: refused, and a drone that has it saved goes back to "not chosen" */
    (void)params_set(110, 1.0f, &why);
    CHECK(params_set(110, 2.0f, &why) == PV2_ACK_INVALID && why == PV2_R_OUT_OF_RANGE && PARAM(P_FRAME) == 1.0f, "frame 2 refused");
    float saved[PARAM_COUNT];
    params_get_all(saved); saved[P_FRAME] = 2.0f; params_load(saved, PARAM_COUNT);
    CHECK(PARAM(P_FRAME) == 0.0f && !frame_ready(2.0f, 1.0f, 4.0f), "frame 2 saved: not chosen");
    params_defaults();
}

static void test_takeoff_land(void)
{
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 1000;
    heartbeat();
    plant_t pl = { 0, 0, 0.42f, 0 };
    fc_vert_t v = { 1, 0, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    fc_service(now, 1, &v);
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_res_t r = post(PV2_OP_ARM, 1, arm, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "arm %d/%d", r.result, r.reason);
    const uint16_t alt = 100;
    r = post(PV2_OP_TAKEOFF, 2, &alt, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "takeoff %d/%d", r.result, r.reason);
    CHECK(drain_events(PV2_E_TAKEOFF_STARTED) == 1, "event 3");

    fc_state_t s;
    float maxh = 0; uint32_t t_done = 0; float vmax = 0;
    for (int k = 0; k < 15000 / 4; ++k) {
        now += 4;
        if (k % 25 == 0) cockpit();
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(&pl, sp.thrust, sp.armed, 0.004f);
        v.h = pl.h; v.vz = pl.vz; v.a_up = pl.a;
        fc_service(now, 1, &v);
        fc_snapshot(&s);
        if (pl.h > maxh) maxh = pl.h;
        if (pl.vz > vmax) vmax = pl.vz;
        if (!t_done && s.autom == PV2_AUTO_NONE) t_done = now;
    }
    CHECK(t_done != 0, "takeoff completed");
    CHECK(s.mode == PV2_MODE_ALT_HOLD, "ALT_HOLD after takeoff without GNSS/FLOW (mode %d)", s.mode);
    CHECK(fabsf(pl.h - 1.0f) < 0.1f, "holds 1 m (h %.2f)", pl.h);
    CHECK(maxh < 1.25f, "overshoot (max %.2f)", maxh);
    CHECK(vmax < 0.75f, "climb rate <= 0.6 m/s (+margin), max %.2f", vmax);
    CHECK(s.in_air && s.alt_rel_cm > 85 && s.alt_rel_cm < 115, "FLIGHT altRel %d", (int)s.alt_rel_cm);

    r = post(PV2_OP_LAND, 3, NULL, 0, &v);
    CHECK(r.result == PV2_ACK_OK, "land");
    uint32_t t_land = 0, t_disarm = 0;
    int landed = 0, disarmed = 0;
    for (int k = 0; k < 15000 / 4; ++k) {
        now += 4;
        if (k % 25 == 0) cockpit();
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(&pl, sp.thrust, sp.armed, 0.004f);
        v.h = pl.h; v.vz = pl.vz; v.a_up = pl.a;
        fc_service(now, 1, &v);
        fc_event_t e;
        while (fc_take_event(&e)) {
            if (e.code == PV2_E_LANDED)   { landed++;   t_land = now; }
            if (e.code == PV2_E_DISARMED) { disarmed++; t_disarm = now; CHECK(e.arg == PV2_DISARM_LANDED, "cause LANDED (%d)", (int)e.arg); }
        }
    }
    fc_snapshot(&s);
    CHECK(landed == 1, "LANDED once");
    CHECK(disarmed == 1 && !s.armed, "auto-disarm");
    CHECK(t_disarm - t_land >= 2000 && t_disarm - t_land < 2100, "autoDisarm 2 s (%u ms)", (unsigned)(t_disarm - t_land));
    CHECK(s.landed, "FLIGHT LANDED flag");
}

/* issue #98: touchdown without ToF. Before, LAND gave LANDED after 1 s of |vz| < 0.12 m/s at any height. */
static void to_1m(plant_t *pl, fc_vert_t *v, float land_speed)
{
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    { uint8_t why; (void)params_set(2, land_speed, &why); }
    now = 1000;
    heartbeat();
    memset(pl, 0, sizeof *pl); pl->hover = 0.42f;
    const fc_vert_t v0 = { 1, 0, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    *v = v0;
    fc_service(now, 1, v);
    const uint8_t arm[2] = { 0xA5, 0x5A };
    (void)post(PV2_OP_ARM, 1, arm, 2, v);
    const uint16_t alt = 100;
    (void)post(PV2_OP_TAKEOFF, 2, &alt, 2, v);
    for (int k = 0; k < 8000 / 4; ++k) {
        now += 4;
        if (k % 25 == 0) heartbeat();
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(pl, sp.thrust, sp.armed, 0.004f);
        v->h = pl->h; v->vz = pl->vz; v->a_up = pl->a;
        fc_service(now, 1, v);
    }
    (void)drain_events(0xFFFF);
}

static void test_touchdown_no_tof(void)
{
    plant_t pl; fc_vert_t v; fc_state_t s;

    /* 1. LAND with the drone held at 1 m (the bench: the board in the hand): no LANDED while it has not sunk;
     *    after FC_TOUCH_NOSINK_MS it counts as already down */
    to_1m(&pl, &v, 0.7f);
    fc_snapshot(&s);
    CHECK(s.in_air && fabsf(pl.h - 1.0f) < 0.1f, "held: at 1 m before LAND (h %.2f)", pl.h);
    (void)post(PV2_OP_LAND, 3, NULL, 0, &v);
    v.vz = 0.0f; v.a_up = 0.0f;                       /* held: it does not move */
    uint32_t t0 = now, t_land = 0;
    for (int k = 0; k < 8000 / 4; ++k) {
        now += 4;
        if (k % 25 == 0) heartbeat();
        fc_service(now, 1, &v);
        fc_event_t e;
        while (fc_take_event(&e)) if (e.code == PV2_E_LANDED && !t_land) t_land = now;
    }
    CHECK(t_land == 0 || t_land - t0 >= FC_TOUCH_NOSINK_MS, "held: no LANDED before %u ms (%u ms)",
          (unsigned)FC_TOUCH_NOSINK_MS, (unsigned)(t_land ? t_land - t0 : 0));
    CHECK(t_land != 0 && t_land - t0 <= FC_TOUCH_NOSINK_MS + FC_TOUCH_MS_NO_TOF + 200u,
          "held: LANDED after the no-sink time (%u ms)", (unsigned)(t_land ? t_land - t0 : 0));

    /* 2. a real landing at the slowest and the default landSpeed: LANDED soon after the contact */
    const float speeds[2] = { 0.3f, 0.7f };
    for (int i = 0; i < 2; ++i) {
        to_1m(&pl, &v, speeds[i]);
        (void)post(PV2_OP_LAND, 3, NULL, 0, &v);
        uint32_t t_touch = 0; t_land = 0; int landed = 0;
        for (int k = 0; k < 20000 / 4; ++k) {
            now += 4;
            if (k % 25 == 0) heartbeat();
            fc_setpoint_t sp; fc_setpoint(&sp);
            plant_step(&pl, sp.thrust, sp.armed, 0.004f);
            if (!t_touch && pl.h <= 0.0f) t_touch = now;
            v.h = pl.h; v.vz = pl.vz; v.a_up = pl.a;
            fc_service(now, 1, &v);
            fc_event_t e;
            while (fc_take_event(&e)) if (e.code == PV2_E_LANDED) { landed++; if (!t_land) t_land = now; }
        }
        CHECK(t_touch != 0, "landSpeed %.1f: reaches the ground", speeds[i]);
        CHECK(landed == 1 && t_land >= t_touch, "landSpeed %.1f: LANDED once, after the contact", speeds[i]);
        CHECK(t_land && t_land - t_touch < 3500u, "landSpeed %.1f: LANDED %u ms after the contact", speeds[i],
              (unsigned)(t_land - t_touch));
    }
}

/* #95: with g_fc_dbg_in_air the board is static on the bench, zero acceleration at any thrust: the hover
 * estimate must not learn (it climbed to 0.84 and warned "Hover thrust abnormal") */
static void test_no_hover_learning_dbg(void)
{
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 1000; heartbeat();
    fc_vert_t v = { 1, 0, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    fc_service(now, 1, &v);
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_res_t r = post(PV2_OP_ARM, 1, arm, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "dbg hover: arm");
    g_fc_dbg_in_air = 1;
    const uint8_t mode = PV2_MODE_ALT_HOLD;
    (void)post(PV2_OP_SET_MODE, 2, &mode, 1, &v);
    fc_state_t s;
    int warn = 0;
    for (int k = 0; k < 30000 / 4; ++k) {
        now += 4;
        if (k % 25 == 0) heartbeat();
        v.h -= 0.003f * 0.004f;                       /* baro drifting down, ~17 cm/min as on the bench */
        fc_service(now, 1, &v);
        fc_event_t e; while (fc_take_event(&e)) warn += (e.code == PV2_E_HOVER_THRUST);
    }
    fc_snapshot(&s);
    CHECK(s.in_air, "dbg hover: in the air (forced)");
    CHECK(fabsf(s.hover - 0.42f) < 1e-4f, "dbg hover: no learning while forced (hover %.3f)", s.hover);
    CHECK(warn == 0, "dbg hover: no 'Hover thrust abnormal' (%d)", warn);
    g_fc_dbg_in_air = 0;
    fc_service(now += 4, 1, &v);
    (void)post(PV2_OP_DISARM, 3, NULL, 0, &v);
}

/* #106: the IMU watch (stall detection, recovery attempts, events, watchdog policy) */
static void test_imu_watch(void)
{
    imw_t w; imw_out_t o;
    uint32_t t = 1000; int lost = 0, back = 0, tries = 0;
    imw_init(&w, t);
    for (int k = 0; k < 500; ++k) { t += 2; imw_sample(&w, t); imw_step(&w, t, &o); lost += o.event; }
    CHECK(lost == 0 && imw_ok(&w), "imu watch: samples every 2 ms, no event");

    /* the IMU stops */
    const uint32_t t_stop = t;
    uint32_t t_lost = 0;
    for (int k = 0; k < 1000; ++k) {                         /* 1 s without samples, loop every 1 ms */
        t += 1; imw_step(&w, t, &o);
        if (o.event && o.code == PV2_E_IMU_LOST) { lost++; if (!t_lost) t_lost = t; CHECK(o.level == PV2_EV_ERROR && o.arg == 1, "imu watch: IMU_LOST is an ERROR, arg = outage 1"); }
        tries += o.recover;
        if (o.recover && tries == 1) CHECK(t == t_lost, "imu watch: first recovery at the detection");
    }
    CHECK(lost == 1, "imu watch: one IMU_LOST per outage (%d)", lost);
    CHECK(t_lost - t_stop > IMW_STALL_MS && t_lost - t_stop <= IMW_STALL_MS + 2u, "imu watch: lost after %u ms", t_lost - t_stop);
    CHECK(tries >= 4 && tries <= 5, "imu watch: an attempt every %u ms (%d in ~950 ms)", IMW_RETRY_MS, tries);
    CHECK(!imw_ok(&w), "imu watch: not ok while lost");
    CHECK(imw_feed_wdg(&w, t, 0) == 1, "imu watch: watchdog still fed after 1 s");

    /* samples come back for 60 ms only, then stop again: not recovered */
    for (int k = 0; k < 30; ++k) { t += 2; imw_sample(&w, t); imw_step(&w, t, &o); back += (o.code == PV2_E_IMU_RECOVERED); tries += o.recover; }
    const int tries_before = tries;
    for (int k = 0; k < 300; ++k) { t += 1; imw_step(&w, t, &o); back += (o.code == PV2_E_IMU_RECOVERED); tries += o.recover; }
    CHECK(back == 0 && !imw_ok(&w), "imu watch: 60 ms of samples then silence: still lost");
    CHECK(tries > tries_before, "imu watch: attempts start again after a short comeback");

    /* recovered */
    int32_t outage = 0;
    for (int k = 0; k < 100; ++k) {
        t += 2; imw_sample(&w, t); imw_step(&w, t, &o);
        if (o.event && o.code == PV2_E_IMU_RECOVERED) { back++; outage = o.arg; CHECK(o.level == PV2_EV_INFO, "imu watch: IMU_RECOVERED is INFO"); }
        CHECK(!o.recover, "imu watch: no attempt while samples flow");
    }
    CHECK(back == 1 && imw_ok(&w), "imu watch: recovered once");
    CHECK(outage > 1300 && outage < 1500, "imu watch: RECOVERED arg = outage %d ms", (int)outage);

    /* a second outage, disarmed for 5 s: the watchdog is no longer fed; armed it always is */
    for (int k = 0; k < 5100; ++k) { t += 1; imw_step(&w, t, &o); if (o.event && o.code == PV2_E_IMU_LOST) CHECK(o.arg == 2, "imu watch: second outage, arg 2"); }
    CHECK(imw_feed_wdg(&w, t, 0) == 0, "imu watch: disarmed and lost > %u ms: watchdog not fed (reset)", IMW_RESET_MS);
    CHECK(imw_feed_wdg(&w, t, 1) == 1, "imu watch: armed: watchdog always fed");

    /* the flight core: IMU lost while armed -> disarm, cause IMU; disarmed -> nothing */
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 1000; heartbeat();
    fc_vert_t v = { 1, 0, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    fc_service(now, 1, &v);
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_res_t r = post(PV2_OP_ARM, 1, arm, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "imu lost: armed");
    (void)drain_events(0xFFFF);
    fc_imu_lost();
    fc_service(now += 4, 0, &v);                            /* the snapshot is published by fc_service */
    fc_state_t st; fc_snapshot(&st);
    fc_event_t e; int dis = 0; int32_t cause = -1;
    while (fc_take_event(&e)) if (e.code == PV2_E_DISARMED) { dis++; cause = e.arg; }
    CHECK(!st.armed && dis == 1 && cause == PV2_DISARM_IMU, "imu lost while armed: disarmed, cause IMU (%d)", (int)cause);
    fc_imu_lost();
    dis = 0; while (fc_take_event(&e)) dis += (e.code == PV2_E_DISARMED);
    CHECK(dis == 0, "imu lost while disarmed: nothing");
}

/* armed on the ground, then left alone: the DISARMED event says why (issue #61 "it disarms by itself") */
static int disarm_cause(uint32_t run_ms, int beat, uint32_t *at)
{
    int cause = -1;
    const uint32_t t0 = now;
    for (uint32_t k = 0; k < run_ms / 4; ++k) {
        now += 4;
        if (beat && k % 25 == 0) heartbeat();
        fc_service(now, 1, NULL);
        fc_event_t e;
        while (fc_take_event(&e)) if (e.code == PV2_E_DISARMED && cause < 0) { cause = (int)e.arg; *at = now - t0; }
    }
    return cause;
}

static void test_disarm_causes(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A };
    uint32_t at = 0;
    /* app connected, no take-off: 10 s */
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 1000; heartbeat();
    CHECK(post(PV2_OP_ARM, 1, arm, 2, NULL).result == PV2_ACK_OK, "arm");
    int c = disarm_cause(12000, 1, &at);
    CHECK(c == PV2_DISARM_NO_TAKEOFF && at > FC_NO_TAKEOFF_MS && at <= FC_NO_TAKEOFF_MS + 8,
          "no take-off: cause %d after %u ms", c, (unsigned)at);
    /* app silent on the ground: 3 s */
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 30000; heartbeat();
    CHECK(post(PV2_OP_ARM, 2, arm, 2, NULL).result == PV2_ACK_OK, "arm");
    c = disarm_cause(5000, 0, &at);
    CHECK(c == PV2_DISARM_APP_LINK && at > FC_GROUND_DISARM_MS - 8 && at <= FC_GROUND_DISARM_MS + 8,
          "app silent: cause %d after %u ms", c, (unsigned)at);
    /* DISARM command */
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 60000; heartbeat();
    (void)post(PV2_OP_ARM, 3, arm, 2, NULL);
    (void)drain_events(0);
    CHECK(post(PV2_OP_DISARM, 4, NULL, 0, NULL).result == PV2_ACK_OK, "disarm");
    fc_event_t e; c = -1;
    while (fc_take_event(&e)) if (e.code == PV2_E_DISARMED) c = (int)e.arg;
    CHECK(c == PV2_DISARM_COMMAND, "command: cause %d", c);
    /* KILL */
    const uint8_t kill[4] = { 0x4B, 0x49, 0x4C, 0x4C };
    (void)post(PV2_OP_ARM, 5, arm, 2, NULL);
    (void)drain_events(0);
    (void)post(PV2_OP_KILL, 6, kill, 4, NULL);
    c = -1;
    while (fc_take_event(&e)) if (e.code == PV2_E_DISARMED) c = (int)e.arg;
    CHECK(c == PV2_DISARM_KILL, "kill: cause %d", c);
}

/* indoor model: baro + ToF + flow -> POS_HOLD after takeoff, slow landing below 1 m */
static void test_takeoff_tof(void)
{
    fc_setup(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF | PV2_S_FLOW);
    now = 1000; heartbeat();
    plant_t pl = { 0, 0, 0.40f, 0 };
    fc_vert_t v = { 1, 0, 0, 0, 1, 0, 1.0f, 80, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_res_t r = post(PV2_OP_ARM, 1, arm, 2, &v);
    const uint16_t alt = 150;
    r = post(PV2_OP_TAKEOFF, 2, &alt, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "takeoff indoor");
    fc_state_t s;
    for (int k = 0; k < 12000 / 4; ++k) {
        now += 4; if (k % 25 == 0) cockpit();
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(&pl, sp.thrust, sp.armed, 0.004f);
        v.h = pl.h; v.vz = pl.vz; v.a_up = pl.a;
        v.tof_h = pl.h; v.tof_ground = pl.h < 0.03f; v.tof_valid = !v.tof_ground; v.flow_usable = pl.h >= 0.08f;
        fc_service(now, 1, &v);
    }
    fc_snapshot(&s);
    {
        fc_setpoint_t sp; fc_setpoint(&sp);
        CHECK(sp.pos_hold, "position hold on flow at 1.5 m");
        CHECK(drain_events(PV2_E_FLOW_LOST) == 0, "no FLOW_LOST during the takeoff from the floor");
    }
    CHECK(s.mode == PV2_MODE_POS_HOLD && s.autom == PV2_AUTO_NONE, "POS_HOLD after takeoff with FLOW (mode %d)", s.mode);
    CHECK(fabsf(pl.h - 1.5f) < 0.1f, "holds 1.5 m (%.2f)", pl.h);
    r = post(PV2_OP_LAND, 3, NULL, 0, &v);
    float vmin_low = 0, vmin_high = 0;
    int landed = 0, flow_lost_land = 0, pos_hold_low = 0;
    for (int k = 0; k < 15000 / 4; ++k) {
        now += 4; if (k % 25 == 0) cockpit();
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(&pl, sp.thrust, sp.armed, 0.004f);
        v.h = pl.h; v.vz = pl.vz; v.a_up = pl.a;
        v.tof_h = pl.h; v.tof_ground = pl.h < 0.03f; v.tof_valid = !v.tof_ground; v.flow_usable = pl.h >= 0.08f;
        fc_service(now, 1, &v);
        if (pl.h < 0.8f && pl.h > 0.05f && pl.vz < vmin_low) vmin_low = pl.vz;
        if (pl.h > 1.1f && pl.vz < vmin_high) vmin_high = pl.vz;
        fc_event_t e; while (fc_take_event(&e)) { landed += (e.code == PV2_E_LANDED); flow_lost_land += (e.code == PV2_E_FLOW_LOST); }
        if (pl.h < 0.07f && pl.h > 0.0f && sp.pos_hold) pos_hold_low++;
    }
    CHECK(flow_lost_land == 0, "no FLOW_LOST while landing below 80 mm");
    CHECK(pos_hold_low == 0, "no position hold on flow below 80 mm");
    CHECK(vmin_high < -0.5f, "landSpeed 0.7 m/s above 1 m (%.2f)", vmin_high);
    CHECK(vmin_low > -0.4f, "0.3 m/s below 1 m with ToF (%.2f)", vmin_low);
    CHECK(landed == 1, "landed indoor");

    /* flow lost in POS_HOLD: ALT_HOLD + EVENT 25 (fsFlowLost = 0) */
    fc_setup(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF | PV2_S_FLOW);
    now = 1000; heartbeat();
    pl.h = 0; pl.vz = 0;
    v.flow_q = 80; v.h = 0; v.vz = 0; v.tof_ground = 1; v.tof_valid = 0;
    (void)post(PV2_OP_ARM, 4, arm, 2, &v);
    (void)post(PV2_OP_TAKEOFF, 5, NULL, 0, &v);
    int lost = 0;
    for (int k = 0; k < 12000 / 4; ++k) {
        now += 4; if (k % 25 == 0) cockpit();
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(&pl, sp.thrust, sp.armed, 0.004f);
        v.h = pl.h; v.vz = pl.vz; v.a_up = pl.a; v.tof_h = pl.h; v.tof_ground = pl.h < 0.03f; v.tof_valid = !v.tof_ground; v.flow_usable = pl.h >= 0.08f; v.flow_usable = pl.h >= 0.08f;
        if (k > 8000 / 4) v.flow_q = 10;
        fc_service(now, 1, &v);
        fc_event_t e; while (fc_take_event(&e)) lost += (e.code == PV2_E_FLOW_LOST);
    }
    fc_snapshot(&s);
    CHECK(lost == 1 && s.mode == PV2_MODE_ALT_HOLD && (s.failsafe & PV2_FS_FLOW), "flow lost -> ALT_HOLD");

    /* ceiling (gfCeiling 1 m indoor): takeoff to 1.5 m stops below 1 m, EVENT 23 arg 1 */
    fc_setup(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF);
    { uint8_t why; (void)params_set(31, 1.0f, &why); (void)params_set(34, 1.0f, &why); }   /* gfCeiling counts with the indoor rules only */
    now = 1000; heartbeat();
    pl.h = 0; pl.vz = 0;
    v.flow_q = 0xFF; v.h = 0; v.vz = 0; v.tof_ground = 0; v.tof_valid = 1; v.tof_h = 0;
    (void)post(PV2_OP_ARM, 6, arm, 2, &v);
    (void)post(PV2_OP_TAKEOFF, 7, &alt, 2, &v);
    float hmax = 0;
    for (int k = 0; k < 12000 / 4; ++k) {
        now += 4; if (k % 25 == 0) cockpit();
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(&pl, sp.thrust, sp.armed, 0.004f);
        v.h = pl.h; v.vz = pl.vz; v.a_up = pl.a; v.tof_h = pl.h;
        fc_service(now, 1, &v);
        if (pl.h > hmax) hmax = pl.h;
        fc_event_t e; while (fc_take_event(&e)) {}
    }
    CHECK(hmax < 1.05f, "below the ceiling (max %.2f)", hmax);
    /* the ToF dies: gfCeiling is measured from the floor that it saw last, and the drone lands */
    v.tof_valid = 0; v.tof_ground = 0; v.tof_h = 1.2f;       /* a stale reading */
    const int16_t up = 1000;
    { uint8_t why; (void)params_set(30, 5.0f, &why); }
    int32_t limit = -1; int tof_lost = 0;
    for (int k = 0; k < 9000 / 4; ++k) {
        now += 4; if (k % 10 == 0) { uint8_t b[9] = { 0 }; memcpy(b, &up, 2); cmd(PV2_OP_RC, 0, b, sizeof b); }
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(&pl, sp.thrust, sp.armed, 0.004f);
        v.h = pl.h; v.vz = pl.vz; v.a_up = pl.a;
        fc_service(now, 1, &v);
        if (pl.h > hmax) hmax = pl.h;
        fc_event_t e; while (fc_take_event(&e)) { if (e.code == PV2_E_GEOFENCE_BREACH) limit = e.arg; tof_lost += e.code == PV2_E_TOF_LOST; }
    }
    CHECK(hmax < 1.4f && limit == 1, "ToF lost, stick up: the ceiling stops it (%.2f m, EVENT 23 arg %d)", hmax, (int)limit);
    CHECK(pl.h < 0.05f && tof_lost == 1, "and landed (%.2f m, EVENT 54 %d times)", pl.h, tof_lost);
    /* the same drone outdoors: gfCeiling does not count, also with a ToF */
    fc_setup(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF);
    { uint8_t why; (void)params_set(31, 1.0f, &why); }
    heartbeat(); pl.h = 0; pl.vz = 0; v.h = v.vz = v.tof_h = 0; v.tof_valid = 1;
    (void)post(PV2_OP_ARM, 8, arm, 2, &v);
    (void)post(PV2_OP_TAKEOFF, 9, &alt, 2, &v);
    for (int k = 0; k < 8000 / 4; ++k) {
        now += 4; if (k % 25 == 0) cockpit();
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(&pl, sp.thrust, sp.armed, 0.004f);
        v.h = v.tof_h = pl.h; v.vz = pl.vz; v.a_up = pl.a;
        fc_service(now, 1, &v);
    }
    CHECK(pl.h > 1.3f, "outdoors: the takeoff height, not gfCeiling (%.2f m)", pl.h);
    params_defaults();
}

static void test_takeoff_rules(void)
{
    /* no altitude sensor: UNSUPPORTED / SENSOR_MISSING (bench without baro) */
    fc_setup(PV2_S_IMU);
    now = 1000; heartbeat();
    fc_vert_t v = { 0 };
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_res_t r = post(PV2_OP_ARM, 1, arm, 2, NULL);
    r = post(PV2_OP_TAKEOFF, 2, NULL, 0, NULL);
    CHECK(r.result == PV2_ACK_UNSUPPORTED && r.reason == PV2_R_SENSOR_MISSING, "takeoff without baro %d/%d", r.result, r.reason);
    /* MOTOR_TEST on a firmware without motor outputs (fc_setup: motors_built 0): UNSUPPORTED / MOTORS_DISABLED */
    {
        const uint8_t dis[2] = { 0, 0 };
        (void)post(PV2_OP_DISARM, 3, dis, 0, NULL);
        const uint8_t mt[5] = { 1, 8, 0xD0, 0x07, 0x50 };
        r = post(PV2_OP_MOTOR_TEST, 4, mt, 5, NULL);
        CHECK(r.result == PV2_ACK_UNSUPPORTED && r.reason == PV2_R_MOTORS_DISABLED, "motor test without outputs %d/%d",
              r.result, r.reason);
    }

    /* baro present, not armed: NOT_ARMED */
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 1000; heartbeat();
    v.valid = 1; v.cos_tilt = 1; v.flow_q = 0xFF;
    r = post(PV2_OP_TAKEOFF, 3, NULL, 0, &v);
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_NOT_ARMED, "takeoff not armed");

    /* no lift-off (motors not built / props off on the bench): aborted after 6 s */
    r = post(PV2_OP_ARM, 4, arm, 2, &v);
    r = post(PV2_OP_TAKEOFF, 5, NULL, 0, &v);
    CHECK(r.result == PV2_ACK_OK, "takeoff accepted");
    fc_state_t s;
    fc_snapshot(&s);
    CHECK(s.in_air && s.autom == PV2_AUTO_TAKEOFF, "in air during takeoff (as the simulator)");
    int aborted = 0;
    for (int k = 0; k < 7000 / 4; ++k) {
        now += 4; if (k % 25 == 0) heartbeat();
        fc_service(now, 1, &v);
        fc_event_t e; while (fc_take_event(&e)) aborted += (e.code == PV2_E_TAKEOFF_ABORTED);
    }
    fc_snapshot(&s);
    CHECK(aborted == 1 && !s.in_air && s.autom == PV2_AUTO_NONE && s.armed, "takeoff aborted, still armed on the ground");
    fc_setpoint_t sp; fc_setpoint(&sp);
    CHECK(sp.thrust < 0.01f, "idle thrust after abort in ANGLE (%.2f)", sp.thrust);
    /* the no-takeoff auto-disarm restarts at the abort */
    for (int k = 0; k < 11000 / 4; ++k) { now += 4; if (k % 25 == 0) heartbeat(); fc_service(now, 1, &v); }
    fc_snapshot(&s);
    CHECK(!s.armed, "auto-disarm 10 s after the abort");

    /* a repeated TAKEOFF while in the air: NOT_LANDED */
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 1000; heartbeat();
    r = post(PV2_OP_ARM, 6, arm, 2, &v);
    r = post(PV2_OP_TAKEOFF, 7, NULL, 0, &v);
    r = post(PV2_OP_TAKEOFF, 8, NULL, 0, &v);
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_NOT_LANDED, "second takeoff");
    /* ceiling: target clamped below gfMaxAlt */
    {
        uint8_t why;
        (void)params_set(31, 1.0f, &why);           /* gfCeiling, ToF models only: no effect here */
    }
}

/* The arrival times and the flight core share one clock. Up to 0.16.10 the BLE stamp came
 * from HAL_GetTick, ahead by the start-up time: silence read 0 until 'now' caught up. */
static void test_app_link_one_clock(void)
{
    const uint8_t hb[2] = { PV2_OP_HEARTBEAT, 0 };
    appl_reset();
    appl_on_cmd_write(hb, 2, 5000u);
    CHECK(appl_silence_ms(5300u, 0u) == 300u, "silence measured from the arrival");
    CHECK(appl_silence_ms(4999u, 0u) == 0u, "frame arrived just after 'now' was read: no silence");
    CHECK(appl_silence_ms(5000u - APPL_AHEAD_MAX_MS, 0u) == 0u &&
          appl_silence_ms(4999u - APPL_AHEAD_MAX_MS, 0u) == UINT32_MAX, "stamp from another clock: link lost, not silence 0");
    appl_on_cmd_write(hb, 2, 0xFFFFFFF0u);
    CHECK(appl_silence_ms(0x10u, 0u) == 32u, "silence across the wrap of the tick");
}

/* frames that are all 1 s late (app_time.h): armed they never count again, on the ground after 3 s */
static void test_app_link_late(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_state_t s;
    for (int armed = 0; armed <= 1; ++armed) {
        fc_setup(PV2_S_IMU);
        now = 50000; g_fc_dbg_in_air = (uint8_t)armed;
        cmd(PV2_OP_HEARTBEAT, 100u, NULL, 0);
        if (armed) (void)post(PV2_OP_ARM, 1, arm, 2, NULL);
        for (uint32_t t = 1000u; t < 5500u; t += 100u) {
            now = 50000u + t;
            cmd(PV2_OP_HEARTBEAT, (uint8_t)((100u + (t - 1000u) / 10u - 1u) % 255u + 1u), NULL, 0);
            fc_service(now, 1, NULL);
        }
        fc_snapshot(&s);
        CHECK(s.armed == armed, "armed %u", s.armed);
        CHECK(armed ? (s.silence_ms > 5000u && (s.failsafe & PV2_FS_APP_LINK)) : s.silence_ms < 200u, "armed %d: silence %u", armed, (unsigned)s.silence_ms);
    }
    g_fc_dbg_in_air = 0;
}

static void test_app_link_failsafe(void)
{
    /* in the air (takeoff to 1 m), then the app goes silent: BLE stalled or app closed */
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 1000; heartbeat();
    plant_t pl = { 0, 0, 0.42f, 0 };
    fc_vert_t v = { 1, 0, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    const uint8_t arm[2] = { 0xA5, 0x5A };
    (void)post(PV2_OP_ARM, 1, arm, 2, &v);
    (void)post(PV2_OP_TAKEOFF, 2, NULL, 0, &v);
    for (int k = 0; k < 8000 / 4; ++k) {
        now += 4; if (k % 25 == 0) heartbeat();
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(&pl, sp.thrust, sp.armed, 0.004f);
        v.h = pl.h; v.vz = pl.vz; v.a_up = pl.a;
        fc_service(now, 1, &v);
    }
    (void)drain_events(0);
    const uint32_t t0 = appl_last_ms();
    uint32_t t_short = 0, t_long = 0, t_land = 0;
    fc_state_t s;
    for (int k = 0; k < 20000 / 4; ++k) {
        now += 4;
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(&pl, sp.thrust, sp.armed, 0.004f);
        v.h = pl.h; v.vz = pl.vz; v.a_up = pl.a;
        fc_service(now, 1, &v);
        fc_snapshot(&s);
        if (!t_short && (s.failsafe & PV2_FS_APP_LINK)) t_short = now;
        fc_event_t e;
        while (fc_take_event(&e)) {
            if (e.code == PV2_E_FAILSAFE_APP_LINK) { t_long = now; CHECK(e.level == PV2_EV_ERROR, "event 20 ERROR"); }
            if (e.code == PV2_E_DISARMED) t_land = now;
        }
    }
    CHECK(t_short - t0 > FC_FS_SHORT_MS && t_short - t0 <= FC_FS_SHORT_MS + 8, "short failsafe at 1 s (%u)", (unsigned)(t_short - t0));
    CHECK(t_long - t0 > 5000 && t_long - t0 <= 5008, "long failsafe at fsHoverTime = 5 s (%u)", (unsigned)(t_long - t0));
    CHECK(t_land && !s.armed && pl.h < 0.01f, "lands by itself and disarms (h %.2f)", pl.h);

    /* GAP disconnect: the failsafe starts earlier, never later */
    fc_setup(PV2_S_IMU);
    now = 50000; heartbeat();
    g_fc_dbg_in_air = 1;
    (void)post(PV2_OP_ARM, 1, arm, 2, NULL);
    fc_service(now, 1, NULL);
    appl_on_disconnect();
    now += 8; fc_service(now, 1, NULL);
    fc_snapshot(&s);
    CHECK(s.failsafe & PV2_FS_APP_LINK, "disconnect -> short failsafe at once");
    g_fc_dbg_in_air = 0;
}


/* ------------------------------------------------------------ manual collective (HANDOVER_FW §6, §7) */
static void rc(int16_t thr, int16_t yaw, int16_t pitch, int16_t roll)
{
    uint8_t b[9];
    memcpy(&b[0], &thr, 2); memcpy(&b[2], &yaw, 2); memcpy(&b[4], &pitch, 2); memcpy(&b[6], &roll, 2); b[8] = 0;
    cmd(PV2_OP_RC, 0, b, sizeof b);
}

/* runs the core with the plant for ms; thr != INT16_MIN: RC at 25 Hz, else heartbeats only */
static void run_plant(plant_t *pl, fc_vert_t *v, uint32_t ms, int16_t thr)
{
    for (uint32_t k = 0; k < ms / 4; ++k) {
        now += 4;
        if (k % 10 == 0) { if (thr != INT16_MIN) rc(thr, 0, 0, 0); else heartbeat(); }
        fc_setpoint_t sp; fc_setpoint(&sp);
        if (pl) { plant_step(pl, sp.thrust, sp.armed, 0.004f); v->h = pl->h; v->vz = pl->vz; v->a_up = pl->a; }
        fc_service(now, 1, v);
    }
}

/* maxHSpeed: 2 m/s at most with the indoor rules, whatever sensors are fitted */
static void test_speed_cap(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A }, pos = PV2_MODE_POS_HOLD;
    for (int area = 1; area <= 2; ++area) {
        fc_setup(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF | PV2_S_FLOW);
        uint8_t why; (void)params_set(34, (float)area, &why); (void)params_set(7, 8.0f, &why);
        now += 1000; heartbeat();
        fc_vert_t v; memset(&v, 0, sizeof v);
        v.valid = 1; v.cos_tilt = 1; v.v_cell = 4.0f; v.flow_q = 80; v.flow_usable = 1; v.tof_valid = 1; v.h = v.tof_h = 1.0f;
        (void)post(PV2_OP_ARM, 1, arm, 2, &v);
        g_fc_dbg_in_air = 1;
        (void)post(PV2_OP_SET_MODE, 2, &pos, 1, &v);
        for (int k = 0; k < 20; ++k) { now += 4; rc(0, 0, 1000, 0); fc_service(now, 1, &v); }
        ctl_ref_t r; ctl_get_ref(&r);
        CHECK(r.horiz == CTL_H_VELOCITY && fabsf(r.vel_sp[0] - (area == 1 ? 2.0f : 8.0f)) < 0.01f, "flightArea %d: full stick asks %.1f m/s", area, r.vel_sp[0]);
        g_fc_dbg_in_air = 0;
    }
    fc_setup(0);
}

/* ------------------------------------------------------------ horizontal position hold: the two flags */
static int s_inv_bad;                 /* steps with pos_hold and not alt_ctrl */
static void run_pos(plant_t *pl, fc_vert_t *v, uint32_t ms, int16_t thr, int16_t pitch, int16_t roll)
{
    for (uint32_t k = 0; k < ms / 4; ++k) {
        now += 4;
        if (k % 10 == 0) rc(thr, 0, pitch, roll);
        fc_setpoint_t sp; fc_setpoint(&sp);
        plant_step(pl, sp.thrust, sp.armed, 0.004f); v->h = pl->h; v->vz = pl->vz; v->a_up = pl->a;
        v->tof_valid = 1u; v->tof_h = pl->h; v->tof_ground = (uint8_t)(pl->h < 0.02f);
        fc_service(now, 1, v);
        fc_setpoint(&sp);
        if (sp.pos_hold && !sp.alt_ctrl) s_inv_bad++;
    }
}

static void test_pos_hold_flags(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_setpoint_t sp; fc_res_t r;
    fc_setup(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF | PV2_S_FLOW);
    now = 1000;
    s_inv_bad = 0;
    plant_t pl = { 0, 0, 0.42f, 0 };
    fc_vert_t v = { 1, 0, 0, 1, 1, 0, 1.0f, 80, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    (void)post(PV2_OP_SET_MODE, 1, (const uint8_t[1]){ PV2_MODE_ANGLE }, 1, &v);
    run_pos(&pl, &v, 200, -1000, 0, 0);
    r = post(PV2_OP_ARM, 2, arm, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "arm (%u/%u)", r.result, r.reason);
    r = post(PV2_OP_TAKEOFF, 3, NULL, 0, &v);
    CHECK(r.result == PV2_ACK_OK, "takeoff");
    /* TAKEOFF with the flow usable and drifting forward: the position loop brakes (nose up) */
    run_pos(&pl, &v, 1500, 0, 0, 0);
    v.flow_usable = 1u; v.vel_b[0] = 0.4f;
    run_pos(&pl, &v, 100, 0, 0, 0);
    fc_setpoint(&sp);
    CHECK(sp.pos_hold && sp.alt_ctrl && sp.pitch < -0.01f, "TAKEOFF with flow: position held, brakes a forward drift (pitch %.3f)", sp.pitch);
    v.vel_b[0] = 0.0f;
    run_pos(&pl, &v, 10000, 0, 0, 0);
    fc_setpoint(&sp);
    CHECK(sp.autom == PV2_AUTO_NONE && sp.mode == PV2_MODE_POS_HOLD && sp.pos_hold, "after TAKEOFF: POS_HOLD with the flow");
    /* ANGLE, pilot: no position loop, roll / pitch from the sticks */
    (void)post(PV2_OP_SET_MODE, 7, (const uint8_t[1]){ PV2_MODE_ANGLE }, 1, &v);
    run_pos(&pl, &v, 200, 0, 0, 300);
    fc_setpoint(&sp);
    CHECK(sp.autom == PV2_AUTO_NONE && !sp.pos_hold && sp.alt_ctrl == 0 && sp.roll > 0.1f,
          "ANGLE: sticks give the angles (pos_hold %u, roll %.3f)", sp.pos_hold, sp.roll);
    /* POS_HOLD: stick forward = forward velocity asked (nose down while slower than asked) */
    r = post(PV2_OP_SET_MODE, 4, (const uint8_t[1]){ PV2_MODE_POS_HOLD }, 1, &v);
    CHECK(r.result == PV2_ACK_OK, "POS_HOLD accepted");
    run_pos(&pl, &v, 200, 0, 500, 0);
    fc_setpoint(&sp);
    CHECK(sp.pos_hold && sp.alt_ctrl && sp.pitch > 0.05f && fabsf(sp.roll) < 0.01f,
          "POS_HOLD, stick forward: pitch %.3f roll %.3f from the velocity loop", sp.pitch, sp.roll);
    /* sticks centred while moving: brakes */
    v.vel_b[1] = 0.5f;
    run_pos(&pl, &v, 200, 0, 0, 0);
    fc_setpoint(&sp);
    CHECK(sp.pos_hold && sp.roll > 0.02f, "drifting left with centred sticks: roll right to brake (%.3f)", sp.roll);
    /* the flow not usable (below its range, or lost): angles from the sticks, level when centred */
    v.flow_usable = 0u;
    run_pos(&pl, &v, 100, 0, 0, 0);
    fc_setpoint(&sp);
    CHECK(!sp.pos_hold && sp.alt_ctrl && fabsf(sp.roll) < 1e-4f && fabsf(sp.pitch) < 1e-4f,
          "no flow: pos_hold off, altitude loop on, level");
    /* ALT_HOLD: altitude loop only */
    v.flow_usable = 1u; v.vel_b[1] = 0.0f;
    (void)post(PV2_OP_SET_MODE, 5, (const uint8_t[1]){ PV2_MODE_ALT_HOLD }, 1, &v);
    run_pos(&pl, &v, 100, 0, 0, 0);
    fc_setpoint(&sp);
    CHECK(!sp.pos_hold && sp.alt_ctrl, "ALT_HOLD: alt_ctrl only");
    /* LAND holds the position too */
    (void)post(PV2_OP_LAND, 6, NULL, 0, &v);
    run_pos(&pl, &v, 300, 0, 0, 0);
    fc_setpoint(&sp);
    CHECK(sp.autom == PV2_AUTO_LAND && sp.pos_hold && sp.alt_ctrl, "LAND: position held while descending");
    run_pos(&pl, &v, 8000, 0, 0, 0);
    fc_setpoint(&sp);
    CHECK(!sp.pos_hold, "on the ground: no position loop");
    CHECK(s_inv_bad == 0, "pos_hold implies alt_ctrl at every step (%d violations)", s_inv_bad);
}

static void test_manual_collective(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_state_t s; fc_setpoint_t sp; fc_res_t r;

    /* 1. stale RC on the ground: a stick left up never lifts the drone off */
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 1000;
    plant_t pl = { 0, 0, 0.42f, 0 };
    fc_vert_t v = { 1, 0, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    run_plant(&pl, &v, 200, 800);                       /* cockpit closed with the throttle high */
    run_plant(&pl, &v, 600, INT16_MIN);                 /* RC older than 0.5 s: slide-to-arm allowed */
    r = post(PV2_OP_ARM, 1, arm, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "slide-to-arm with an old RC %d/%d", r.result, r.reason);
    run_plant(&pl, &v, 2000, INT16_MIN);
    fc_setpoint(&sp); fc_snapshot(&s);
    CHECK(sp.thrust < 0.01f && !s.in_air && pl.h < 0.01f, "stale RC on the ground: idle (thrust %.2f)", sp.thrust);

    /* 6. takeoff in ALT_HOLD learns the hover; ANGLE with the stick at the centre holds it */
    run_plant(&pl, &v, 100, 0);
    r = post(PV2_OP_TAKEOFF, 2, NULL, 0, &v);
    CHECK(r.result == PV2_ACK_OK, "takeoff");
    run_plant(&pl, &v, 12000, 0);
    fc_snapshot(&s);
    CHECK(fabsf(s.hover - 0.42f) < 0.03f, "hover learned in ALT_HOLD (%.3f, plant 0.42)", s.hover);
    fc_setpoint(&sp);
    const float thr_hold = sp.thrust;
    uint8_t m = PV2_MODE_ANGLE;
    r = post(PV2_OP_SET_MODE, 3, &m, 1, &v);
    fc_setpoint(&sp);
    CHECK(r.result == PV2_ACK_OK && fabsf(sp.thrust - thr_hold) < 0.03f, "ALT_HOLD -> ANGLE: no thrust jump (%.3f -> %.3f)", thr_hold, sp.thrust);
    const float h0 = pl.h;
    run_plant(&pl, &v, 3000, 0);
    CHECK(fabsf(pl.h - h0) < 0.4f, "ANGLE, centre stick = hover (%.2f -> %.2f m)", h0, pl.h);
    m = PV2_MODE_ALT_HOLD;
    (void)post(PV2_OP_SET_MODE, 4, &m, 1, &v);
    fc_setpoint(&sp);
    CHECK(fabsf(sp.thrust - s.hover) < 0.05f, "ANGLE -> ALT_HOLD: starts from the hover (%.3f)", sp.thrust);
    m = PV2_MODE_ANGLE;
    (void)post(PV2_OP_SET_MODE, 5, &m, 1, &v);

    /* 2. HOLD in ANGLE with the throttle off the centre: not cancelled; a 30 % change cancels it */
    run_plant(&pl, &v, 500, 200);
    (void)post(PV2_OP_HOLD, 6, NULL, 0, &v);
    run_plant(&pl, &v, 1000, 200);
    fc_snapshot(&s);
    CHECK(s.autom == PV2_AUTO_HOLD, "HOLD kept with the collective stick at +20 %% (auto %d)", s.autom);
    run_plant(&pl, &v, 200, 600);
    fc_snapshot(&s);
    CHECK(s.autom == PV2_AUTO_NONE, "HOLD cancelled by +40 %% throttle (auto %d)", s.autom);

    /* 4. full stick in ANGLE far from the ceiling (30 m): collective 1.0. The geofence limiter used to cap it at the
     *    vertical loop's thr_max 0.95 whenever in the air (#95, E7: 0.94 at full throttle) */
    run_plant(&pl, &v, 100, 1000);
    fc_setpoint(&sp);
    CHECK(sp.thrust > 0.999f, "ANGLE full stick far from the ceiling: collective 1.0 (%.3f)", sp.thrust);
    run_plant(&pl, &v, 1500, 0);

    /* 5. geofence in ANGLE: full collective does not climb above gfMaxAlt */
    { uint8_t why; (void)params_set(30, 5.0f, &why); }
    (void)drain_events(0);
    float hmax = 0;
    for (int k = 0; k < 40; ++k) { run_plant(&pl, &v, 250, 1000); if (pl.h > hmax) hmax = pl.h; }
    CHECK(hmax < 5.6f, "ANGLE stays below the 5 m ceiling (max %.2f)", hmax);
    CHECK(drain_events(PV2_E_GEOFENCE_BREACH) == 1, "EVENT 23 once");
    { uint8_t why; (void)params_set(30, 30.0f, &why); }

    /* 3. LAND in ANGLE with the stick at the centre: idle after the touchdown, no second lift-off */
    run_plant(&pl, &v, 3000, 0);
    (void)post(PV2_OP_LAND, 7, NULL, 0, &v);
    uint32_t t_td = 0; float h_after = 0;
    for (int k = 0; k < 2000 && s.armed; ++k) {
        run_plant(&pl, &v, 8, 0);
        fc_snapshot(&s);
        if (!t_td && s.landed) t_td = now;
        if (t_td) { fc_setpoint(&sp); if (s.armed) CHECK(sp.thrust < 0.01f, "idle after touchdown (%.2f)", sp.thrust); if (pl.h > h_after) h_after = pl.h; }
    }
    CHECK(t_td && !s.armed && h_after < 0.05f, "landed, stayed down, auto-disarmed (h %.2f)", h_after);

    /* 3b. a manual landing (stick at the bottom) releases the idle: a new take-off is possible */
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 100000; pl = (plant_t){ 0, 0, 0.42f, 0 }; v.h = 0; v.vz = 0;
    run_plant(&pl, &v, 100, -1000);
    (void)post(PV2_OP_ARM, 1, arm, 2, &v);
    run_plant(&pl, &v, 1500, 300);
    fc_snapshot(&s);
    CHECK(s.in_air && pl.h > 0.3f, "ANGLE manual lift-off (h %.2f)", pl.h);
    run_plant(&pl, &v, 4000, -1000);
    fc_snapshot(&s);
    CHECK(!s.in_air && s.landed && !s.land_idle, "manual touchdown, stick at the bottom: idle released");
    run_plant(&pl, &v, 800, 300);
    fc_snapshot(&s);
    CHECK(s.in_air, "re-take-off before the auto-disarm");
}

/* 4. no altitude estimate: in air from the collective, failsafe LAND open loop */
static void test_no_alt_estimate(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_state_t s; fc_setpoint_t sp;
    fc_setup(PV2_S_IMU);
    now = 1000;
    run_plant(NULL, NULL, 100, -1000);
    fc_res_t r = post(PV2_OP_ARM, 1, arm, 2, NULL);
    CHECK(r.result == PV2_ACK_OK, "arm without baro");
    for (uint32_t k = 0; k < 12000 / 4; ++k) { now += 4; if (k % 10 == 0) rc(200, 0, 0, 0); fc_service(now, 1, NULL); }
    fc_snapshot(&s);
    CHECK(s.armed && s.in_air && s.air_by_thrust, "in air from the collective, no 10 s auto-disarm in flight");

    /* app silent: HOLD (open-loop hover), then the long action LAND (RTH without GNSS) */
    float thr_hold = -1, thr_land_end = -1; uint32_t t_dis = 0;
    const uint32_t t0 = now;
    for (uint32_t k = 0; k < 30000 / 4; ++k) {
        now += 4; fc_service(now, 1, NULL);
        fc_snapshot(&s); fc_setpoint(&sp);
        if (now - t0 == 2000) thr_hold = sp.thrust;
        if (now - t0 == 3000 + 5000) thr_land_end = sp.thrust;
        if (!s.armed && !t_dis) t_dis = now;
    }
    /* no altitude estimate: no update, the hover in use is the seed, parameter hoverThr (0.42 here) */
    CHECK(fabsf(thr_hold - 0.42f) < 0.01f, "short failsafe: hover collective (%.3f)", thr_hold);
    CHECK(fabsf(thr_land_end - FC_LAND_OL_K * 0.42f) < 0.01f, "open-loop LAND at 0.85 x hover (%.3f)", thr_land_end);
    /* touchdown FC_LAND_OL_MS after the start of LAND; on the ground with the app silent (> 3 s) the disarm is immediate */
    CHECK(t_dis && t_dis - t0 > 2900 + FC_LAND_OL_MS && t_dis - t0 < 3000 + FC_LAND_OL_MS + 2100, "touchdown after the open-loop LAND, disarm (%u ms)", (unsigned)(t_dis - t0));

    /* manual touchdown without an estimate: stick at the bottom for 1 s */
    fc_setup(PV2_S_IMU);
    now = 100000;
    run_plant(NULL, NULL, 100, -1000);
    (void)post(PV2_OP_ARM, 1, arm, 2, NULL);
    run_plant(NULL, NULL, 1000, 200);
    run_plant(NULL, NULL, 1200, -1000);
    fc_snapshot(&s);
    CHECK(!s.in_air && s.landed, "manual touchdown without an altitude estimate");
}


/* ------------------------------------------------------------ phase 3 glue: ctrl_loop.c with the flight core */
static void ctrl_steps(int n960, const float q[4], const float gyro[3])
{
    for (int k = 0; k < n960; ++k) {
        if (k % 4 == 0) { ctrl_att_in_t a; memcpy(a.q, q, sizeof a.q); a.dt = 1.0f / 240.0f; a.step = (uint32_t)k; ctrl_attitude_step(&a); }
        ctrl_rate_in_t r; memcpy(r.gyro, gyro, sizeof r.gyro); r.dt = 1.0f / 960.0f; r.step = (uint32_t)k; ctrl_rate_step(&r);
    }
}
/* #28 item 4 on the bench: a baro that is there but "not valid" (g_fc_dbg_no_alt) gives the rules of no estimate */
static void test_dbg_no_alt(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_state_t s; fc_setpoint_t sp;
    fc_vert_t v; memset(&v, 0, sizeof v); v.valid = 1u;      /* the estimator still runs: h = 0, vz = 0 */
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    g_fc_dbg_no_alt = 1u;
    now = 200000;
    run_plant(NULL, &v, 100, -1000);
    fc_res_t r = post(PV2_OP_ARM, 1, arm, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "dbg_no_alt: arm");
    run_plant(NULL, &v, 12000, 200);
    fc_snapshot(&s);
    CHECK(s.armed && s.in_air && s.air_by_thrust, "dbg_no_alt: in air from the collective, no 10 s auto-disarm");
    float thr_land_end = -1; uint32_t t_dis = 0; const uint32_t t0 = now;
    for (uint32_t k = 0; k < 30000 / 4; ++k) {
        now += 4; fc_service(now, 1, &v);
        fc_snapshot(&s); fc_setpoint(&sp);
        if (now - t0 == 3000 + 5000) thr_land_end = sp.thrust;
        if (!s.armed && !t_dis) t_dis = now;
    }
    CHECK(fabsf(thr_land_end - FC_LAND_OL_K * 0.42f) < 0.01f, "dbg_no_alt: open-loop LAND (%.3f)", thr_land_end);
    CHECK(t_dis && t_dis - t0 > 2900 + FC_LAND_OL_MS, "dbg_no_alt: touchdown after the open-loop LAND (%u ms)", (unsigned)(t_dis - t0));
    g_fc_dbg_no_alt = 0u;
}

static void test_ctrl_loop(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A };
    const float q0[4] = { 1, 0, 0, 0 }, g0[3] = { 0, 0, 0 };
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    ctrl_init();
    now = 1000;
    fc_vert_t v = { 1, 0, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    run_plant(NULL, &v, 100, -1000);
    ctrl_steps(48, q0, g0);
    CHECK(ctrl_motor_pct(0) == 0 && !ctrl_service(now), "disarmed: no motor output");
    fc_res_t r = post(PV2_OP_ARM, 1, arm, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "arm");
    ctrl_steps(48, q0, g0);
    const uint8_t idle = (uint8_t)(mixer_curve_inv(0.05f, 1.0f) * 100.0f + 0.5f);
    int same = 1;
    for (uint8_t i = 0; i < 4; ++i) same &= (ctrl_motor_pct(i) == idle);
    CHECK(same, "armed on the ground: every motor at idle (%u %%, expected %u %%)", ctrl_motor_pct(0), idle);
    /* tilted on the ground at idle: no torque, the motors stay equal */
    const float qt[4] = { 0.9962f, 0.0872f, 0, 0 };          /* 10 deg roll */
    ctrl_steps(480, qt, g0);
    same = 1;
    for (uint8_t i = 0; i < 4; ++i) same &= (ctrl_motor_pct(i) == idle);
    CHECK(same, "armed on a slope at idle: no differential thrust");
    /* the control loop hands motorMax to the mixer: full stick in ANGLE */
    {
        const uint8_t ang = PV2_MODE_ANGLE; uint8_t why;
        (void)params_set(82, 0.60f, &why);
        CHECK(post(PV2_OP_SET_MODE, 2, &ang, 1, &v).result == PV2_ACK_OK, "ANGLE");
        run_plant(NULL, &v, 200, 1000);
        ctrl_steps(480, q0, g0);
        CHECK(ctrl_motor_pct(0) == 60u && ctrl_motor_pct(2) == 60u, "full stick: every motor at motorMax (%u %%)", ctrl_motor_pct(0));
        run_plant(NULL, &v, 200, -1000);
        (void)params_set(82, 1.0f, &why);
    }
    /* the rate loop stops (IMU / estimator stalled) while armed: motors off after CTRL_STALL_MS */
    uint8_t st = 0;
    for (int k = 0; k < 20; ++k) { now += 4; fc_service(now, 1, &v); st = ctrl_service(now); }
    CHECK(st && ctrl_motor_pct(0) == 0, "rate loop stalled 80 ms while armed: motors off");
    ctrl_steps(4, q0, g0);
    now += 4;
    CHECK(!ctrl_service(now), "rate loop back: no longer stalled");
    /* disarm: outputs back to 0 */
    (void)post(PV2_OP_DISARM, 2, NULL, 0, &v);
    ctrl_steps(8, q0, g0);
    CHECK(ctrl_motor_pct(0) == 0, "disarmed: outputs 0");
    /* yaw stick right = clockwise = negative FLU rate */
    fc_setpoint_t sp;
    (void)post(PV2_OP_ARM, 3, arm, 2, &v);
    rc(-1000, 500, 0, 0); now += 4; fc_service(now, 1, &v);
    fc_setpoint(&sp);
    CHECK(sp.yaw_rate < 0.0f, "yaw stick right -> negative (clockwise) FLU yaw rate (%.3f)", sp.yaw_rate);
    (void)post(PV2_OP_DISARM, 4, NULL, 0, &v);
}


/* ------------------------------------------------------------ RC radio: arbitration and failsafe (input_arb.c, radio_fs.c) */
static uint16_t s_aux2 = 1500, s_aux3 = 1500;      /* AUX2 (mode switch), AUX3 (KILL switch) sent by radio_send() */
static void radio_send(int16_t thr, int16_t yaw, int16_t pitch, int16_t roll, uint16_t aux1)
{
    /* AETR: ch1 roll, ch2 pitch, ch3 throttle, ch4 yaw, ch5 AUX1; us -> CRSF 11-bit (us = v * 5/8 + 880) */
    uint16_t us[16];
    for (int c = 0; c < 16; ++c) us[c] = 1500;
    us[0] = (uint16_t)(1500 + roll / 2); us[1] = (uint16_t)(1500 + pitch / 2);
    us[2] = (uint16_t)(1000 + (thr + 1000) / 2); us[3] = (uint16_t)(1500 + yaw / 2); us[4] = aux1; us[5] = s_aux2; us[6] = s_aux3;
    uint8_t f[26] = { CRSF_ADDR_FC, 24, CRSF_T_RC_CHANNELS };
    memset(&f[3], 0, 22);
    uint32_t bit = 0;
    for (int c = 0; c < 16; ++c) {
        const uint16_t v = (uint16_t)(((uint32_t)(us[c] - 880u) * 8u + 4u) / 5u);
        for (int k = 0; k < 11; ++k, ++bit) if (v & (1u << k)) f[3 + bit / 8u] |= (uint8_t)(1u << (bit % 8u));
    }
    f[25] = rc_crsf_crc8(&f[2], 23);
    rc_input_feed(f, 26, now);
}

/* ms of flight core with the radio sending (aux1 0: radio silent) and the app sending heartbeats (app 0: silent) */
static void radio_run(uint32_t ms, int16_t thr, int16_t roll, uint16_t aux1, int app, const fc_vert_t *v)
{
    for (uint32_t k = 0; k < ms / 4u; ++k) {
        now += 4;
        if (aux1 && k % 2 == 0) radio_send(thr, 0, 0, roll, aux1);
        if (app && k % 25 == 0) heartbeat();
        rc_input_service(now);
        fc_service(now, 1, v);
    }
}

static int count_events(uint16_t code, int *level)
{
    fc_event_t e; int n = 0;
    while (fc_take_event(&e)) if (e.code == code) { n++; if (level) *level = e.level; }
    return n;
}

static void test_radio(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_state_t s; fc_setpoint_t sp; fc_res_t r;
    fc_setup(PV2_S_IMU);
    rc_input_init(); (void)rc_input_configure(RC_PROTO_CRSF, RC_MAP_AETR);
    now = 1000;
    fc_vert_t v = { 0 };
    /* 1. a radio at rest (throttle bottom, sticks centred, arm switch off): the app flies */
    radio_run(500, -1000, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(s.input == PV2_INPUT_APP, "radio at rest: the app has control (input %u)", s.input);
    r = post(PV2_OP_ARM, 1, arm, 2, NULL);
    CHECK(r.result == PV2_ACK_OK, "app ARM with an idle radio");
    (void)drain_events(0);
    /* 2. the pilot uses the radio: it takes control, EVENT 43 once, the sticks come from it */
    g_fc_dbg_in_air = 1;
    radio_run(300, -200, 500, 1000, 1, NULL);
    fc_snapshot(&s); fc_setpoint(&sp);
    int lvl = -1;
    CHECK(s.input == PV2_INPUT_ELRS && count_events(PV2_E_RADIO_OVERRIDE, &lvl) == 1 && lvl == PV2_EV_WARN, "radio stick moved: radio in control, EVENT 43 WARN once");
    CHECK(sp.roll > 0.1f, "radio roll right -> roll setpoint %.3f rad", sp.roll);
    /* 4. in the air, the radio link is lost; the app is silent too: only the radio failsafe acts */
    radio_run(200, -200, 0, 1000, 1, NULL);
    (void)drain_events(0);
    radio_run(1500, 0, 0, 0, 0, NULL);                       /* both silent */
    fc_snapshot(&s);
    lvl = -1;
    CHECK((s.failsafe & PV2_FS_RADIO) && !(s.failsafe & PV2_FS_APP_LINK) && s.autom == PV2_AUTO_LAND,
          "radio lost 1.5 s in the air: FS RADIO, fsRadio RTH -> LAND without GNSS (fs %02X auto %u)", s.failsafe, s.autom);
    CHECK(count_events(PV2_E_FAILSAFE_RADIO, &lvl) == 1 && lvl == PV2_EV_ERROR, "EVENT 21 ERROR once");
    /* 5. fsRadio = hover: the link back gives the control back */
    (void)post(PV2_OP_SET_MODE, 4, (const uint8_t[1]){ PV2_MODE_ANGLE }, 1, NULL);   /* the pilot cancels the LAND */
    { uint8_t why; (void)params_set(12, 0.0f, &why); }
    radio_run(300, -200, 0, 1000, 1, NULL);
    radio_run(1200, 0, 0, 0, 1, NULL);
    fc_snapshot(&s);
    CHECK(s.autom == PV2_AUTO_HOLD && (s.failsafe & PV2_FS_RADIO), "fsRadio hover: HOLD");
    radio_run(200, -200, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(s.autom == PV2_AUTO_NONE && !(s.failsafe & PV2_FS_RADIO), "radio back: control back to the pilot");
    /* 6. on the ground, armed, radio lost 3 s: disarm */
    g_fc_dbg_in_air = 0;
    radio_run(100, -1000, 0, 1000, 1, NULL);
    radio_run(3200, 0, 0, 0, 1, NULL);
    fc_snapshot(&s);
    CHECK(!s.armed, "armed on the ground, radio lost 3 s: disarmed");
    /* 3. the radio still has control (disarmed, not idle long enough): app ARM refused */
    radio_run(100, -1000, 0, 1800, 1, NULL);                   /* arm switch on */
    r = post(PV2_OP_ARM, 3, arm, 2, NULL);
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_RADIO_OVERRIDE, "app ARM refused while the radio has control (%u/%u)", r.result, r.reason);
    /* 7. disarmed, the radio idle for 1 s: control back to the app */
    radio_run(1200, -1000, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(s.input == PV2_INPUT_APP, "disarmed and the radio idle 1 s: the app has control again (input %u)", s.input);
    { uint8_t why; (void)params_set(12, 2.0f, &why); }
    rc_input_init();
    (void)v;
}

/* indoors with the radio in control: the 1 s landing of the app link does not act, fsRadio does, as outdoors; a LAND
 * ordered by the app is not replaced by the radio failsafe either */
static void test_radio_indoor(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A }, angle = PV2_MODE_ANGLE;
    fc_state_t s; fc_res_t r; uint8_t why;
    for (int land = 0; land < 2; ++land) {
        fc_setup(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF);
        (void)params_set(34, 1.0f, &why); (void)params_set(12, 0.0f, &why);       /* indoors, fsRadio = hover */
        rc_input_init(); (void)rc_input_configure(RC_PROTO_CRSF, RC_MAP_AETR);
        now += 1000;
        fc_vert_t v; memset(&v, 0, sizeof v);
        v.valid = 1; v.cos_tilt = 1; v.v_cell = 4.0f; v.flow_q = 0xFF; v.tof_valid = 1; v.h = v.tof_h = 1.0f;
        radio_run(500, -1000, 0, 1000, 1, &v);
        r = post(PV2_OP_ARM, 1, arm, 2, &v);
        CHECK(r.result == PV2_ACK_OK, "indoors: ARM %d/%d", r.result, r.reason);
        g_fc_dbg_in_air = 1;
        radio_run(300, 0, 500, 1000, 1, &v);
        radio_run(4000, 0, 0, 1000, 0, &v);                                       /* the app is silent, the radio flies */
        fc_snapshot(&s);
        CHECK(s.input == PV2_INPUT_ELRS && s.autom == PV2_AUTO_NONE && !(s.failsafe & PV2_FS_APP_LINK), "radio in control: 4 s without the app, nothing happens (auto %u)", s.autom);
        if (land) {
            r = post(PV2_OP_LAND, 2, NULL, 0, &v); CHECK(r.result == PV2_ACK_OK, "LAND of the app");
            radio_run(300, 0, 500, 1000, 1, &v);
            fc_snapshot(&s); CHECK(s.autom == PV2_AUTO_LAND, "the radio sticks do not end it (auto %u)", s.autom);
        }
        radio_run(1500, 0, 0, 0, 0, &v);
        fc_snapshot(&s);
        CHECK((s.failsafe & PV2_FS_RADIO) && s.autom == (land ? PV2_AUTO_LAND : PV2_AUTO_HOLD), "radio lost: %s (auto %u)", land ? "the LAND goes on" : "fsRadio = hover", s.autom);
        radio_run(300, 0, 0, 1000, 1, &v);
        r = post(PV2_OP_SET_MODE, 3, &angle, 1, &v); fc_snapshot(&s);
        CHECK(r.result == PV2_ACK_OK && s.autom == PV2_AUTO_NONE, "SET_MODE ends it (auto %u)", s.autom);
        g_fc_dbg_in_air = 0;
    }
    (void)params_set(12, 2.0f, &why);
    rc_input_init();
    fc_setup(0);
}

/* a failsafe hover ends by itself: fsHoverTime after the last frame the drone lands, or returns if it can */
static void test_hover_timeout(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A };
    fc_state_t s; uint8_t why;
    CHECK(params_set(11, 0.0f, &why) != PV2_ACK_OK, "fsAppLong = hover does not exist any more");
    { float v[PARAM_COUNT]; params_defaults(); params_get_all(v); v[P_FS_APP_LONG] = 0.0f; params_load(v, PARAM_COUNT);
      CHECK(PARAM(P_FS_APP_LONG) == 2.0f, "fsAppLong = 0 saved by an older firmware: default"); }
    CHECK(ht_then(PV2_AUTO_HOLD) == PV2_AUTO_LAND && ht_then(PV2_AUTO_RTH) == PV2_AUTO_RTH && ht_over(2001, 2.0f) && !ht_over(2000, 2.0f) && ht_over(0, NAN), "hover_timeout.c");
    /* radio: 0 the app link is lost, 1 the radio is lost; run: 0 nothing, 1 the pilot had ordered HOLD, 2 LAND */
    for (int radio = 0; radio < 2; ++radio) for (int run = 0; run < 3; ++run) for (int lim = 2; lim <= 30; lim += 7) {
        fc_setup(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF);
        (void)params_set(34, radio ? 1.0f : 2.0f, &why);                 /* the radio case indoors, where only fsRadio counts */
        (void)params_set(10, 0.0f, &why); (void)params_set(11, 1.0f, &why); (void)params_set(12, 0.0f, &why);
        CHECK(params_set(15, (float)lim, &why) == PV2_ACK_OK, "fsHoverTime %d", lim);
        rc_input_init(); (void)rc_input_configure(RC_PROTO_CRSF, RC_MAP_AETR);
        now += 1000;
        fc_vert_t v; memset(&v, 0, sizeof v);
        v.valid = 1; v.cos_tilt = 1; v.v_cell = 4.0f; v.flow_q = 0xFF; v.tof_valid = 1; v.h = v.tof_h = 1.0f;
        radio_run(500, -1000, 0, radio ? 1000 : 0, 1, &v);
        (void)post(PV2_OP_ARM, 1, arm, 2, &v);
        g_fc_dbg_in_air = 1;
        if (radio) radio_run(300, 0, 500, 1000, 1, &v);
        if (radio) radio_run(100, 0, 0, 1000, 1, &v);
        radio_run(40, 0, 0, radio ? 1000 : 0, 1, &v);                    /* the core sees "in the air" */
        if (run) (void)post(run == 1 ? PV2_OP_HOLD : PV2_OP_LAND, 2, NULL, 0, &v);
        radio_run(100, 0, 0, radio ? 1000 : 0, 1, &v);
        const uint32_t t0 = now;
        uint32_t t_land = 0; int held = 0, other = 0;
        while (now - t0 < (uint32_t)lim * 1000u + 1500u) {
            radio_run(20, 0, 0, 0, radio, &v);                           /* radio case: the app goes on answering */
            fc_snapshot(&s);
            if (s.autom == PV2_AUTO_LAND) { if (!t_land) t_land = now - t0; } else if (t_land) other++;
            if (s.autom == PV2_AUTO_HOLD) held++;
        }
        const uint32_t lim_ms = (uint32_t)lim * 1000u;
        if (run == 2) CHECK(t_land == 20 && !held && !other, "%s lost: a landing that runs goes on (hover %d)", radio ? "radio" : "app", held);
        else CHECK(held && t_land + 200u >= lim_ms && t_land <= lim_ms + 200u && !other, "%s lost, limit %d s: hover, LAND after %u ms", radio ? "radio" : "app", lim, (unsigned)t_land);
        g_fc_dbg_in_air = 0;
    }
    /* a HOLD ordered by a connected pilot has no limit */
    fc_setup(PV2_S_IMU | PV2_S_BARO | PV2_S_TOF);
    now += 1000; heartbeat();
    fc_vert_t v; memset(&v, 0, sizeof v);
    v.valid = 1; v.cos_tilt = 1; v.v_cell = 4.0f; v.flow_q = 0xFF; v.tof_valid = 1; v.h = v.tof_h = 1.0f;
    (void)post(PV2_OP_ARM, 1, arm, 2, &v);
    g_fc_dbg_in_air = 1;
    radio_run(40, 0, 0, 0, 1, &v);
    (void)post(PV2_OP_HOLD, 2, NULL, 0, &v);
    radio_run(40000, 0, 0, 0, 1, &v);
    fc_snapshot(&s);
    CHECK(s.autom == PV2_AUTO_HOLD, "HOLD of the pilot, link up: still a hover after 40 s (auto %u)", s.autom);
    g_fc_dbg_in_air = 0;
    rc_input_init(); params_defaults(); fc_setup(0);
}

/* the radio switches: arm, disarm, kill, modes; no ACK, a refusal is EVENT 9 */
static int count_event_arg(uint16_t code, int32_t *arg)
{
    fc_event_t e; int n = 0;
    while (fc_take_event(&e)) if (e.code == code) { n++; if (arg) *arg = e.arg; }
    return n;
}
static void test_radio_switches(void)
{
    fc_state_t s; fc_res_t r; int32_t arg = -1;
    fc_setup(PV2_S_IMU);
    rc_input_init(); (void)rc_input_configure(RC_PROTO_CRSF, RC_MAP_AETR);
    now = 1000;
    radio_run(300, -1000, 0, 1000, 1, NULL);                  /* switch seen off */
    radio_run(100, -1000, 0, 1900, 1, NULL);
    fc_snapshot(&s);
    CHECK(s.armed && s.input == PV2_INPUT_ELRS, "arm switch on: radio in control, armed");
    CHECK(!fc_take_result(&r), "no ACK for a radio command");
    radio_run(100, -1000, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(!s.armed, "arm switch off on the ground: disarmed");
    (void)count_event_arg(0, NULL);
    /* throttle up: refused, EVENT 9 with the op and the reason */
    radio_run(100, -200, 0, 1900, 1, NULL);
    fc_snapshot(&s);
    CHECK(!s.armed && count_event_arg(PV2_E_RADIO_REFUSED, &arg) == 1 &&
          arg == (int32_t)((PV2_OP_ARM << 8) | PV2_R_THROTTLE_NOT_LOW), "throttle up: ARM refused, EVENT 9 (arg %04X)", (unsigned)arg);
    /* in the air: switch off = KILL */
    radio_run(100, -1000, 0, 1000, 1, NULL);
    radio_run(100, -1000, 0, 1900, 1, NULL);
    g_fc_dbg_in_air = 1;
    radio_run(100, -200, 0, 1900, 1, NULL);
    (void)count_event_arg(0, NULL);
    radio_run(20, -200, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(!s.armed && count_event_arg(PV2_E_MOTOR_KILLED, NULL) == 1, "switch off in the air: KILL");
    g_fc_dbg_in_air = 0;
    /* rcArmSwKill 0: refused in the air */
    { uint8_t why; (void)params_set(102, 0.0f, &why); }
    radio_run(100, -1000, 0, 1900, 1, NULL);
    g_fc_dbg_in_air = 1;
    radio_run(100, -200, 0, 1900, 1, NULL);
    (void)count_event_arg(0, NULL);
    radio_run(20, -200, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(s.armed && count_event_arg(PV2_E_RADIO_REFUSED, &arg) == 1 && arg == (int32_t)((PV2_OP_DISARM << 8) | PV2_R_NOT_LANDED),
          "rcArmSwKill 0: switch off in the air refused (NOT_LANDED)");
    g_fc_dbg_in_air = 0;
    radio_run(100, -1000, 0, 1900, 1, NULL);
    radio_run(100, -1000, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(!s.armed, "landed: the next switch off disarms");
    { uint8_t why; (void)params_set(102, 1.0f, &why); }
    /* mode switch: off by default (a channel at 1500 us is no switch) */
    fc_snapshot(&s);
    const uint8_t m0 = s.mode;
    s_aux2 = 1000; radio_run(100, -1000, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(s.mode == m0, "rcModeMap 0: AUX2 ignored");
    { uint8_t why; (void)params_set(103, 1.0f, &why); }
    s_aux2 = 2000; radio_run(100, -1000, 0, 1000, 1, NULL);
    (void)count_event_arg(0, NULL);
    s_aux2 = 1000; radio_run(100, -1000, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(s.mode == PV2_MODE_ANGLE, "map 1 low: ANGLE (mode %u)", s.mode);
    s_aux2 = 2000; radio_run(100, -1000, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(s.mode == PV2_MODE_ANGLE && count_event_arg(PV2_E_RADIO_REFUSED, &arg) == 1 &&
          arg == (int32_t)((PV2_OP_SET_MODE << 8) | PV2_R_SENSOR_MISSING), "map 1 high: POS_HOLD without sensors refused");
    { uint8_t why; (void)params_set(103, 0.0f, &why); }
    s_aux2 = 1500;
    /* KILL switch: one movement, with the app in control and the radio at rest */
    { uint8_t why; (void)params_set(121, 1.0f, &why); }
    s_aux3 = 1000; radio_run(1500, -1000, 0, 1000, 1, NULL);
    r = post(PV2_OP_ARM, 1, (const uint8_t[]){ 0xA5, 0x5A }, 2, NULL);
    g_fc_dbg_in_air = 1;
    radio_run(200, -1000, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(r.result == PV2_ACK_OK && s.armed && s.input == PV2_INPUT_APP, "the app flies, the radio is only connected");
    (void)count_event_arg(0, NULL);
    s_aux3 = 2000; radio_run(40, -1000, 0, 1000, 1, NULL);
    fc_snapshot(&s);
    CHECK(!s.armed && s.input == PV2_INPUT_APP && count_event_arg(PV2_E_MOTOR_KILLED, NULL) == 1, "KILL switch: motors off, the app keeps the control");
    g_fc_dbg_in_air = 0;
    radio_run(500, -1000, 0, 1000, 1, NULL);
    r = post(PV2_OP_ARM, 2, (const uint8_t[]){ 0xA5, 0x5A }, 2, NULL);
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_RADIO_KILL, "still on: no arming (%u %u)", r.result, r.reason);
    rc_input_init();                                       /* the receiver is taken away: the switch does not stay on */
    for (int k = 0; k < 10; ++k) { now += 4; heartbeat(); fc_service(now, 1, NULL); }
    r = post(PV2_OP_ARM, 3, (const uint8_t[]){ 0xA5, 0x5A }, 2, NULL);
    CHECK(r.reason != PV2_R_RADIO_KILL, "no receiver any more: the switch does not refuse (%u %u)", r.result, r.reason);
    { uint8_t why; (void)params_set(121, 0.0f, &why); }
    s_aux3 = 1500;
}

/* ------------------------------------------------------------ hand launch through the flight core (ADR 0011) */
static void lv_run(fc_vert_t *v, uint32_t ms, float f_g, float a_up)
{
    v->f_g = f_g; v->a_w[2] = a_up;
    for (uint32_t k = 0; k < ms / 4; ++k) {
        now += 4;
        if (k % 25 == 0) heartbeat();
        fc_service(now, 1, v);
    }
}

/* a computer on the USB cable: no LAUNCH either, also with armRequireChecks = 0 */
static uint8_t s_pc;
static uint8_t pc_connected(void) { return s_pc; }
static void test_launch_usb(void)
{
    const uint8_t mg[2] = { 0xA5, 0x5A };
    fc_vert_t v = { 1, 1.2f, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 4.1f, { 0, 0, 0 } };
    fc_state_t s; fc_res_t r;
    for (int checks = 0; checks < 2; ++checks) {
        fc_setup(PV2_S_IMU | PV2_S_BARO);
        const fc_config_t c = { PV2_S_IMU | PV2_S_BARO, 4, 0, NULL, NULL, NULL, 0, pc_connected, NULL, NULL };
        fc_init(&c);
        fc_set_ground_info(1, 0, 0);
        { uint8_t why; (void)params_set(50, (float)checks, &why); }
        now += 1000; heartbeat();
        lv_run(&v, 200, 1.0f, 0.0f);
        s_pc = 1u;
        r = post(PV2_OP_LAUNCH, 1, mg, 2, &v); fc_snapshot(&s);
        CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_USB_CONNECTED && !s.armed, "LAUNCH with a PC, checks %d: refused (%u/%u)", checks, r.result, r.reason);
        s_pc = 0u;
        r = post(PV2_OP_LAUNCH, 2, mg, 2, &v); fc_snapshot(&s);
        CHECK(r.result == PV2_ACK_OK && s.armed && s.autom == PV2_AUTO_LAUNCH, "cable removed, checks %d: accepted (%u/%u)", checks, r.result, r.reason);
        (void)drain_events(0);
        s_pc = 1u;
        r = post(PV2_OP_LAUNCH, 3, mg, 2, &v);
        CHECK(r.reason == PV2_R_ARMED, "already armed: ARMED, as ARM (%u)", r.reason);
        lv_run(&v, 8, 1.0f, 0.0f); fc_snapshot(&s);
        int n12 = 0; int32_t arg = -1;
        for (fc_event_t e; fc_take_event(&e); ) if (e.code == PV2_E_LAUNCH_ABORTED) { n12++; arg = e.arg; }
        CHECK(!s.armed && n12 == 1 && arg == LN_AB_USB, "cable in the hand, ready: disarmed, EVENT 12 USB (%d, %d)", n12, (int)arg);
        s_pc = 0u;
        lv_run(&v, 1000, 1.0f, 0.0f); fc_snapshot(&s);
        CHECK(!s.armed, "cable removed: still disarmed");
    }
    fc_setup(0);
}

static void test_launch_core(void)
{
    const uint8_t mg[2] = { 0xA5, 0x5A };
    fc_state_t s; fc_setpoint_t sp; fc_res_t r;
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    const fc_config_t usb = { PV2_S_IMU | PV2_S_BARO, 4, 0, NULL, NULL, NULL, 0, pc_connected, NULL, NULL };
    fc_init(&usb);
    fc_set_ground_info(1, 0, 0);
    now = 1000;
    fc_vert_t v = { 1, 1.2f, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 4.1f, { 0, 0, 0 } };
    lv_run(&v, 200, 1.0f, 0.0f);
    /* refusals */
    v.v_cell = 3.0f;
    r = post(PV2_OP_LAUNCH, 1, mg, 2, &v);
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_THRUST_LOW, "LAUNCH at 3.0 V: THRUST_LOW (%u/%u)", r.result, r.reason);
    v.v_cell = 0.0f;
    r = post(PV2_OP_LAUNCH, 2, mg, 2, &v);
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_THRUST_LOW, "LAUNCH without a battery reading: refused");
    v.v_cell = 4.1f;
    r = post(PV2_OP_LAUNCH, 3, (const uint8_t[2]){ 0, 0 }, 2, &v);
    CHECK(r.result == PV2_ACK_INVALID, "LAUNCH without the magic: INVALID");
    { uint8_t why; (void)params_set(8, 1.0f, &why); }
    r = post(PV2_OP_LAUNCH, 4, mg, 2, &v);
    CHECK(r.result == PV2_ACK_REJECTED, "LAUNCH in beginner mode: refused");
    { uint8_t why; (void)params_set(8, 0.0f, &why); }
    /* accepted: armed, motors stopped, EVENT 10 */
    (void)drain_events(0);
    r = post(PV2_OP_LAUNCH, 5, mg, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "LAUNCH accepted (%u/%u)", r.result, r.reason);
    fc_snapshot(&s); fc_setpoint(&sp);
    int lvl = -1;
    CHECK(s.armed && s.autom == PV2_AUTO_LAUNCH && sp.motors_off && sp.thrust == 0.0f && count_events(PV2_E_LAUNCH_READY, &lvl) == 1,
          "ready: armed, motors stopped, EVENT 10");
    /* lifted in the hand by 0.5 m: not "in the air" */
    v.h = 1.7f;
    lv_run(&v, 600, 1.0f, 0.0f);
    fc_snapshot(&s);
    CHECK(!s.in_air && s.armed && s.autom == PV2_AUTO_LAUNCH, "lifted in the hand: not in the air, still ready");
    /* toss at 1.5 m/s */
    lv_run(&v, 150, 1.8f, 1.02f * 9.80665f);
    int32_t arg = -1;
    v.vz = 1.0f;
    for (int k = 0; k < 60; ++k) {
        lv_run(&v, 4, 0.02f, -9.80665f);
        fc_setpoint(&sp);
        if (!sp.motors_off) break;
    }
    fc_snapshot(&s); fc_setpoint(&sp);
    {
        fc_event_t e; int n11 = 0;
        while (fc_take_event(&e)) if (e.code == PV2_E_LAUNCH_RELEASED) { n11++; arg = e.arg; }
        CHECK(n11 == 1 && arg >= 80 && arg <= 120, "released: EVENT 11 once, motors after %d ms", (int)arg);
    }
    CHECK(s.in_air && !sp.motors_off && sp.thrust > 0.5f && fabsf(sp.roll) < 1e-6f && fabsf(sp.pitch) < 1e-6f,
          "recover: in the air, thrust %.2f, level", sp.thrust);
    s_pc = 1u;
    lv_run(&v, 8, 1.0f, 0.0f); fc_snapshot(&s);
    s_pc = 0u;
    CHECK(s.armed && s.autom == PV2_AUTO_LAUNCH, "USB seen after the release: nothing is cut");
    /* stable: hold the height reached, mode from the sensors */
    v.vz = 0.0f; v.h = 1.9f;
    lv_run(&v, 300, 1.0f, 0.0f);
    fc_snapshot(&s); fc_setpoint(&sp);
    CHECK(s.autom == PV2_AUTO_NONE && s.mode == PV2_MODE_ALT_HOLD && sp.alt_ctrl && fabsf(sp.h_sp - 1.9f) < 0.05f,
          "done: ALT_HOLD at the height reached (%.2f)", sp.h_sp);
    (void)post(PV2_OP_KILL, 6, "KILL", 4, &v);
    /* ready for 10 s: disarmed, EVENT 12 */
    v.h = 1.2f; v.vz = 0.0f;
    lv_run(&v, 300, 1.0f, 0.0f);
    (void)drain_events(0);
    r = post(PV2_OP_LAUNCH, 7, mg, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "LAUNCH again");
    lv_run(&v, 10500, 1.0f, 0.0f);
    fc_snapshot(&s);
    {
        fc_event_t e; int n12 = 0; arg = -1;
        while (fc_take_event(&e)) if (e.code == PV2_E_LAUNCH_ABORTED) { n12++; arg = e.arg; }
        CHECK(!s.armed && n12 == 1 && arg == LN_AB_TIMEOUT, "10 s in the hand: disarmed, EVENT 12 TIMEOUT (%d, %d)", n12, (int)arg);
    }
    /* DISARM in the hand */
    r = post(PV2_OP_LAUNCH, 8, mg, 2, &v);
    r = post(PV2_OP_DISARM, 9, NULL, 0, &v);
    fc_snapshot(&s); fc_setpoint(&sp);
    CHECK(r.result == PV2_ACK_OK && !s.armed && !sp.motors_off, "DISARM in the hand");
}

/* ------------------------------------------------------------ control-law interface (ADR 0013): a probe law */
static int s_pr_init, s_pr_outer;
static ctl_ref_t s_pr_ref;
static float s_pr_q[4], s_pr_w[3], s_pr_h, s_pr_hover;
static uint8_t s_pr_cmd;                   /* 0 thrust + torque, 1 per-motor thrust, 2 no command */
static void pr_init(void)  { s_pr_init++; }
static void pr_reset(void) { }
static void pr_outer(float dt)
{
    (void)dt; s_pr_outer++;
    ctl_get_ref(&s_pr_ref);
    s_pr_h = ctl_get_height(); s_pr_hover = ctl_get_hover_thrust();
    ctl_status_t st; memset(&st, 0, sizeof st); st.collective = 0.3f; ctl_set_status(&st);
}
static void pr_attitude(float dt) { (void)dt; ctl_get_attitude(s_pr_q); }
static void pr_rate(float dt)
{
    (void)dt;
    ctl_get_rates(s_pr_w);
    static const float zero[3] = { 0, 0, 0 }, mt[4] = { 0.2f, 0.4f, 0.6f, 0.8f };
    if (s_pr_cmd == 0) ctl_set_thrust_torque(0.3f, zero);
    else if (s_pr_cmd == 1) ctl_set_motor_thrust(mt);
    else if (s_pr_cmd == 3) ctl_set_thrust_torque(NAN, zero);
}
static const ctl_law_t k_probe = { "probe", pr_init, pr_reset, pr_outer, pr_attitude, pr_rate };

static uint8_t pct_of(float t) { return (uint8_t)(mixer_curve_inv(t, 1.0f) * 100.0f + 0.5f); }

static void test_ctl_api(void)
{
    const uint8_t arm[2] = { 0xA5, 0x5A };
    const float qt[4] = { 0.9962f, 0.0872f, 0, 0 }, g1[3] = { 0.1f, -0.2f, 0.3f };
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    ctrl_init();
    now = 1000;
    fc_vert_t v = { 1, 1.25f, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    CHECK(ctl_active() == 0 && !strcmp(ctl_active_name(), "cascade_pid"), "default law: cascade_pid");
    CHECK(ctl_register(&k_probe) == 1 && ctl_register(&k_probe) == 1, "a second law registered as index 1 (once)");
    { uint8_t why; (void)params_set(105, 1.0f, &why); }
    s_pr_init = s_pr_outer = 0; s_pr_cmd = 0;
    run_plant(NULL, &v, 40, -1000);
    CHECK(ctl_active() == 1 && s_pr_init == 1 && s_pr_outer > 0, "ctlLaw 1 while disarmed: the probe is active, init once");
    /* getters */
    ctrl_steps(8, qt, g1);
    { fc_state_t fs; fc_snapshot(&fs);
      CHECK(fabsf(s_pr_h - 1.25f) < 1e-6f && fabsf(s_pr_hover - fs.hover) < 1e-6f, "height and the flight core's hover estimate read (%.2f, %.2f)", s_pr_h, s_pr_hover); }
    CHECK(s_pr_q[1] == qt[1] && s_pr_w[0] == g1[0] && s_pr_w[2] == g1[2], "attitude and rates read");
    CHECK(!s_pr_ref.armed && s_pr_ref.vert == CTL_V_COLLECTIVE, "reference: disarmed, open loop");
    /* disarmed: a command never reaches the motors */
    CHECK(ctrl_motor_pct(0) == 0 && ctrl_motor_pct(3) == 0, "disarmed: the probe's command not written");
    /* armed: thrust + torque through the mixer, then per-motor thrust, then no command */
    fc_res_t r = post(PV2_OP_ARM, 1, arm, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "arm");
    ctrl_steps(8, qt, g1);
    CHECK(s_pr_ref.armed && ctrl_motor_pct(0) == pct_of(0.3f) && ctrl_motor_pct(3) == pct_of(0.3f),
          "thrust + torque: every motor at the collective (%u %%)", ctrl_motor_pct(0));
    fc_setpoint_t sp; fc_setpoint(&sp);
    CHECK(fabsf(sp.thrust - 0.3f) < 1e-6f, "the law's status reaches the flight core (thrust %.2f)", sp.thrust);
    s_pr_cmd = 1; ctrl_steps(8, qt, g1);
    CHECK(ctrl_motor_pct(0) == pct_of(0.2f) && ctrl_motor_pct(1) == pct_of(0.4f) && ctrl_motor_pct(3) == pct_of(0.8f),
          "per-motor thrust: own allocation, thrust curve applied");
    s_pr_cmd = 2; ctrl_steps(8, qt, g1);
    CHECK(ctrl_motor_pct(0) == 0 && ctrl_motor_pct(3) == 0, "a rate step without a command: duty 0");
    s_pr_cmd = 3; ctrl_steps(8, qt, g1);
    CHECK(ctrl_motor_pct(0) == 0 && ctrl_motor_pct(3) == 0, "a law that gives a number that is not one: motors off");
    s_pr_cmd = 0; ctrl_steps(8, qt, g1);
    CHECK(ctrl_motor_pct(0) == pct_of(0.3f), "for less than 21 ms: it goes on");
    /* ctlLaw changed while armed: kept until the disarm */
    { uint8_t why; (void)params_set(105, 0.0f, &why); }
    run_plant(NULL, &v, 40, -1000);
    CHECK(ctl_active() == 1, "ctlLaw changed while armed: the probe keeps flying");
    { fc_event_t e; while (fc_take_event(&e)) { } }
    s_pr_cmd = 3; ctrl_steps(40, qt, g1); s_pr_cmd = 0;
    { fc_event_t e; int32_t cause = -1; while (fc_take_event(&e)) if (e.code == PV2_E_DISARMED) cause = e.arg;
      CHECK(cause == PV2_DISARM_CONTROL, "the bad number lasts: disarmed (%d)", (int)cause); }
    run_plant(NULL, &v, 40, -1000);
    CHECK(ctl_active() == 0, "disarmed: back to cascade_pid");
    ctrl_init();
}

/* ------------------------------------------------------------ autonomous flip through the flight core (ADR 0012) */
static void fv_run(fc_vert_t *v, uint32_t ms)
{
    for (uint32_t k = 0; k < ms / 4; ++k) { now += 4; if (k % 25 == 24) cockpit(); fc_service(now, 1, v); }
}

static int take_event(uint16_t code, int32_t *arg)
{
    fc_event_t e; int n = 0;
    while (fc_take_event(&e)) if (e.code == code) { n++; if (arg) *arg = e.arg; }
    return n;
}

static void test_flip_core(void)
{
    const uint8_t mg[2] = { 0xA5, 0x5A };
    fc_state_t s; fc_setpoint_t sp; fc_res_t r; int32_t arg = -1;
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    now = 1000;
    fc_vert_t v = { 1, 0.0f, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 4.1f, { 0, 0, 0 } };
    fv_run(&v, 200);
    (void)post(PV2_OP_SET_MODE, 1, (const uint8_t[1]){ PV2_MODE_ALT_HOLD }, 1, &v);
    r = post(PV2_OP_ARM, 2, mg, 2, &v);
    CHECK(r.result == PV2_ACK_OK, "arm");
    g_fc_dbg_in_air = 1;
    v.h = 3.0f;
    fv_run(&v, 300);
    /* refusals */
    r = post(PV2_OP_FLIP, 3, (const uint8_t[1]){ 7 }, 1, &v);
    CHECK(r.result == PV2_ACK_INVALID, "FLIP axis 7: INVALID");
    v.h = 1.5f;
    r = post(PV2_OP_FLIP, 4, (const uint8_t[1]){ 0 }, 1, &v);
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_OUT_OF_RANGE, "1.5 m: OUT_OF_RANGE (%u)", r.reason);
    v.h = 3.0f; v.v_cell = 3.3f;
    r = post(PV2_OP_FLIP, 5, (const uint8_t[1]){ 0 }, 1, &v);
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_THRUST_LOW, "3.3 V/cell: THRUST_LOW (%u)", r.reason);
    v.v_cell = 4.1f; v.w = 2.0f;
    r = post(PV2_OP_FLIP, 6, (const uint8_t[1]){ 0 }, 1, &v);
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_NOT_STILL, "rotating: NOT_STILL (%u)", r.reason);
    v.w = 0.0f;
    fv_run(&v, 100);
    (void)take_event(0, NULL);
    /* the flip: climb, rotate, recover, done */
    r = post(PV2_OP_FLIP, 7, (const uint8_t[1]){ FL_ROLL_RIGHT }, 1, &v);
    CHECK(r.result == PV2_ACK_OK, "FLIP roll right accepted (%u/%u)", r.result, r.reason);
    fc_snapshot(&s); fc_setpoint(&sp);
    CHECK(s.autom == PV2_AUTO_FLIP && sp.thrust > 0.95f && fc_vector_hold(), "climb: full thrust, the estimator on the gyro only (thrust %.2f)", sp.thrust);
    fv_run(&v, 200);
    fc_setpoint(&sp);
    CHECK(sp.roll_rate > 20.0f && sp.thrust < 0.5f, "rotate: roll rate %.1f rad/s, low collective %.2f", sp.roll_rate, sp.thrust);
    v.w_b[0] = 24.4f; v.w = 24.4f;
    fv_run(&v, 252);                                      /* about 350 deg at 24.4 rad/s */
    fc_setpoint(&sp);
    CHECK(fabsf(sp.roll_rate) < 1e-6f && fabsf(sp.roll) < 1e-6f && fc_vector_hold(), "recover: level attitude, still on the gyro");
    v.w_b[0] = 0.0f; v.w = 0.0f; v.h = 2.8f;
    fv_run(&v, 200);
    fc_snapshot(&s); fc_setpoint(&sp);
    CHECK(s.autom == PV2_AUTO_NONE && s.mode == PV2_MODE_ALT_HOLD && fabsf(sp.h_sp - 3.0f) < 0.01f && !fc_vector_hold(),
          "done: ALT_HOLD again, back to the starting height (%.2f)", sp.h_sp);
    CHECK(take_event(PV2_E_FLIP_DONE, &arg) == 1 && arg == 20, "EVENT 13 with the height lost (%d cm)", (int)arg);
    /* a stick moved during the rotation: cut short, recovered, EVENT 14 */
    v.h = 3.0f; fv_run(&v, 100);
    r = post(PV2_OP_FLIP, 8, (const uint8_t[1]){ FL_PITCH_FWD }, 1, &v);
    CHECK(r.result == PV2_ACK_OK, "FLIP pitch forward");
    fv_run(&v, 220);
    {
        uint8_t b[9]; int16_t thr = 0, yaw = 0, pitch = 700, roll = 0;
        memcpy(&b[0], &thr, 2); memcpy(&b[2], &yaw, 2); memcpy(&b[4], &pitch, 2); memcpy(&b[6], &roll, 2); b[8] = 0;
        cmd(PV2_OP_RC, 0, b, sizeof b);
    }
    fv_run(&v, 300);
    fc_snapshot(&s);
    CHECK(s.autom == PV2_AUTO_NONE && take_event(PV2_E_FLIP_ABORTED, &arg) == 1 && arg == ((FL_ROTATE << 8) | FL_AB_STICK),
          "stick in the rotation: cut, recovered, EVENT 14 (arg %04X)", (unsigned)arg);
    /* never level again: EVENT 14 and LAND */
    v.h = 3.0f; fv_run(&v, 600);
    r = post(PV2_OP_FLIP, 9, (const uint8_t[1]){ FL_ROLL_LEFT }, 1, &v);
    CHECK(r.result == PV2_ACK_OK, "FLIP roll left (%u/%u)", r.result, r.reason);
    v.w_b[0] = -24.4f;
    fv_run(&v, 500);
    v.w_b[0] = 0.0f; v.cos_tilt = 0.3f;
    fv_run(&v, 1200);
    fc_snapshot(&s);
    CHECK(s.autom == PV2_AUTO_LAND && take_event(PV2_E_FLIP_ABORTED, &arg) >= 1 && (arg & 0xFF) == FL_AB_NOT_LEVEL,
          "not level within 1 s: EVENT 14, LAND (auto %u, arg %04X)", s.autom, (unsigned)arg);
    v.cos_tilt = 1.0f;
    g_fc_dbg_in_air = 0;
    (void)post(PV2_OP_KILL, 10, "KILL", 4, &v);
}

static void test_alt_est(void)
{
    alt_est_cfg_t c; alt_est_default_cfg(&c);
    alt_est_t e; alt_est_init(&e, &c);
    srand(1);
    const float p0 = 101325.0f;
    float h = 0, v = 0, err2 = 0, verr2 = 0; int n = 0;
    float bias = 0.0f;                       /* baro drift */
    for (int k = 0; k < 240 * 60; ++k) {
        const float t = k / 240.0f;
        const float a = (t > 10 && t < 12) ? 0.5f : ((t > 12 && t < 14) ? -0.5f : 0.0f);
        v += a / 240.0f; h += v / 240.0f;
        const float an = a + 0.4f * ((rand() / (float)RAND_MAX) - 0.5f) * 3.46f + 0.05f;  /* noise + acc bias */
        alt_est_predict(&e, an, 1.0f / 240.0f);
        if (k % 5 == 0) {
            bias += 0.0005f;
            const float hb = h + bias + 0.25f * ((rand() / (float)RAND_MAX) - 0.5f) * 3.46f;
            alt_est_baro(&e, p0 * powf(1.0f - hb / 44330.0f, 1.0f / 0.190295f));
        }
        if (t > 20) { err2 += (alt_est_h(&e) - h - bias) * (alt_est_h(&e) - h - bias); verr2 += (alt_est_vz(&e) - v) * (alt_est_vz(&e) - v); n++; }
    }
    CHECK(e.valid, "baro valid");
    CHECK(sqrtf(err2 / n) < 0.15f, "baro-only height RMS %.3f m (follows the baro)", sqrtf(err2 / n));
    CHECK(sqrtf(verr2 / n) < 0.08f, "baro-only vz RMS %.3f m/s", sqrtf(verr2 / n));

    /* with ToF: the baro drift is estimated, the height follows the ToF */
    alt_est_init(&e, &c);
    h = 0; v = 0; bias = 0; err2 = 0; n = 0;
    for (int k = 0; k < 240 * 60; ++k) {
        const float t = k / 240.0f;
        const float a = (t > 10 && t < 12) ? 0.5f : ((t > 12 && t < 14) ? -0.5f : 0.0f);
        v += a / 240.0f; h += v / 240.0f;
        alt_est_predict(&e, a + 0.4f * ((rand() / (float)RAND_MAX) - 0.5f) * 3.46f, 1.0f / 240.0f);
        if (k % 5 == 0) {
            bias += 0.002f;
            alt_est_baro(&e, p0 * powf(1.0f - (h + bias) / 44330.0f, 1.0f / 0.190295f));
        }
        if (k % 8 == 0) {
            const float r = h + c.tof_offset_m + 0.01f * ((rand() / (float)RAND_MAX) - 0.5f);
            alt_est_tof(&e, r, 1, 1.0f);
        }
        if (t > 20) { const float d = (alt_est_h(&e) - e.ground) - h; err2 += d * d; n++; }
    }
    CHECK(sqrtf(err2 / n) < 0.03f, "ToF height RMS %.3f m with 0.1 m/s baro drift... (%.2f m drift)", sqrtf(err2 / n), bias);
    CHECK(e.tof_valid && !e.tof_ground, "ToF valid in the air");

    /* landed: below the minimum range -> on the ground */
    alt_est_tof(&e, 0.012f, 0, 1.0f);
    CHECK(e.tof_ground, "short reading = ground");
    /* step onto a table: re-anchored after 0.5 s */
    alt_est_init(&e, &c);
    for (int k = 0; k < 240 * 4; ++k) { alt_est_predict(&e, 0, 1.0f / 240); if (k % 8 == 0) alt_est_tof(&e, 1.0f, 1, 1.0f); }
    for (int k = 0; k < 240 * 2; ++k) { alt_est_predict(&e, 0, 1.0f / 240); if (k % 8 == 0) alt_est_tof(&e, 0.3f, 1, 1.0f); }
    CHECK(fabsf(e.tof_h - 0.2887f) < 0.02f && fabsf(alt_est_h(&e) - e.ground - e.tof_h) < 0.05f, "re-anchored (tof_h %.3f)", e.tof_h);

    /* saturated samples: vibration (mean near zero) changes nothing, an impact opens the climb rate once */
    alt_est_init(&e, &c);
    for (int k = 0; k < 240 * 4; ++k) { alt_est_predict(&e, 0, 1.0f / 240); if (k % 8 == 0) alt_est_tof(&e, 1.0f, 1, 1.0f); }
    const float p0v = e.P[1][1];
    alt_est_saturated(&e, 11.0f); alt_est_saturated(&e, -11.0f);
    CHECK(e.P[1][1] == p0v, "vibration: climb rate as sure as before");
    alt_est_saturated(&e, 18.0f); alt_est_saturated(&e, 18.0f);
    CHECK(fabsf(e.P[1][1] - ALT_IMPACT_SV * ALT_IMPACT_SV) < 1e-4f, "impact: climb rate unknown (%.3f)", e.P[1][1]);
    e.x[1] = -1.5f;                                      /* the speed from before the contact */
    for (int k = 0; k < 24; ++k) { alt_est_predict(&e, 0, 1.0f / 240); if (k % 8 == 0) alt_est_tof(&e, 1.0f, 1, 1.0f); }
    CHECK(fabsf(alt_est_vz(&e)) < 0.3f, "right again after 0.1 s (%.2f m/s)", alt_est_vz(&e));

    /* accel_up: level at rest = 0, 30 deg roll with 1 g/cos -> 0 */
    const float q0[4] = { 1, 0, 0, 0 }, f0[3] = { 0, 0, 1.0f };
    CHECK(fabsf(alt_est_accel_up(q0, f0, 1.0f)) < 1e-4f, "accel_up level");
    const float qr[4] = { cosf(0.2618f), sinf(0.2618f), 0, 0 }, fr[3] = { 0, 0, 1.0f / cosf(0.5236f) };
    CHECK(fabsf(alt_est_accel_up(qr, fr, 1.0f)) < 1e-3f, "accel_up tilted %.4f", alt_est_accel_up(qr, fr, 1.0f));
}

/* ---- simulated VL53L1X: 16-bit registers ---- */
static uint8_t s_vreg[0x200];
static int32_t v_wr(void *h, uint16_t r, const uint8_t *d, uint16_t n) { memcpy(&s_vreg[r], d, n); if (r == 0x87 && d[0] == 0x40) s_vreg[0x31] = 0x01; if (r == 0x86) s_vreg[0x31] = 0x00; return 0; }
static int32_t v_rd(void *h, uint16_t r, uint8_t *d, uint16_t n) { memcpy(d, &s_vreg[r], n); return 0; }
static uint8_t flow_item(uint8_t ok, uint8_t in_air, uint8_t q)
{
    checks_in_t in; memset(&in, 0, sizeof in);
    in.sensors = PV2_S_IMU | PV2_S_BARO | PV2_S_TOF | PV2_S_FLOW;
    in.imu_ok = 1; in.est_running = 1; in.alt_valid = 1;
    in.flow_ok = ok; in.in_air = in_air; in.flow_q = q;
    pv2_check_t it[PV2_CHECKS_MAX]; uint8_t rdy, bf;
    const uint8_t n = checks_build(&in, it, &rdy, &bf);
    for (uint8_t i = 0; i < n; ++i) if (it[i].id == PV2_CHK_FLOW) return it[i].state;
    return 0xFF;
}

static void test_checks_flow(void)
{
    CHECK(flow_item(1, 0, 5) == PV2_CK_OK, "on the ground: low quality is expected (below 80 mm)");
    CHECK(flow_item(0, 0, 0) == PV2_CK_WARN, "on the ground: bridge / sensor not working -> WARN");
    CHECK(flow_item(1, 1, 30) == PV2_CK_WARN && flow_item(1, 1, 80) == PV2_CK_OK, "in the air: WARN below 50 %%");
}

static void test_drivers(void)
{
    memset(s_vreg, 0, sizeof s_vreg);
    s_vreg[0xE5] = 1; s_vreg[0x10F] = 0xEA; s_vreg[0x110] = 0xCC;
    s_vreg[0x30] = 0x01;                  /* active-high data ready -> polarity 1 */
    s_vreg[0x31] = 0x01;
    s_vreg[0xDE] = 0x00; s_vreg[0xDF] = 0x40;
    vl53_t d; const vl53_bus_t b = { v_wr, v_rd, NULL, NULL };
    CHECK(vl53_init(&d, &b, 33) == 0, "vl53 init");
    CHECK(s_vreg[0x2D + 0x46 - 0x2D] == 0x20 && s_vreg[0x87] == 0x40, "default config written, ranging");
    CHECK(s_vreg[0x60] == 0x0F && s_vreg[0x5E] == 0x00 && s_vreg[0x5F] == 0x60, "long mode, 33 ms");
    s_vreg[0x31] = 0x01; s_vreg[0x89] = 9; s_vreg[0x96] = 0x04; s_vreg[0x97] = 0xD2;
    vl53_sample_t smp;
    CHECK(vl53_poll(&d, &smp) == 1 && smp.mm == 1234 && smp.status == 0, "vl53 sample %u st %u", smp.mm, smp.status);

    const uint8_t raw[FLOW_FRAME_LEN] = { 0x03, 7, 0x10, 0x00, 0xF6, 0xFF, 90, 0x34, 0x12, 100, 0 };
    flow_frame_t fr; flow_decode(raw, &fr);
    CHECK(fr.dx == 16 && fr.dy == -10 && fr.squal == 90 && fr.shutter == 0x1234 && fabsf(fr.dt_s - 0.01f) < 1e-6f, "flow decode");
}

/* ---- AppTask protocol ---- */
static size_t fake_init(uint8_t *dst, size_t cap)
{
    uint8_t pl[137] = { 0 };
    return tlm_encode(PV2_FT_INIT, pl, sizeof pl, dst, cap);
}

static void app_run(int ms, fc_vert_t *v, int hb)
{
    for (int k = 0; k < ms / 4; ++k) {
        now += 4;
        if (hb && (k % 25) == 0) heartbeat();
        fc_service(now, 1, v);
        if ((k & 1) == 0) app_step(now);
        drain();
    }
}

/* four ESCs that answer when s_escs is set */
static uint8_t s_escs;
static uint8_t fake_esc(uint8_t motor, esc_tlm_t *t)
{
    memset(t, 0, sizeof *t);
    t->erpm = motor == 4u ? 6553500u : 147500u * motor; t->temp_c = (int8_t)(40 + motor);
    return (uint8_t)(s_escs && motor != 3u);
}

static void test_app(void)
{
    host_flash_erase();
    tlm_ble_reset();
    appl_reset();
    now = 1000;
    const float hi[3] = { 0, 0, 0 };
    (void)app_task_boot(hi);
    fsh_est_t e;
    {
        memset(&e, 0, sizeof e);
        e.imu_ok = 1; e.running = 1; e.alt_valid = 1; e.q[0] = 1; e.flow_q = 0xFF; e.tof_mm = 0xFFFF;
        e.sensors = PV2_S_IMU | PV2_S_MAG_FC | PV2_S_BARO; e.baro_pa = 101000;
        e.att_unc_deg = 0.5f; e.loop_hz = 240;
        fsh_est_write(&e);
        fsh_apply_t a; while (fsh_apply_take(&a)) {}
    }
    { const fc_config_t c = { 0, 4, 0, NULL, NULL, NULL, 0, NULL, NULL, NULL }; fc_init(&c); }
    app_task_cfg_t ac; memset(&ac, 0, sizeof ac);
    ac.hw_rev = 'N'; ac.n_motors = 4; ac.uid[0] = 0x12345678; ac.get_init = fake_init; ac.restart = 0x01012345u; ac.esc_tlm = fake_esc;
    app_init(&ac);

    fc_vert_t v = { 1, 0, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    tlm_ble_set_state(TLM_BLE_CONNECTED);
    tlm_ble_set_state(TLM_BLE_STREAMING);
    appl_on_connect();
    int f0 = s_nf;
    app_run(40, &v, 1);
    CHECK(s_nf - f0 >= 3 && s_f[f0].type == PV2_FT_CAPS && s_f[f0 + 1].type == PV2_FT_INIT && s_f[f0 + 2].type == PV2_FT_CHECKS,
          "subscribe order CAPS, INIT, CHECKS (got %02X %02X %02X)", s_f[f0].type, s_f[f0 + 1].type, s_f[f0 + 2].type);
    CHECK(find_event(f0, PV2_E_FC_RESTARTED) == 1, "the error of the previous run is told at the connection");
    {
        pv2_caps_t c; memcpy(&c, s_f[f0].p, sizeof c);
        CHECK(c.proto == 2 && (c.sensors & PV2_S_BARO) && !(c.sensors & PV2_S_TOF) && !strcmp(c.name, "ACwing #1") &&
              !strncmp(c.serial, "ACW-", 4), "CAPS content (sensors %04X name %s)", c.sensors, c.name);
    }
    app_run(2000, &v, 1);
    CHECK(count_type(f0, PV2_FT_FLIGHT) >= 18 && count_type(f0, PV2_FT_FLIGHT) <= 23, "FLIGHT 10 Hz (%d)", count_type(f0, PV2_FT_FLIGHT));
    CHECK(count_type(f0, PV2_FT_NAV) >= 9, "NAV sent on indoor models too");
    CHECK(count_type(f0, PV2_FT_SYSTEM) >= 3 && count_type(f0, PV2_FT_CHECKS) >= 4, "SYSTEM 2 Hz, CHECKS 2 Hz");
    CHECK(count_type(f0, PV2_FT_POWER) == 0, "no POWER without ADC");

    /* PARAM_SET + repeat with the same seq: one execution, cached ACK twice */
    f0 = s_nf;
    uint8_t p[6]; const uint16_t id = 1; const float val = 1.5f;
    memcpy(p, &id, 2); memcpy(p + 2, &val, 4);
    cmd(PV2_OP_PARAM_SET, 10, p, 6);
    app_run(40, &v, 1);
    cmd(PV2_OP_PARAM_SET, 10, p, 6);
    app_run(40, &v, 1);
    int na; const pv2_ack_t *a = find_ack(f0, PV2_OP_PARAM_SET, 10, &na);
    CHECK(a && a->result == PV2_ACK_OK && na == 2, "PARAM_SET ACK x%d", na);
    CHECK(count_type(f0, PV2_FT_PARAM) == 1, "one PARAM echo (no second execution)");
    {
        pv2_param_t pr; for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_PARAM) memcpy(&pr, s_f[i].p, sizeof pr);
        CHECK(pr.id == 1 && pr.value == 1.5f && (pr.flags & 1), "PARAM dirty echo");
    }
    /* out of range */
    const float bad = 9.0f; memcpy(p + 2, &bad, 4);
    cmd(PV2_OP_PARAM_SET, 11, p, 6); app_run(40, &v, 1);
    a = find_ack(f0, PV2_OP_PARAM_SET, 11, NULL);
    CHECK(a && a->result == PV2_ACK_INVALID && a->reason == PV2_R_OUT_OF_RANGE, "out of range");

    /* the numbers of the tuning stand are in the text (arg as fc_stand.c packs it) */
    f0 = s_nf;
    app_send_event(PV2_EV_INFO, PV2_E_STAND_GAIN, 21 << 16 | 1893, now); drain();
    CHECK(event_says(f0, PV2_E_STAND_GAIN, "Roll 1893 rad/s2, fit error 2.1 %"), "text of the gain, roll");
    app_send_event(PV2_EV_INFO, PV2_E_STAND_GAIN, 1 << 24 | 5 << 16 | 65535, now); drain();
    CHECK(event_says(f0, PV2_E_STAND_GAIN, "Pitch 65535 rad/s2, fit error 0.5 %"), "text of the gain, pitch");
    app_send_event(PV2_EV_INFO, PV2_E_STAND_LAG, 12000 << 16 | 46, now); drain();
    CHECK(event_says(f0, PV2_E_STAND_LAG, "Motor lag 120.00 ms, delay 0.46 ms"), "text of the lag");

    /* PARAM_SAVE: ACK, EVENT 60, full list paced */
    f0 = s_nf;
    s_during = 0; g_flash_during = during_write;
    cmd(PV2_OP_PARAM_SAVE, 12, NULL, 0); app_run(400, &v, 1);
    g_flash_during = NULL;
    CHECK(s_during == 1, "PARAM_SAVE keeps ARM out while it writes (%d)", s_during);
    a = find_ack(f0, PV2_OP_PARAM_SAVE, 12, NULL);
    CHECK(a && a->result == PV2_ACK_OK, "save ack");
    CHECK(find_event(f0, PV2_E_PARAMS_SAVED) == 1, "event 60");
    const uint16_t vis = params_visible_count(PV2_S_IMU | PV2_S_MAG_FC | PV2_S_BARO);
    CHECK(count_type(f0, PV2_FT_PARAM) == vis, "list after save (%d of %u)", count_type(f0, PV2_FT_PARAM), vis);

    /* the saved value survives a reboot */
    params_defaults();
    (void)app_task_boot(hi);
    fsh_est_write(&e);
    { fsh_apply_t x; while (fsh_apply_take(&x)) {} }
    CHECK(PARAM(P_TAKEOFF_ALT) == 1.5f, "param from flash (%.2f)", PARAM(P_TAKEOFF_ALT));
    app_init(&ac);

    { uint8_t why; (void)params_set(34, 2.0f, &why); }    /* flightArea: outdoor, this drone has no ToF */
    const uint8_t arm[2] = { 0xA5, 0x5A };
    /* no frame profile: no ARM. PARAM_SET of the frame writes its values and sends them */
    f0 = s_nf;
    app_run(200, &v, 1);
    cmd(PV2_OP_ARM, 30, arm, 2); app_run(40, &v, 1);
    a = find_ack(f0, PV2_OP_ARM, 30, NULL);
    CHECK(a && a->result == PV2_ACK_REJECTED && a->reason == PV2_R_NO_FRAME, "no profile (%d/%d)", a ? a->result : -1, a ? a->reason : -1);
    app_run(1100, &v, 1);
    CHECK(chk_state(f0, PV2_CHK_THRUST) == PV2_CK_FAIL, "no profile: CHECKS item 13 FAIL");
    const uint16_t idfr = 110; const float b1 = 1.0f, custom = 3.0f;
    memcpy(p, &idfr, 2); memcpy(p + 2, &b1, 4);
    f0 = s_nf;
    cmd(PV2_OP_PARAM_SET, 31, p, 6); app_run(200, &v, 1);
    CHECK(count_type(f0, PV2_FT_PARAM) == 7, "the frame and its six values sent (%d)", count_type(f0, PV2_FT_PARAM));
    CHECK(PARAM(P_HOVER_THR) == 0.17f && PARAM(P_THR_CURVE) == 0.35f && PARAM(P_MOTOR_MAX) == 0.80f && PARAM(P_BATT_CELLS) == 4.0f, "Mech B1 values");
    CHECK(PARAM(P_FS_APP_LONG) == 1.0f && PARAM(P_FS_RADIO) == 1.0f, "Mech B1: without a link it lands, no climb to rthAlt");
    memcpy(p + 2, &custom, 4);
    cmd(PV2_OP_PARAM_SET, 32, p, 6); app_run(200, &v, 1);
    CHECK(PARAM(P_FRAME) == 3.0f && PARAM(P_HOVER_THR) == 0.17f && PARAM(P_BATT_CELLS) == 4.0f, "custom: the values stay");
    f0 = s_nf; app_run(1100, &v, 1);
    CHECK(chk_state(f0, PV2_CHK_THRUST) == PV2_CK_NA, "profile chosen: item 13 waits for a battery (%d)", chk_state(f0, PV2_CHK_THRUST));
    /* motor layout: refused on a board with 4 outputs, with its reason; a new output map waits for a restart */
    static const struct { uint16_t id; float v; uint8_t res, why; } ml[] = {
        { 111, 1.0f, PV2_ACK_REJECTED, PV2_R_MOTOR_LAYOUT }, { 111, 4.0f, PV2_ACK_REJECTED, PV2_R_MOTOR_LAYOUT },
        { 111, 9.0f, PV2_ACK_INVALID, PV2_R_OUT_OF_RANGE }, { 111, NAN, PV2_ACK_INVALID, PV2_R_OUT_OF_RANGE },
        { 112, 5.0f, PV2_ACK_REJECTED, PV2_R_MOTOR_LAYOUT }, { 111, 0.0f, PV2_ACK_OK, PV2_R_NONE }, { 119, 4.0f, PV2_ACK_OK, PV2_R_NONE } };
    for (unsigned i = 0; i < sizeof ml / sizeof *ml; ++i) {
        memcpy(p, &ml[i].id, 2); memcpy(p + 2, &ml[i].v, 4);
        f0 = s_nf; cmd(PV2_OP_PARAM_SET, (uint8_t)(40u + i), p, 6); app_run(40, &v, 1);
        a = find_ack(f0, PV2_OP_PARAM_SET, (uint8_t)(40u + i), NULL);
        CHECK(a && a->result == ml[i].res && a->reason == ml[i].why, "SET %u = %.0f: %d/%d", ml[i].id, (double)ml[i].v, a ? a->result : -1, a ? a->reason : -1);
    }
    f0 = s_nf; cmd(PV2_OP_ARM, 50, arm, 2); app_run(1100, &v, 1);
    a = find_ack(f0, PV2_OP_ARM, 50, NULL);
    CHECK(a && a->reason == PV2_R_MOTOR_LAYOUT && chk_state(f0, PV2_CHK_THRUST) == PV2_CK_FAIL, "outputs changed: restart first (%d)", a ? a->reason : -1);
    { uint8_t why; (void)params_set(119, 0.0f, &why); }
    /* ARM: checks fail (accelerometer never calibrated) -> CHECKS_FAILING */
    f0 = s_nf;
    cmd(PV2_OP_ARM, 20, arm, 2); app_run(40, &v, 1);
    a = find_ack(f0, PV2_OP_ARM, 20, NULL);
    CHECK(a && a->result == PV2_ACK_REJECTED && a->reason == PV2_R_CHECKS_FAILING, "arm blocked by checks (%d/%d)", a ? a->result : -1, a ? a->reason : -1);
    /* armRequireChecks = 0: arm, TAKEOFF accepted with the baro */
    const uint16_t idarc = 50; const float zero = 0.0f;
    memcpy(p, &idarc, 2); memcpy(p + 2, &zero, 4);
    cmd(PV2_OP_PARAM_SET, 21, p, 6); app_run(40, &v, 1);
    cmd(PV2_OP_ARM, 22, arm, 2); app_run(40, &v, 1);
    a = find_ack(f0, PV2_OP_ARM, 22, NULL);
    CHECK(a && a->result == PV2_ACK_OK, "arm ok (%d/%d)", a ? a->result : -1, a ? a->reason : -1);
    CHECK(find_event(f0, PV2_E_ARMED) == 1, "event 1");
    cmd(PV2_OP_ARM, 22, arm, 2); app_run(40, &v, 1);     /* repeat: cached ACK, not executed again */
    int nack; (void)find_ack(f0, PV2_OP_ARM, 22, &nack);
    CHECK(nack == 2 && find_event(f0, PV2_E_ARMED) == 1, "repeated ARM not executed twice");
    /* flash save refused while armed */
    cmd(PV2_OP_PARAM_SAVE, 23, NULL, 0); app_run(40, &v, 1);
    a = find_ack(f0, PV2_OP_PARAM_SAVE, 23, NULL);
    CHECK(a && a->result == PV2_ACK_REJECTED && a->reason == PV2_R_ARMED, "save armed refused");
    memcpy(p, &idfr, 2); memcpy(p + 2, &b1, 4);
    cmd(PV2_OP_PARAM_SET, 33, p, 6); app_run(40, &v, 1);
    a = find_ack(f0, PV2_OP_PARAM_SET, 33, NULL);
    CHECK(a && a->result == PV2_ACK_REJECTED && a->reason == PV2_R_ARMED && PARAM(P_FRAME) == 3.0f, "the frame does not change while armed");
    const uint16_t alt = 0;
    cmd(PV2_OP_TAKEOFF, 24, &alt, 2); app_run(40, &v, 1);
    a = find_ack(f0, PV2_OP_TAKEOFF, 24, NULL);
    CHECK(a && a->result == PV2_ACK_OK, "takeoff via app (%d/%d)", a ? a->result : -1, a ? a->reason : -1);
    {
        pv2_event_hdr_t h; int found = 0;
        for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_EVENT) { memcpy(&h, s_f[i].p, sizeof h); if (h.code == 3) { found = 1; break; } }
        CHECK(found && h.arg == 150, "EVENT 3 with the saved takeoffAlt (arg %d)", (int)h.arg);
    }
    /* KILL: event 70 CRITICAL x3 */
    const uint8_t kill[4] = { 0x4B, 0x49, 0x4C, 0x4C };
    f0 = s_nf;
    cmd(PV2_OP_KILL, 25, kill, 4); app_run(400, &v, 1);
    CHECK(find_event(f0, PV2_E_MOTOR_KILLED) == 3, "KILL event x3 (%d)", find_event(f0, PV2_E_MOTOR_KILLED));
    CHECK(find_event(f0, PV2_E_DISARMED) == 1, "disarmed");
    /* unknown opcode */
    cmd(0x5F, 26, NULL, 0); app_run(40, &v, 1);
    a = find_ack(f0, 0x5F, 26, NULL);
    CHECK(a && a->result == PV2_ACK_UNSUPPORTED, "unknown op");
    /* MOTOR_REVERSE: not done in software, said with its own reason (issue #61) */
    { const uint8_t m1 = 1; cmd(PV2_OP_MOTOR_REVERSE, 69, &m1, 1); app_run(40, &v, 1); }
    a = find_ack(f0, PV2_OP_MOTOR_REVERSE, 69, NULL);
    CHECK(a && a->result == PV2_ACK_REJECTED && a->reason == PV2_R_FIXED_DIRECTION, "MOTOR_REVERSE -> FIXED_DIRECTION (%d/%d)",
          a ? a->result : -1, a ? a->reason : -1);
    /* REQUEST POWER -> UNSUPPORTED (no ADC), REQUEST CAPS -> CAPS */
    const uint8_t rq = PV2_FT_POWER, rc2 = PV2_FT_CAPS;
    int fc0 = count_type(0, PV2_FT_CAPS);
    cmd(PV2_OP_REQUEST, 27, &rq, 1); cmd(PV2_OP_REQUEST, 28, &rc2, 1); app_run(40, &v, 1);
    CHECK(find_ack(f0, PV2_OP_REQUEST, 27, NULL)->result == PV2_ACK_UNSUPPORTED, "request power");
    CHECK(count_type(0, PV2_FT_CAPS) == fc0 + 1, "request caps");
    /* SET_NAME */
    const char nm[16] = "Banco";
    cmd(PV2_OP_SET_NAME, 29, nm, 16); app_run(40, &v, 1);
    {
        pv2_caps_t c; for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_CAPS) memcpy(&c, s_f[i].p, sizeof c);
        CHECK(!strcmp(c.name, "Banco"), "name %s", c.name);
        /* 16 bytes: 15 are kept, and a character of two bytes is not cut in half */
        cmd(PV2_OP_SET_NAME, 30, "ABCDEFGHIJKLMNOP", 16); app_run(40, &v, 1);
        for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_CAPS) memcpy(&c, s_f[i].p, sizeof c);
        CHECK(!memcmp(c.name, "ABCDEFGHIJKLMNO", 16), "name of 15 bytes");
        cmd(PV2_OP_SET_NAME, 31, "ABCDEFGHIJKLMN\xC3\xA8", 16); app_run(40, &v, 1);
        for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_CAPS) memcpy(&c, s_f[i].p, sizeof c);
        CHECK(!strcmp(c.name, "ABCDEFGHIJKLMN") && c.name[15] == 0, "whole characters");
    }
    /* the Flow board plugged in while disarmed: CAPS with TOF|FLOW, TAKEOFF ends in POS_HOLD */
    g_ext_sensors = PV2_S_TOF | PV2_S_FLOW;
    fc0 = count_type(0, PV2_FT_CAPS);
    app_run(40, &v, 1);
    CHECK(count_type(0, PV2_FT_CAPS) == fc0 + 1, "CAPS re-sent on a new sensor");
    {
        pv2_caps_t c; memcpy(&c, s_f[s_nf - 1].type == PV2_FT_CAPS ? s_f[s_nf - 1].p : s_f[s_nf - 1].p, sizeof c);
        for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_CAPS) memcpy(&c, s_f[i].p, sizeof c);
        CHECK((c.sensors & (PV2_S_TOF | PV2_S_FLOW)) == (PV2_S_TOF | PV2_S_FLOW), "CAPS sensors %04X", c.sensors);
    }
    /* the ESCs get their supply: CAPS with ESC_TLM; speed and temperature in MOTORS, not for the motor that does not answer */
    {
        pv2_caps_t c; pv2_motor_t m[4];
        memset(m, 0, sizeof m);
        for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_MOTORS) memcpy(m, s_f[i].p + 1, sizeof m);
        CHECK(m[0].rpm == 0xFFFFu && m[0].temp_c == -128, "ESCs without supply: not available (%u)", m[0].rpm);
        s_escs = 1u; fc0 = count_type(0, PV2_FT_CAPS); app_run(1200, &v, 1);
        for (int i = f0; i < s_nf; ++i) {
            if (s_f[i].type == PV2_FT_CAPS) memcpy(&c, s_f[i].p, sizeof c);
            if (s_f[i].type == PV2_FT_MOTORS) memcpy(m, s_f[i].p + 1, sizeof m);
        }
        CHECK(count_type(0, PV2_FT_CAPS) == fc0 + 1 && (c.sensors & PV2_S_ESC_TLM), "CAPS with ESC_TLM (%04X)", c.sensors);
        CHECK(m[0].rpm == 21071u && m[0].temp_c == 41 && m[1].rpm == 42142u && m[2].rpm == 0xFFFFu && m[2].temp_c == -128 && m[3].rpm == 0xFFFEu,
              "14 magnets: %u %u %u %u rpm", m[0].rpm, m[1].rpm, m[2].rpm, m[3].rpm);
        { uint8_t why; CHECK(params_set(120, 12.0f, &why) == PV2_ACK_OK, "motorPoles"); }
        s_escs = 1u; app_run(1200, &v, 1);
        for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_MOTORS) memcpy(m, s_f[i].p + 1, sizeof m);
        CHECK(m[0].rpm == 24583u, "12 magnets: %u", m[0].rpm);
        s_escs = 0u; fc0 = count_type(0, PV2_FT_CAPS); app_run(1200, &v, 1);
        for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_MOTORS) memcpy(m, s_f[i].p + 1, sizeof m);
        CHECK(m[0].rpm == 0xFFFFu && count_type(0, PV2_FT_CAPS) == fc0, "they stop answering: not available, the capability stays");
    }
    g_ext_sensors = 0;
    /* flash failure is reported, not hidden */
    g_flash_fail = 1;
    cmd(PV2_OP_PARAM_SAVE, 30, NULL, 0); app_run(40, &v, 1);
    a = find_ack(f0, PV2_OP_PARAM_SAVE, 30, NULL);
    CHECK(a && a->result == PV2_ACK_REJECTED, "flash error -> REJECTED");
    g_flash_fail = 0;
    /* STREAM_RATES: FLIGHT at 2 Hz for this session */
    const uint8_t rates[5] = { 2, 0, 0, 0, 0 };
    cmd(PV2_OP_STREAM_RATES, 31, rates, 5); app_run(40, &v, 1);
    f0 = s_nf;
    app_run(2000, &v, 1);
    CHECK(count_type(f0, PV2_FT_FLIGHT) >= 3 && count_type(f0, PV2_FT_FLIGHT) <= 5, "STREAM_RATES: FLIGHT 2 Hz (%d in 2 s)", count_type(f0, PV2_FT_FLIGHT));
    /* the AppTask says that it is alive: without it for 10 s the watchdog is not fed any more */
    CHECK(!fc_app_stuck(now) && fc_app_stuck(now + FC_APP_STUCK_MS + 100u), "the AppTask is watched");
    /* new connection: the cache restarts, CAPS/INIT/CHECKS again */
    tlm_ble_set_state(TLM_BLE_CONNECTED);
    tlm_ble_set_state(TLM_BLE_STREAMING);
    f0 = s_nf;
    app_run(20, &v, 1);
    CHECK(s_nf - f0 >= 3 && s_f[f0].type == PV2_FT_CAPS && s_f[f0 + 1].type == PV2_FT_INIT && s_f[f0 + 2].type == PV2_FT_CHECKS, "re-subscribe order");
    CHECK(find_event(f0, PV2_E_FC_RESTARTED) == 0, "armed since: the old restart is not told again");
    /* ... and the stream rates are the defaults again */
    f0 = s_nf;
    app_run(2000, &v, 1);
    CHECK(count_type(f0, PV2_FT_FLIGHT) >= 18, "new session: FLIGHT back at 10 Hz (%d in 2 s)", count_type(f0, PV2_FT_FLIGHT));

    /* an ELRS receiver (CRSF): CAPS radio bit, SYSTEM link statistics, CHECKS item 6 */
    {
        rc_input_init();
        (void)rc_input_configure(RC_PROTO_CRSF, RC_MAP_AETR);
        uint8_t fr[26] = { CRSF_ADDR_FC, 24, CRSF_T_RC_CHANNELS };
        for (int b = 0; b < 22; ++b) fr[3 + b] = 0;            /* all channels 172 (stick bottom) is fine */
        fr[25] = rc_crsf_crc8(&fr[2], 23);
        uint8_t ls[14] = { CRSF_ADDR_FC, 12, CRSF_T_LINK_STATS, 62, 70, 88, 7, 0, 2, 3, 80, 100, 6 };
        ls[13] = rc_crsf_crc8(&ls[2], 11);
        f0 = s_nf;
        for (int k = 0; k < 300; ++k) {                        /* 600 ms of frames at 500 Hz, link stats at 10 Hz */
            rc_input_feed(fr, 26, now);
            if (k % 50 == 0) rc_input_feed(ls, 14, now);
            rc_input_service(now);
            app_run(2, &v, 1);
        }
        app_run(1000, &v, 1);                                  /* the receiver keeps sending */
        int caps_radio = 0, lq = -1, rssi = 0, item6 = -1, val6 = -1, sys_len = -1, heap = -1, stk = -1;
        for (int i = f0; i < s_nf; ++i) {
            if (s_f[i].type == PV2_FT_CAPS) { pv2_caps_t c; memcpy(&c, s_f[i].p, sizeof c); caps_radio = !!(c.sensors & PV2_S_ELRS); }
            if (s_f[i].type == PV2_FT_SYSTEM) {
                pv2_system_t y; memcpy(&y, s_f[i].p, sizeof y); lq = y.lq; rssi = y.rssi;
                sys_len = s_f[i].len; heap = y.heap_min_free; stk = y.stack_min_free;
            }
            if (s_f[i].type == PV2_FT_CHECKS) {
                const uint8_t n = s_f[i].p[1];
                for (uint8_t k = 0; k < n; ++k) if (s_f[i].p[2 + 4 * k] == PV2_CHK_RADIO) { item6 = s_f[i].p[3 + 4 * k]; int16_t vv; memcpy(&vv, &s_f[i].p[4 + 4 * k], 2); val6 = vv; }
            }
        }
        CHECK(caps_radio, "receiver seen: CAPS radio bit");
        CHECK(lq == 88 && rssi == -62, "SYSTEM lq %d rssi %d from the CRSF link statistics", lq, rssi);
        CHECK(sys_len == 31 && heap == 0xFFFF && stk == 0xFFFF, "SYSTEM 31 B; memory health n/a without an RTOS (len %d)", sys_len);
        CHECK(item6 == PV2_CK_WARN && val6 == (88 | PV2_CHKV_RADIO_NO_KILL), "CHECKS 6 without a KILL switch: %d, value %d", item6, val6);
        uint8_t why;
        f0 = s_nf;
        CHECK(params_set(121u, 1.0f, &why) == PV2_ACK_OK, "rcKillSw");
        app_run(1200, &v, 1);
        for (int i = f0; i < s_nf; ++i) {
            if (s_f[i].type != PV2_FT_CHECKS) continue;
            for (uint8_t k = 0; k < s_f[i].p[1]; ++k) if (s_f[i].p[2 + 4 * k] == PV2_CHK_RADIO) { item6 = s_f[i].p[3 + 4 * k]; int16_t vv; memcpy(&vv, &s_f[i].p[4 + 4 * k], 2); val6 = vv; }
        }
        CHECK(!(val6 & PV2_CHKV_RADIO_NO_KILL), "CHECKS 6 with a KILL switch: value %d", val6);
        (void)params_set(121u, 0.0f, &why);
        rc_input_init();                                       /* no receiver for the following tests */
    }
}

static void test_ble_priority(void)
{
    /* HI frames (ACK) overtake LO frames (STATE) at a frame boundary */
    tlm_ble_reset();
    tlm_ble_set_state(TLM_BLE_STREAMING);
    tlm_ble_open_streams();
    uint8_t f[128], st[71] = { 0 };
    const size_t n = tlm_encode(PV2_FT_STATE, st, sizeof st, f, sizeof f);
    for (int i = 0; i < 20; ++i) (void)tlm_ble_push(f, (uint16_t)n);
    uint8_t b[20];
    (void)tlm_ble_peek(b, sizeof b); tlm_ble_consume(20);          /* a STATE frame half sent */
    const size_t na = pv2_ack(0x12, 1, 0, 0, f, sizeof f);
    (void)tlm_ble_push_hi(f, (uint16_t)na);
    uint8_t out[300];
    const uint16_t k = tlm_ble_peek(out, sizeof out);
    tlm_ble_consume(k);
    /* the rest of the STATE frame (77 - 20 = 57 bytes), then the ACK */
    CHECK(k > 57 + 10 && out[57] == 0xA5 && out[59] == PV2_FT_ACK, "ACK right after the partial frame");
    /* LO full does not block HI */
    tlm_ble_reset(); tlm_ble_set_state(TLM_BLE_STREAMING); tlm_ble_open_streams();
    int lo = 0; while (tlm_ble_push(f, (uint16_t)n) == 0 && lo < 1000) lo++;
    CHECK(tlm_ble_push_hi(f, (uint16_t)na) == 0, "HI accepted with LO full (%d LO frames)", lo);
}

/* ------------------------------------------------------------ flight board with a BLE bridge */
static uint8_t  s_refuse, s_latch;
static uint32_t s_motor_off, s_test_off;
static uint8_t board_refusal(uint8_t op) { (void)op; return s_refuse; }
static uint8_t kill_take(void) { const uint8_t k = s_latch; s_latch = 0u; return k; }
static void    arm_cb(uint8_t on) { if (!on) s_motor_off++; }
static void    test_cb(uint8_t m, float duty) { (void)duty; if (!m) s_test_off++; }

static void bridge_setup(void)
{
    fc_setup(PV2_S_IMU | PV2_S_BARO);
    const fc_config_t c = { PV2_S_IMU | PV2_S_BARO, 4, 1, arm_cb, test_cb, NULL, 0, NULL, board_refusal, kill_take };
    fc_init(&c);
    fc_set_ground_info(1, 0, 0);
    s_refuse = s_latch = 0u;
    s_motor_off = s_test_off = 0u;
    now += 2000;
}

static void ground(fc_vert_t *v) { memset(v, 0, sizeof *v); v->valid = 1; v->cos_tilt = 1; v->v_cell = 4.1f; v->f_g = 1.0f; }
static void idle(uint32_t ms, const fc_vert_t *v) { while (ms) { ms -= 4; now += 4; heartbeat(); fc_service(now, 1, v); } }
static uint8_t armed_core(void) { fc_state_t s; fc_snapshot(&s); return s.armed; }
static void put(uint8_t op, const void *p, uint8_t n)
{
    fc_cmd_t c; memset(&c, 0, sizeof c);
    c.op = op; c.len = n; if (n) memcpy(c.p, p, n);
    (void)fc_post(&c);
}

static void test_board_refusal(void)
{
    static const uint8_t mg[2] = { 0xA5, 0x5A }, h[2] = { 100, 0 }, mt[5] = { 1, 8, 0xD0, 0x07, 0x50 };
    fc_vert_t v; ground(&v);
    bridge_setup(); idle(100, &v);
    s_refuse = PV2_R_NO_BRIDGE;
    fc_res_t r = post(PV2_OP_ARM, 1, mg, 2, &v);   CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_NO_BRIDGE, "ARM %u/%u", r.result, r.reason);
    r = post(PV2_OP_LAUNCH, 2, mg, 2, &v);         CHECK(r.reason == PV2_R_NO_BRIDGE, "LAUNCH %u/%u", r.result, r.reason);
    r = post(PV2_OP_TAKEOFF, 3, h, 2, &v);         CHECK(r.reason == PV2_R_NO_BRIDGE, "TAKEOFF %u/%u", r.result, r.reason);
    r = post(PV2_OP_MOTOR_TEST, 4, mt, 5, &v);     CHECK(r.reason == PV2_R_NO_BRIDGE, "MOTOR_TEST %u/%u", r.result, r.reason);
    r = post(PV2_OP_KILL, 5, "KILL", 4, &v);       CHECK(r.result == PV2_ACK_OK, "KILL always");
    s_refuse = 0u;
    r = post(PV2_OP_ARM, 6, mg, 2, &v);            CHECK(r.result == PV2_ACK_OK && armed_core(), "bridge back: ARM %u/%u", r.result, r.reason);
    s_refuse = PV2_R_NO_BRIDGE;
    idle(1000, &v);                                CHECK(armed_core(), "the bridge lost after ARM does not disarm (F1 decides)");
    r = post(PV2_OP_DISARM, 7, NULL, 0, &v);       CHECK(r.result == PV2_ACK_OK, "DISARM always");
}

static void test_kill_latch(void)
{
    static const uint8_t mg[2] = { 0xA5, 0x5A }, mt[5] = { 1, 8, 0xD0, 0x07, 0x50 };
    fc_vert_t v; ground(&v);
    bridge_setup(); idle(100, &v);
    fc_res_t r = post(PV2_OP_ARM, 1, mg, 2, &v);
    CHECK(r.result == PV2_ACK_OK && armed_core(), "armed %u/%u", r.result, r.reason);
    idle(200, &v); (void)drain_events(0);

    /* the latch acts at this step, before the ARM already queued; its own command comes later */
    s_latch = 1u; s_motor_off = 0u;
    put(PV2_OP_ARM, mg, 2);
    now += 4; fc_service(now, 1, &v);
    CHECK(!armed_core() && s_motor_off > 0u, "disarmed by the latch, not armed again by the older ARM");
    CHECK(drain_events(PV2_E_MOTOR_KILLED) == 1, "one event");
    while (fc_take_result(&r)) { }
    idle(300, &v);
    r = post(PV2_OP_ARM, 2, mg, 2, &v); CHECK(r.result == PV2_ACK_REJECTED && !armed_core(), "still waiting for the KILL command");
    s_latch = 1u; idle(4, &v);          CHECK(drain_events(PV2_E_MOTOR_KILLED) == 0, "a repetition is not another event");
    r = post(PV2_OP_KILL, 3, "KILL", 4, &v);
    CHECK(r.result == PV2_ACK_OK && drain_events(PV2_E_MOTOR_KILLED) == 0, "its command: only the ACK");
    r = post(PV2_OP_ARM, 4, mg, 2, &v); CHECK(r.result == PV2_ACK_OK && armed_core(), "an ARM after it %u/%u", r.result, r.reason);

    /* a KILL a moment after: armed again, so it is a new one */
    s_latch = 1u; idle(4, &v);
    CHECK(!armed_core() && drain_events(PV2_E_MOTOR_KILLED) == 1, "KILL right after the new ARM");
    /* the command never comes (queue full): 1 s */
    idle(980, &v);
    r = post(PV2_OP_ARM, 5, mg, 2, &v); CHECK(r.result == PV2_ACK_REJECTED, "0.98 s: refused");
    idle(40, &v);
    r = post(PV2_OP_ARM, 6, mg, 2, &v); CHECK(r.result == PV2_ACK_OK, "1 s: accepted %u/%u", r.result, r.reason);
    r = post(PV2_OP_DISARM, 7, NULL, 0, &v);

    /* the motor test stops too */
    idle(100, &v);
    { uint8_t why; (void)params_set(119, 4.0f, &why); }
    r = post(PV2_OP_MOTOR_TEST, 9, mt, 5, &v); CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_MOTOR_LAYOUT, "outputs changed, not restarted: no motor test %u/%u", r.result, r.reason);
    { uint8_t why; (void)params_set(119, 0.0f, &why); }
    r = post(PV2_OP_MOTOR_TEST, 8, mt, 5, &v); CHECK(r.result == PV2_ACK_OK, "MOTOR_TEST %u/%u", r.result, r.reason);
    s_test_off = 0u; s_latch = 1u; idle(4, &v);
    CHECK(s_test_off > 0u, "KILL stops the motor test");
}

static int32_t event_arg(uint16_t code, int *n)
{
    fc_event_t e; int32_t a = -1; *n = 0;
    while (fc_take_event(&e)) if (e.code == code) { a = e.arg; ++*n; }
    return a;
}

static void test_bridge_resets(void)
{
    static const uint8_t mg[2] = { 0xA5, 0x5A };
    int n;
    fc_vert_t v; ground(&v);
    bridge_setup(); idle(100, &v); (void)drain_events(0);
    fc_bridge_resets(2u); idle(100, &v);
    int32_t a = event_arg(PV2_E_BRIDGE_RESET, &n);
    CHECK(n == 1 && a == 2, "BRIDGE_RESET %d times, %d", n, (int)a);
    fc_res_t r = post(PV2_OP_ARM, 1, mg, 2, &v); CHECK(r.result == PV2_ACK_OK, "armed");
    fc_bridge_resets(5u); idle(100, &v);
    r = post(PV2_OP_DISARM, 2, NULL, 0, &v);
    a = event_arg(PV2_E_FLIGHT_RECORD, &n);
    CHECK(n == 1 && ((a >> 28) & 7) == 3, "record: %d resets in this flight", (int)((a >> 28) & 7));
    fc_setup(0);
}

/* ------------------------------------------------------------ stop of the motors whatever stops working */
static void stop_setup(void)
{
    static const uint8_t mg[2] = { 0xA5, 0x5A };
    bridge_setup();
    appl_reset();
    const fc_config_t c = { PV2_S_IMU | PV2_S_BARO, 4, 1, arm_cb, test_cb, NULL, 0, NULL, board_refusal, appl_kill_take };
    fc_init(&c);
    fc_set_ground_info(1, 0, 0);
    fc_vert_t v; ground(&v);
    fc_app_alive(now); idle(100, &v); fc_app_alive(now);
    const fc_res_t r = post(PV2_OP_ARM, 1, mg, 2, &v);
    CHECK(r.result == PV2_ACK_OK && armed_core(), "armed %u/%u", r.result, r.reason);
    (void)drain_events(0);
}

/* the queue of the commands is full and nobody empties it: KILL works all the same */
static void test_kill_direct(void)
{
    fc_vert_t v; ground(&v);
    stop_setup();
    for (uint8_t k = 0; k < 64u; ++k) cmd(PV2_OP_PARAM_LIST, k, NULL, 0);
    cmd(PV2_OP_KILL, 1, "KIL1", 4);
    now += 4; fc_service(now, 1, &v);
    CHECK(armed_core(), "a KILL with the wrong word does nothing");
    cmd(PV2_OP_KILL, 2, "KILL", 4);
    now += 4; fc_service(now, 1, &v);
    CHECK(!armed_core() && drain_events(PV2_E_MOTOR_KILLED) == 1, "KILL at the next step of the core");
    CHECK(!appl_kill_take(), "taken once");
}

/* the frames of the app still arrive, but the task that executes the commands has stopped */
static void test_app_task_stopped(void)
{
    fc_vert_t v; ground(&v);
    stop_setup();
    for (int k = 0; k < 8; ++k) { idle(200, &v); fc_app_alive(now); }
    CHECK(armed_core() && !fc_app_stuck(now), "alive: nothing happens");
    int n;
    idle(FC_GROUND_DISARM_MS - 100u, &v); CHECK(armed_core(), "not yet");
    idle(200, &v);
    CHECK(!armed_core(), "stopped for 3 s on the ground: disarmed");
    CHECK(event_arg(PV2_E_DISARMED, &n) == PV2_DISARM_APP_LINK && n == 1, "cause: link of the app");
    CHECK(!fc_app_stuck(now), "a flash save takes seconds: no reset yet");
    idle(FC_APP_STUCK_MS, &v);
    CHECK(fc_app_stuck(now), "disarmed and stopped for 10 s: the watchdog resets");
    fc_app_alive(now); CHECK(!fc_app_stuck(now), "back");

    /* in the air: as the app silent, and never a reset */
    stop_setup();
    g_fc_dbg_in_air = 1u; v.h = 1.0f;
    for (int k = 0; k < 5; ++k) { idle(200, &v); fc_app_alive(now); }
    fc_state_t s; fc_snapshot(&s);
    CHECK(s.in_air && !(s.failsafe & PV2_FS_APP_LINK), "flying");
    idle(FC_FS_SHORT_MS + 100u, &v); fc_snapshot(&s);
    CHECK((s.failsafe & PV2_FS_APP_LINK) && s.autom != PV2_AUTO_NONE, "failsafe of the app link (auto %u)", s.autom);
    idle(FC_APP_STUCK_MS, &v);
    CHECK(!armed_core() || !fc_app_stuck(now), "no reset while armed");
    g_fc_dbg_in_air = 0u;
}

/* the same bad number for n steps: 1 if still armed */
static uint8_t bad_number(int n, int gyro_bad, int q_bad)
{
    const float q0[4] = { 1, 0, 0, 0 }, g0[3] = { 0, 0, 0 };
    float q[4] = { 1, 0, 0, 0 }, g[3] = { 0, 0, 0 };
    fc_vert_t v; ground(&v);
    stop_setup();
    ctrl_init(); now += 4; fc_service(now, 1, &v);
    ctrl_steps(48, q0, g0);
    CHECK(ctrl_motor_pct(0) > 0u, "motors at idle");
    if (gyro_bad) g[1] = NAN;
    if (q_bad) q[2] = INFINITY;
    ctrl_steps(n, q, g);
    CHECK(ctrl_motor_pct(0) == 0u && ctrl_motor_pct(3) == 0u, "motors off at once");
    now += 4; fc_service(now, 1, &v);
    return armed_core();
}

static void test_bad_number(void)
{
    int n;
    CHECK(bad_number(4, 1, 0), "a few steps: motors off, still armed");
    CHECK(!bad_number(40, 1, 0), "gyro: disarmed");
    CHECK(event_arg(PV2_E_DISARMED, &n) == PV2_DISARM_CONTROL && n == 1, "cause: control");
    CHECK(!bad_number(40, 0, 1), "attitude: disarmed");
}

/* the law gives a number that is not one with good sensors: it goes through the mixer to the check on the duty */
static void test_bad_law(void)
{
    static const mixer_cfg_t mc = { 0.05f, 0.5f };
    const float bad_t[3] = { 0.0f, NAN, 0.0f }, no_t[3] = { 0, 0, 0 }, bad_m[4] = { 0.3f, NAN, 0.3f, 0.3f };
    ctl_cmd_t c; mixer_out_t o;
    ctl_set_thrust_torque(NAN, no_t); ctl_io_take_cmd(&c);
    mixer_run(c.collective, c.torque, 4.0f, &mc, &o);
    CHECK(isnan(o.duty[0]) && isnan(o.duty[3]), "collective");
    ctl_set_thrust_torque(0.4f, bad_t); ctl_io_take_cmd(&c);
    mixer_run(c.collective, c.torque, 4.0f, &mc, &o);
    CHECK(isnan(o.duty[0]), "torque");
    ctl_set_motor_thrust(bad_m); ctl_io_take_cmd(&c);
    mixer_direct(c.motor, 4.0f, &mc, &o);
    CHECK(isnan(o.duty[1]), "one motor");
}

static void test_restart(void)
{
    rst_record_t r;
    memset(&r, 0xA7, sizeof r);
    CHECK(!rst_valid(&r) && rst_reason(&r, 0u) == RST_WELL, "power-on: random RAM is not a record");
    CHECK(rst_reason(&r, 1u) == RST_WATCHDOG, "the flag of the watchdog is enough");
    rst_clear(&r);
    CHECK(rst_valid(&r) && rst_reason(&r, 0u) == RST_WELL, "button or update");
    r.armed = 1u; rst_seal(&r);
    CHECK(rst_reason(&r, 0u) == RST_ARMED && rst_reason(&r, 1u) == RST_WATCHDOG, "armed until the reset");
    r.reason = RST_STACK; rst_seal(&r);
    CHECK(rst_reason(&r, 1u) == RST_STACK, "the fault says more than the watchdog");
    r.pc ^= 4u; CHECK(!rst_valid(&r), "a record changed by the reset");
    CHECK(rst_event_arg(RST_FAULT, 0x08012345u) == 0x01012345u, "address");
    CHECK(rst_event_arg(RST_WATCHDOG, 0u) == 0x05000000u, "no address");
    CHECK(rst_event_arg(RST_FAULT, 0x20001000u) == 0x01000000u, "jump out of the flash");
    CHECK(rst_event_arg(RST_WELL, 0x08012345u) == 0u, "nothing to say");
}

int main(void)
{
    test_frame_profile();
    s_bin = fopen("frames.bin", "wb");
    test_ack_cache();
    test_flash_or_armed();
    test_takeoff_rules();
    test_indoor_rules();
    test_board_refusal();
    test_kill_latch();
    test_bridge_resets();
    test_kill_direct();
    test_app_task_stopped();
    test_bad_number();
    test_bad_law();
    test_restart();
    test_mag_hold();
    test_takeoff_land();
    test_touchdown_no_tof();
    test_imu_watch();
    test_no_hover_learning_dbg();
    test_disarm_causes();
    test_takeoff_tof();
    test_app_link_one_clock();
    test_app_link_failsafe();
    test_app_link_late();
    test_manual_collective();
    test_no_alt_estimate();
    test_dbg_no_alt();
    test_ctrl_loop();
    test_radio();
    test_radio_indoor();
    test_hover_timeout();
    test_radio_switches();
    test_pos_hold_flags();
    test_speed_cap();
    test_launch_core();
    test_launch_usb();
    test_ctl_api();
    test_flip_core();
    test_alt_est();
    test_drivers();
    test_checks_flow();
    test_app();
    if (s_bin) fclose(s_bin);
    s_bin = NULL;
    test_ble_priority();
    printf("%d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
