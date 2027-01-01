/**
 * The motors as a loudspeaker on the ground (motor_tones.c, fc_tones.c): which tone, when, and above all when none.
 * The flight core flies on the vertical simulation of vert_sim.h; the outputs are a function that counts.
 */
#include "vert_sim.h"
#include "fc_int.h"
#include "motor_select.h"

typedef struct { uint32_t n, fall, siren, ms[32]; uint8_t motor[32], busy, in_flight; } heard_t;
static heard_t H;
static sim_t   S;
static uint8_t s_usb;

static uint8_t tone(uint8_t motor, uint8_t t)
{
    if (H.busy) return 0u;
    H.in_flight |= s_motors;
    H.ms[H.n % 32u] = S.t; H.motor[H.n % 32u] = motor; H.n++;
    if (t == MTN_FALL) H.fall++;
    if (t == MTN_SIREN) H.siren++;
    return 1u;
}
static uint8_t usb(void) { return s_usb; }

static void set_up(void)
{
    memset(&H, 0, sizeof H);
    s_usb = 0u;
    sim_init(&S, 0.195f, 0.20f, BARO | TOF);
    g_fc_cfg.motor_tone = tone;
    g_fc_cfg.usb_host = usb;
    (void)ml_boot(4u);
    run(&S, 1000);
}
static void forget(void) { const uint8_t b = H.busy; memset(&H, 0, sizeof H); H.busy = b; }

static int ask(uint8_t op, const void *p, uint8_t n)          /* result << 8 | reason */
{
    fc_res_t r;
    while (fc_take_result(&r)) { }
    cmd(op, p, n);
    run(&S, 4);
    return fc_take_result(&r) ? (r.result << 8 | r.reason) : -1;
}
static int find(uint8_t s) { return ask(PV2_OP_FIND, &s, 1); }
static int arm_now(void) { static const uint8_t m[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 }; return ask(PV2_OP_ARM, m, 2); }
static int kill(void) { return ask(PV2_OP_KILL, "KILL", 4); }
#define OK        (PV2_ACK_OK << 8)
#define REJ(why)  (PV2_ACK_REJECTED << 8 | (why))

/* ------------------------------------------------------------ the module */
static void test_module(void)
{
    mtn_t m = { 0 };
    mtn_in_t in = { .motors = 0x0Au, .batt = 1u };            /* motors 2 and 4 */
    uint32_t t = 0xFFFFFF00u;                                 /* the clock wraps */
    static const uint8_t WANT[4] = { 2u, 4u, 2u, 4u };
    for (int i = 0; i < 4; ++i) {
        mtn_out_t o = mtn_step(&m, &in, t);
        CHECK(o.tone == MTN_FALL && o.motor == WANT[i], "faulty motors in turn: %u", o.motor);
        mtn_played(&m, &o, t);
        CHECK(mtn_step(&m, &in, t + MTN_WARN_MS - 1u).tone == MTN_NONE, "10 s between two");
        t += MTN_WARN_MS;
    }
    in.motors = 0u;
    CHECK(mtn_step(&m, &in, t - MTN_WARN_MS + 1999u).tone == MTN_NONE && mtn_step(&m, &in, t - MTN_WARN_MS + 2000u).tone == MTN_FALL, "another reason: 2 s");
    in.refused = 1u;
    CHECK(mtn_step(&m, &in, t - MTN_WARN_MS + 1u).tone == MTN_FALL && mtn_step(&m, &in, t).motor == 0u, "ARM refused: at once, all the motors");
    in.find = 1u;
    CHECK(mtn_step(&m, &in, t - MTN_WARN_MS + 1u).tone == MTN_SIREN, "FIND comes first, at once");
    const mtn_in_t none = { 0 };
    CHECK(mtn_step(&m, &none, t + 100000u).tone == MTN_NONE, "no reason, no tone");
}

/* ------------------------------------------------------------ ARM refused */
static void test_refused(void)
{
    set_up();
    fc_set_ground_info(1, 1, 0);
    CHECK(arm_now() == REJ(PV2_R_BATTERY_LOW), "refused");
    run(&S, 30000);
    CHECK(H.n == 1u && H.fall == 1u && H.motor[0] == 0u, "one tone: %u", (unsigned)H.n);
    H.busy = 1u; (void)arm_now(); H.busy = 0u; run(&S, 5000);
    CHECK(H.n == 1u, "the outputs cannot now: not later either");
    fc_set_ground_info(1, 0, 0);
    forget();
    CHECK(arm_now() == OK, "ARM");
    (void)arm_now(); run(&S, 3000);
    CHECK(H.n == 0u, "accepted, and refused because armed: silent");
}

/* ------------------------------------------------------------ FIND */
static void test_find(void)
{
    set_up();
    CHECK(find(12u) == OK, "FIND");
    run(&S, 30000);
    CHECK(H.n == 3u && H.siren == 3u && H.ms[1] - H.ms[0] >= 5000u && H.ms[1] - H.ms[0] <= 5004u, "12 s: three sirens, %u", (unsigned)H.n);
    forget();
    (void)find(60u); run(&S, 7000); CHECK(find(0u) == OK, "stop"); run(&S, 20000);
    CHECK(H.n == 2u, "stopped: %u", (unsigned)H.n);
    CHECK(find(121u) == (PV2_ACK_INVALID << 8 | PV2_R_OUT_OF_RANGE) && ask(PV2_OP_FIND, NULL, 0) == PV2_ACK_INVALID << 8, "too long, no time");
    (void)set(124, 0.0f);
    forget(); CHECK(find(4u) == OK, "FIND with motorTones 0"); run(&S, 5000);
    CHECK(H.siren == 1u, "an order plays anyway");
    /* ARM ends it */
    forget(); (void)find(60u); CHECK(arm_now() == OK, "ARM"); run(&S, 500);
    CHECK(find(60u) == REJ(PV2_R_ARMED), "armed: refused");
    (void)ask(PV2_OP_DISARM, NULL, 0); forget(); run(&S, 12000);
    CHECK(H.n == 0u, "not again after the disarm");
    /* who refuses it */
    fc_set_ground_info(1, 0, 1); CHECK(find(9u) == REJ(PV2_R_CALIBRATING), "calibration"); fc_set_ground_info(1, 0, 0);
    fc_set_fw_busy(1u); CHECK(find(9u) == REJ(PV2_R_FW_UPDATE), "firmware update"); fc_set_fw_busy(0u);
    s_usb = 1u; CHECK(find(9u) == REJ(PV2_R_USB_CONNECTED), "cable"); s_usb = 0u;
    g_fc_cfg.motor_tone = NULL; CHECK(find(9u) == REJ(PV2_R_MOTORS_DISABLED), "no outputs");
    CHECK(H.n == 0u, "silent");
}

/* ------------------------------------------------------------ silence, whatever the reason */
static void test_quiet(void)
{
    for (int why = 0; why < 5; ++why) {
        set_up();
        CHECK(find(120u) == OK, "FIND"); run(&S, 100);
        forget();
        for (int k = 0; k < 12000; ++k) {
            switch (why) {
            case 0: fc_set_ground_info(1, 0, 1); break;
            case 1: fc_set_fw_busy(1u); break;
            case 2: s_usb = 1u; break;
            case 3: fc.test_motor = 1u; fc.test_until = S.t + 50u; break;     /* motor test */
            default: if (!k) CHECK(fc_flash_begin() == 0, "flash"); break;
            }
            step_1ms(&S);
        }
        CHECK(H.n == 0u, "reason %d: %u tones", why, (unsigned)H.n);
    }
}

static void test_kill(void)
{
    set_up();
    fc.bad_motors = 1u; fc.radio_kill = 1u;                   /* the switch of the radio: test_rc.c, test_main.c */
    fci_tones(S.t);
    CHECK(H.n == 0u && fci_find_refusal() == PV2_R_RADIO_KILL, "KILL switch on: silent");
    fc.radio_kill = 0u; fci_tones(S.t);
    CHECK(H.n == 1u, "off again: the fault is heard");
    set_up();
    fc.bad_motors = 1u;
    (void)find(120u); run(&S, 100);
    forget();
    CHECK(kill() == OK, "KILL");
    run(&S, 30000);
    CHECK(H.n == 0u, "after a KILL: %u tones", (unsigned)H.n);
    fc_set_ground_info(1, 1, 0);
    (void)arm_now(); run(&S, 100);
    CHECK(H.n == 1u, "the next ARM, refused, is heard");
}

/* ------------------------------------------------------------ warnings that repeat */
static void batt(uint8_t level) { const fc_batt_sig_t b = { 1u, level, 3500u }; (void)fc_batt_signal(&b); }
static void alive(uint32_t ms) { while (ms--) { fc_batt_heartbeat(S.t); step_1ms(&S); } }

static void test_battery(void)
{
    set_up();
    g_fc_cfg.batt_monitor = 1u;
    batt(PV2_BATT_LOW); alive(25000);
    CHECK(H.n == 0u, "low: the drone can still arm, silent");
    batt(PV2_BATT_CRITICAL); alive(25000);
    CHECK(H.n == 3u && H.fall == 3u && H.motor[1] == 0u, "critical: every 10 s, %u", (unsigned)H.n);
    (void)set(124, 0.0f); forget(); alive(25000);
    CHECK(H.n == 0u, "motorTones 0");
    (void)set(124, 1.0f); run(&S, 25000);
    CHECK(H.n <= 1u, "the monitor has stopped: unknown is not critical, %u", (unsigned)H.n);
}

static void test_faulty(void)
{
    set_up();
    fc.bad_motors = 4u;
    run(&S, 25000);
    CHECK(H.n == 3u && H.motor[0] == 3u && H.motor[1] == 3u && H.motor[2] == 3u, "motor 3 only, %u", (unsigned)H.n);
    CHECK(arm_now() == OK && !fc.bad_motors, "ARM forgets it");
    /* X8: ESC A out of the mixer until the restart */
    set_up();
    (void)set(111, 4.0f); (void)ml_boot(8u);
    ml_lose(0u);
    run(&S, 45000);
    unsigned m = 0u;
    for (unsigned i = 0; i < H.n && i < 32u; ++i) m |= 1u << (H.motor[i] - 1u);
    CHECK(H.n == 5u && m == ml_on_esc(ml_now()->layout, ml_now()->out, 0u), "ESC A lost: its motors in turn, mask %02x", m);
    (void)set(111, 0.0f); (void)ml_boot(4u);
}

/* ------------------------------------------------------------ a flight that ends without a link */
static void fly(void)
{
    set_up();
    arm(&S); takeoff(&S, 150); run(&S, 7000);
    fc_state_t st; fc_snapshot(&st);
    CHECK(st.in_air, "flying");
}
static uint32_t wait_disarm(void)
{
    const uint32_t end = S.t + 40000u;
    const int n = S.n_disarmed;
    while (S.n_disarmed == n && S.t < end) step_1ms(&S);
    CHECK(S.n_disarmed == n + 1, "down and disarmed");
    return S.t;
}

static void test_lost(void)
{
    fly();
    S.app = 0u;
    (void)wait_disarm(); run(&S, 21000);
    CHECK(H.siren >= 3u && !H.fall && !H.in_flight, "lost: %u sirens", (unsigned)H.siren);
    S.app = 1u; run(&S, 1000); forget(); run(&S, 20000);
    CHECK(H.n == 0u, "found: silent");
    S.app = 0u; run(&S, 60000);
    CHECK(H.n == 0u, "and for good: the pilot closes the app");

    fly();                                                    /* a normal end, then the app is closed */
    (void)ask(PV2_OP_LAND, NULL, 0); (void)wait_disarm();
    S.app = 0u; run(&S, 60000);
    CHECK(H.n == 0u, "landed with the link: %u tones", (unsigned)H.n);

    fly();                                                    /* a crash, and the link goes 20 s later */
    fci_disarm(PV2_DISARM_CRASH); run(&S, 20000);
    CHECK(H.n == 0u, "crashed, the app is there: it can ask for FIND");
    S.app = 0u; run(&S, 20000);
    CHECK(H.siren >= 1u, "then the link goes: siren");

    fly();                                                    /* a crash, picked up, the app closed after 70 s */
    fci_disarm(PV2_DISARM_CRASH); run(&S, 70000);
    S.app = 0u; run(&S, 60000);
    CHECK(H.n == 0u, "a crash long ago: silent");

    fly();
    (void)set(124, 0.0f); S.app = 0u;
    (void)wait_disarm(); run(&S, 30000);
    CHECK(H.n == 0u, "motorTones 0: no siren by itself");
}

int main(void)
{
    test_module();
    test_refused();
    test_find();
    test_quiet();
    test_kill();
    test_battery();
    test_faulty();
    test_lost();
    printf("tones: %d ok, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
