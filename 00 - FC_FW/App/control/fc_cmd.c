/**
 * @file  fc_cmd.c
 * @brief Flight core: commands of the app and of the radio switches, KILL.
 */
#include "fc_int.h"
#include "ctl_api.h"
#include "motor_select.h"
#include "rc_switches.h"

static void ok(const fc_cmd_t *c)                   { fci_result(c, PV2_ACK_OK, PV2_R_NONE); }
static void reject(const fc_cmd_t *c, uint8_t why)  { fci_result(c, PV2_ACK_REJECTED, why); }
static void invalid(const fc_cmd_t *c, uint8_t why) { fci_result(c, PV2_ACK_INVALID, why); }

/* the commands that can start a motor or a manoeuvre */
static uint8_t is_start(uint8_t op)
{
    return (uint8_t)(op == PV2_OP_ARM || op == PV2_OP_LAUNCH || op == PV2_OP_TAKEOFF || op == PV2_OP_FLIP || op == PV2_OP_MOTOR_TEST ||
                     op == PV2_OP_STAND);
}

/* motors off and disarmed, in any state */
static void kill_now(void)
{
    if (g_fc_cfg.motors_arm) g_fc_cfg.motors_arm(0u);     /* motors off before anything else */
    fci_disarm(PV2_DISARM_KILL);
    fci_tones_kill();
    fci_event(PV2_EV_CRITICAL, PV2_E_MOTOR_KILLED, 0);
}

void fci_kill_latch(uint32_t now)
{
    if (fc.kill_wait && (now - fc.kill_ms) >= FC_KILL_WAIT_MS) fc.kill_wait = 0u;
    if (!g_fc_cfg.kill_take || !g_fc_cfg.kill_take()) return;
    /* the app repeats the KILL until its ACK: only the first one is an event, unless something was armed meanwhile */
    const uint8_t again = (uint8_t)(fc.kill_ever && !fc.armed && !fc.test_motor && (now - fc.kill_ms) < FC_KILL_WAIT_MS);
    fc.kill_wait = fc.kill_ever = 1u;
    fc.kill_ms = now;
    if (!again) kill_now();
}

/* ================================================================ one function per command: it answers, then acts */
static void cmd_arm(const fc_cmd_t *c, uint32_t now, uint8_t est_running)
{
    const uint8_t *p = c->p;
    if (c->len < 2u || p[0] != PV2_ARM_MAGIC0 || p[1] != PV2_ARM_MAGIC1) { invalid(c, PV2_R_NONE); return; }
    const uint8_t why = fci_arm_refusal(now, est_running);
    if (why) { reject(c, why); return; }
    ok(c);
    fci_arm_now(now);
}

static void cmd_flip(const fc_cmd_t *c)
{
    const uint8_t *p = c->p;
    if (c->len < 1u || p[0] > FL_PITCH_BACK) { invalid(c, PV2_R_NONE); return; }
    const uint8_t room = indr_stunt_refusal(fci_area_indoor());
    if (room) { reject(c, room); return; }
    const uint8_t why = fci_flip_refusal();
    if (why) { reject(c, why == FL_REFUSED ? PV2_R_NONE : why); return; }
    ok(c);
    fci_flip_start(p[0]);
}

static void cmd_launch(const fc_cmd_t *c, uint32_t now, uint8_t est_running)
{
    const uint8_t *p = c->p;
    if (c->len < 2u || p[0] != PV2_ARM_MAGIC0 || p[1] != PV2_ARM_MAGIC1) { invalid(c, PV2_R_NONE); return; }
    if (fc.exec_radio) { reject(c, PV2_R_NONE); return; }           /* never from the arm switch (ADR 0011 §3) */
    if (PARAM(P_BEGINNER) > 0.5f) { reject(c, PV2_R_NONE); return; }   /* as ACRO */
    uint8_t why = indr_stunt_refusal(fci_area_indoor());
    if (!why) why = fci_arm_refusal(now, est_running);
    if (!why) why = fci_launch_refusal();
    if (why) { reject(c, why); return; }
    const uint8_t drop = (uint8_t)(PARAM(P_LAUNCH_DROP) > 0.5f);
    if (ln_tw_available(hover_track_value(), fc.v.v_cell, fci_thrust_top()) < (drop ? LN_TW_MIN_DROP : LN_TW_MIN)) {
        reject(c, PV2_R_THRUST_LOW); return;
    }
    ok(c);
    fci_arm_now(now);
    fci_launch_start(drop);
}

/* one axis on the tuning stand: the checks of ARM, then the drone hangs still and level, and only the default law knows the test */
static void cmd_stand(const fc_cmd_t *c, uint32_t now, uint8_t est_running)
{
    const uint8_t *p = c->p;
    if (c->len < 3u || p[0] != PV2_ARM_MAGIC0 || p[1] != PV2_ARM_MAGIC1 || p[2] > 1u) { invalid(c, PV2_R_NONE); return; }
    uint8_t why = fci_arm_refusal(now, est_running);
    if (!why) why = fci_stand_refusal(p[2], est_running);
    if (why) { reject(c, why); return; }
    if (ctl_active() != 0) { reject(c, PV2_R_NONE); return; }
    ok(c);
    fci_arm_now(now);
    fci_stand_start(p[2]);
}

static void cmd_disarm(const fc_cmd_t *c)
{
    if (!fc.armed) { ok(c); return; }
    if (fc.in_air) { reject(c, PV2_R_NOT_LANDED); return; }
    ok(c);
    fci_disarm(PV2_DISARM_COMMAND);
}

/* until it leaves the ground the drone keeps the tilt of the ground. Asked to be level, with the feet on a slope, the rate
 * loops wound up for the whole spool-up and turned it over to the other side as soon as it was free */
static void ground_tilt(float t[2])
{
    float q[4], trim[2];
    ctl_get_attitude(q);
    ctl_get_level_trim(trim);
    const float roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]));
    const float pitch = asinf(clampf(2.0f * (q[0] * q[2] - q[3] * q[1]), -1.0f, 1.0f));
    t[0] = clampf(roll + trim[0], -FC_GROUND_TILT, FC_GROUND_TILT);
    t[1] = clampf(pitch + trim[1], -FC_GROUND_TILT, FC_GROUND_TILT);
}

static void cmd_takeoff(const fc_cmd_t *c, uint32_t now)
{
    const uint8_t *p = c->p;
    if (!alt_sensor()) { fci_result(c, PV2_ACK_UNSUPPORTED, PV2_R_SENSOR_MISSING); return; }
    if (!fc.armed) { reject(c, PV2_R_NOT_ARMED); return; }
    if (fc.in_air) { reject(c, PV2_R_NOT_LANDED); return; }
    if (!alt_ok()) { reject(c, PV2_R_SENSOR_MISSING); return; }     /* baro/ToF not ready yet */
    if (fci_batt_unusable()) { reject(c, PV2_R_BATTERY_LOW); return; }
    float alt = (c->len >= 2u) ? (float)pv2_rd_u16(p) / 100.0f : 0.0f;
    if (alt <= 0.0f) alt = PARAM(P_TAKEOFF_ALT);
    if (alt < 0.5f) alt = 0.5f;
    if (alt > 3.0f) alt = 3.0f;
    /* climb from where the drone stands, never above the ceiling */
    fc.h_ground = fc.v.h;
    fc.to_target = fc.h_ground + alt;
    const float ct = fci_ceiling_h() - 0.2f;
    if (fc.to_target > ct) fc.to_target = ct;
    fc.h_sp = fc.h_ground;
    fc.to_t0 = now; fc.to_lifted = 0u;
    ground_tilt(fc.to_tilt);
    fci_lift_off();              /* motors spool up: not landed any more (as the app simulator) */
    fc.autom = PV2_AUTO_TAKEOFF;
    ll_release(&fc.ll);
    ok(c);
    fci_event(PV2_EV_INFO, PV2_E_TAKEOFF_STARTED, (int32_t)(alt * 100.0f + 0.5f));
}

static void cmd_land(const fc_cmd_t *c)
{
    if (!fc.armed || !fc.in_air) { reject(c, PV2_R_NOT_ARMED); return; }
    fc.autom = PV2_AUTO_LAND;
    fr_cause(&fc.rec, FR_COMMAND);
    fc.touch_ms = 0u;
    ll_ordered(&fc.ll, fc.area_indoor);
    ok(c);
}

static void cmd_rth(const fc_cmd_t *c)
{
    if (!gnss())                 { reject(c, PV2_R_NO_GPS); return; }
    if (!home_set())             { reject(c, PV2_R_NO_HOME); return; }
    if (!rth_ready())            { reject(c, PV2_R_SENSOR_MISSING); return; }     /* no height */
    if (!fc.armed || !fc.in_air) { reject(c, PV2_R_NOT_ARMED); return; }
    fc.autom = PV2_AUTO_RTH;
    fr_cause(&fc.rec, FR_COMMAND);
    ok(c);
}

static void cmd_hold(const fc_cmd_t *c)
{
    /* still on the ground: the take-off goes on, and ends in a hover. Held there, the motors kept the hover thrust for ever */
    if (fci_off_ground()) { fc.autom = PV2_AUTO_HOLD; fc.h_sp = fc.v.h; }
    ok(c);
}

static void cmd_kill(const fc_cmd_t *c)
{
    const uint8_t *p = c->p;
    /* always executed, any state, in flight too */
    if (c->len < 4u || p[0] != 0x4Bu || p[1] != 0x49u || p[2] != 0x4Cu || p[3] != 0x4Cu) {
        invalid(c, PV2_R_NONE); return;
    }
    ok(c);
    /* the one of the app is done by fci_kill_latch() already; nothing could start since */
    if (fc.kill_wait && !fc.exec_radio) { fc.kill_wait = 0u; return; }
    kill_now();
}

static void cmd_set_mode(const fc_cmd_t *c)
{
    const uint8_t *p = c->p;
    if (c->len < 1u || p[0] > PV2_MODE_POS_HOLD) { invalid(c, PV2_R_NONE); return; }
    const uint8_t m = p[0];
    /* in the hand the motors would start; in a rotation the drone would level itself without holding the height */
    if (fc.autom == PV2_AUTO_LAUNCH || fc.autom == PV2_AUTO_FLIP) { reject(c, PV2_R_NONE); return; }
    if (m == PV2_MODE_POS_HOLD && !pos_source())       { reject(c, PV2_R_SENSOR_MISSING); return; }
    if (m == PV2_MODE_ALT_HOLD && !alt_sensor())       { reject(c, PV2_R_SENSOR_MISSING); return; }
    if (m == PV2_MODE_ACRO && PARAM(P_BEGINNER) > 0.5f) { reject(c, PV2_R_NONE); return; }
    const uint8_t room = indr_mode_refusal(fci_area_indoor(), m);
    if (room) { reject(c, room); return; }
    if (m != fc.mode && (m == PV2_MODE_ALT_HOLD || m == PV2_MODE_POS_HOLD)) fc.h_sp = fc.v.h;
    fc.mode = m;
    ll_release(&fc.ll);
    /* a mode change cancels an automatic action (also a kept failsafe action) */
    if (fc.autom != PV2_AUTO_NONE && fc.autom != PV2_AUTO_TAKEOFF) { fc.autom = PV2_AUTO_NONE; fc.fs_long = 0u; }
    ok(c);
    fci_event(PV2_EV_INFO, PV2_E_MODE_CHANGED, m);
}

static void cmd_motor_test(const fc_cmd_t *c, uint32_t now)
{
    const uint8_t *p = c->p;
    if (!g_fc_cfg.motors_built) { fci_result(c, PV2_ACK_UNSUPPORTED, PV2_R_MOTORS_DISABLED); return; }
    if (c->len < 5u) { invalid(c, PV2_R_NONE); return; }
    const uint8_t  m   = p[0], pct = p[1];
    const uint16_t ms  = pv2_rd_u16(&p[2]);
    if (p[4] != PV2_PROPS_OFF_MAGIC) { reject(c, PV2_R_PROPS_CONFIRM_MISSING); return; }
    if (fc.armed) { reject(c, PV2_R_ARMED); return; }
    if (fc.radio_kill) { reject(c, PV2_R_RADIO_KILL); return; }
    if (ml_state() != ML_OK) { reject(c, PV2_R_MOTOR_LAYOUT); return; }
    if (m < 1u || m > g_fc_cfg.n_motors || pct > 20u || ms > 3000u) { invalid(c, PV2_R_OUT_OF_RANGE); return; }
    fci_test_stop();
    fc.test_motor = m; fc.test_pct = pct; fc.test_until = now + ms;
    if (g_fc_cfg.motor_test) g_fc_cfg.motor_test(m, (float)pct / 100.0f);
    ok(c);
}

/* the pilot lets a program fly, or takes the drone back */
static void cmd_guided(const fc_cmd_t *c)
{
    if (c->len < 2u || c->p[0] > 1u) { invalid(c, PV2_R_NONE); return; }
    if (!c->p[0]) { fci_guided_stop(); ok(c); return; }
    if (fc.gd_on) { ok(c); return; }                                /* asked twice: the first answer was lost */
    const uint8_t why = fci_guided_refusal();
    if (why || fci_guided_busy()) { reject(c, why); return; }
    ok(c);
    fci_guided_start(c->p[1]);
}

static int16_t rd_i16(const uint8_t *p) { return (int16_t)pv2_rd_u16(p); }

static void cmd_move(const fc_cmd_t *c)
{
    const uint8_t *p = c->p;
    if (c->len < 11u || !p[0]) { invalid(c, PV2_R_NONE); return; }
    if (!fc.gd_on) { reject(c, PV2_R_NONE); return; }
    if (p[0] == fc.gd_last) {                                       /* sent again: not flown twice */
        ok(c);
        if (!fc.gd_id) fci_event(PV2_EV_INFO, PV2_E_GUIDED_DONE, p[0]);
        return;
    }
    if (fc.gd_id || fc.gd.drives || fc.gd_up != 0.0f) { fci_result(c, PV2_ACK_BUSY, PV2_R_NONE); return; }
    const uint16_t cms = pv2_rd_u16(p + 9);
    const gd_order_t o = { (float)rd_i16(p + 1) * 0.01f, (float)rd_i16(p + 3) * 0.01f, (float)rd_i16(p + 5) * 0.01f,
                           (float)rd_i16(p + 7) * 0.1f, cms ? fmaxf((float)cms * 0.01f, GD_V_MIN) : GD_V_DEFAULT };
    if (fabsf(o.turn) > GD_TURN_MAX) { invalid(c, PV2_R_OUT_OF_RANGE); return; }
    const uint8_t why = fci_guided_order(p[0], &o);
    if (why) { reject(c, why); return; }
    ok(c);
}

/* to be sent again within GD_V_KEEP_MS: a program that is silent stops the drone */
static void cmd_velocity(const fc_cmd_t *c)
{
    const uint8_t *p = c->p;
    if (c->len < 8u) { invalid(c, PV2_R_NONE); return; }
    if (!fc.gd_on) { reject(c, PV2_R_NONE); return; }
    if (fc.gd_id) { fci_result(c, PV2_ACK_BUSY, PV2_R_NONE); return; }
    const gd_order_t o = { (float)rd_i16(p) * 0.01f, (float)rd_i16(p + 2) * 0.01f, (float)rd_i16(p + 4) * 0.01f, (float)rd_i16(p + 6) * 0.1f, 0.0f };
    fci_guided_velocity(&o);
    ok(c);
}

static void cmd_find(const fc_cmd_t *c, uint32_t now)
{
    if (c->len < 1u || c->p[0] > FC_FIND_MAX_S) { invalid(c, c->len ? PV2_R_OUT_OF_RANGE : PV2_R_NONE); return; }
    if (!c->p[0]) { fci_tones_stop(); ok(c); return; }              /* stopping is always allowed */
    uint8_t why = fci_find_refusal();
    if (!why && g_fc_cfg.board_refusal) why = g_fc_cfg.board_refusal(c->op);
    if (why) { reject(c, why); return; }
    fci_find(c->p[0], now);
    ok(c);
}

/* ================================================================ dispatch */
/* on the tuning stand every command that means something for a flight stops the motors; 1 = done, and answered */
static uint8_t ends_stand(const fc_cmd_t *c)
{
    if (fc.autom != PV2_AUTO_STAND) return 0u;
    switch (c->op) {
    case PV2_OP_LAND: case PV2_OP_HOLD:  fci_stand_stop(); ok(c); return 1u;
    case PV2_OP_RTH: case PV2_OP_TAKEOFF: case PV2_OP_SET_MODE: fci_stand_stop(); reject(c, PV2_R_NONE); return 1u;
    default: return 0u;
    }
}

/* what refuses a command whatever it asks for; 1 = refused, and answered */
static uint8_t refused(const fc_cmd_t *c)
{
    /* battery emergency: landing, no override except KILL (§6) */
    if (fc.batt_lock && (c->op == PV2_OP_SET_MODE || c->op == PV2_OP_HOLD || c->op == PV2_OP_RTH ||
                         c->op == PV2_OP_TAKEOFF)) { reject(c, PV2_R_BATTERY_LOW); return 1u; }

    /* on one ESC of two: the same */
    if (fc.esc_lost && (c->op == PV2_OP_SET_MODE || c->op == PV2_OP_HOLD || c->op == PV2_OP_RTH ||
                        c->op == PV2_OP_TAKEOFF)) { reject(c, PV2_R_NONE); return 1u; }

    /* without a motor: no free rotation, and not up again once it is down */
    if (fc.motor_out && (c->op == PV2_OP_FLIP || c->op == PV2_OP_TAKEOFF ||
                         (c->op == PV2_OP_SET_MODE && c->len && c->p[0] == PV2_MODE_ACRO))) { reject(c, PV2_R_NONE); return 1u; }

    /* indoors: a landing of the silence or of the app is not given back (land_lock.h) */
    if ((c->op == PV2_OP_HOLD || c->op == PV2_OP_RTH) && ll_keeps(&fc.ll, fc.autom == PV2_AUTO_LAND)) { reject(c, PV2_R_NONE); return 1u; }

    /* a cable to a PC: no arming, no take-off, no spinning motors (ADR 0009) */
    if ((c->op == PV2_OP_ARM || c->op == PV2_OP_LAUNCH || c->op == PV2_OP_TAKEOFF || c->op == PV2_OP_MOTOR_TEST || c->op == PV2_OP_STAND) &&
        g_fc_cfg.usb_host && g_fc_cfg.usb_host()) {
        if ((c->op == PV2_OP_ARM || c->op == PV2_OP_LAUNCH) && fc.armed) { reject(c, PV2_R_ARMED); return 1u; }
        reject(c, PV2_R_USB_CONNECTED); return 1u;
    }

    /* older than a KILL already executed */
    if (fc.kill_wait && (is_start(c->op) || c->op == PV2_OP_FIND)) { reject(c, PV2_R_NONE); return 1u; }

    if (is_start(c->op) && c->op != PV2_OP_FLIP && g_fc_cfg.board_refusal) {
        const uint8_t why = g_fc_cfg.board_refusal(c->op);
        if (why) { reject(c, why); return 1u; }
    }
    return 0u;
}

static void exec(const fc_cmd_t *c, uint32_t now, uint8_t est_running)
{
    if (c->op != PV2_OP_MOTOR_TEST) fci_test_stop();     /* a running motor test stops on any other command */
    if (is_start(c->op) && !fc.kill_wait) { fci_tones_stop(); fc.tone_mute = 0u; }
    if (ends_stand(c) || refused(c)) return;
    switch (c->op) {
    case PV2_OP_ARM:         cmd_arm(c, now, est_running); return;
    case PV2_OP_FLIP:        cmd_flip(c); return;
    case PV2_OP_LAUNCH:      cmd_launch(c, now, est_running); return;
    case PV2_OP_STAND:       cmd_stand(c, now, est_running); return;
    case PV2_OP_DISARM:      cmd_disarm(c); return;
    case PV2_OP_TAKEOFF:     cmd_takeoff(c, now); return;
    case PV2_OP_LAND:        cmd_land(c); return;
    case PV2_OP_RTH:         cmd_rth(c); return;
    case PV2_OP_HOLD:        cmd_hold(c); return;
    case PV2_OP_KILL:        cmd_kill(c); return;
    case PV2_OP_SET_MODE:    cmd_set_mode(c); return;
    case PV2_OP_MOTOR_TEST:  cmd_motor_test(c, now); return;
    case PV2_OP_GUIDED:      cmd_guided(c); return;
    case PV2_OP_MOVE:        cmd_move(c); return;
    case PV2_OP_VELOCITY:    cmd_velocity(c); return;
    case PV2_OP_FIND:        cmd_find(c, now); return;
    case FC_OP_MOTOR_STOP:   return;                 /* fci_test_stop() done above */
    default:                 fci_result(c, PV2_ACK_UNSUPPORTED, PV2_R_NONE); return;
    }
}

void fci_commands(uint32_t now, uint8_t est_running)
{
    fc_cmd_t c;
    while (fci_next_cmd(&c)) exec(&c, now, est_running);
}

/* the radio switches (rc_switches.c) as flight-core commands, executed as the app ones */
void fci_radio_switches(uint32_t now, uint8_t est_running)
{
    /* no radio since power-on, or since its settings changed: nothing to remember. The usual case, 250 times a second */
    if (fc.radio.frames == 0u) { rsw_init(); fc.radio_kill = 0u; return; }
    const rsw_in_t in = { fc.radio.valid, fc.radio_ctrl, fc.radio_took, fc.radio.aux_us[0], fc.radio.aux_us[1],
                          fc.armed, fc.in_air, (uint8_t)(PARAM(P_RC_ARM_SW_KILL) > 0.5f),
                          (uint8_t)(PARAM(P_RC_MODE_MAP) + 0.5f),
                          rsw_kill_us(fc.radio.aux_us, (uint8_t)(PARAM(P_RC_KILL_SW) + 0.5f)), fc.radio.frames };
    rsw_out_t o;
    rsw_step(&in, &o);
    fc.radio_kill = o.kill_on;
    fc_cmd_t c;
    memset(&c, 0, sizeof c);
    fc.exec_radio = 1u;
    switch (o.action) {
    case RSW_ARM:    c.op = PV2_OP_ARM;  c.len = 2u; c.p[0] = PV2_ARM_MAGIC0; c.p[1] = PV2_ARM_MAGIC1; exec(&c, now, est_running); break;
    case RSW_DISARM: c.op = PV2_OP_DISARM; exec(&c, now, est_running); break;
    case RSW_KILL:   c.op = PV2_OP_KILL; c.len = 4u; memcpy(c.p, "KILL", 4); exec(&c, now, est_running); break;
    default: break;
    }
    if (o.mode >= 0) {
        memset(&c, 0, sizeof c);
        c.op = PV2_OP_SET_MODE; c.len = 1u; c.p[0] = (uint8_t)o.mode;
        if (o.mode != (int8_t)fc.mode) exec(&c, now, est_running);
    }
    fc.exec_radio = 0u;
}
