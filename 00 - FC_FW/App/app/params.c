/**
 * @file  params.c
 * @brief Parameter table and rules (see params.h).
 */
#include "params.h"
#include "frame.h"
#include "proto_v2.h"
#include <math.h>
#include <string.h>

/* Same table as 02 - Tools/02 - App/src/protocol/ids.ts (PARAMS), same order. */
const param_def_t g_param_def[PARAM_COUNT] = {
    [P_TAKEOFF_ALT]        = {  1, 1.0f,   0.5f,   3.0f,   0 },
    [P_LAND_SPEED]         = {  2, 0.7f,   0.3f,   1.5f,   0 },
    [P_AUTO_DISARM]        = {  3, 2.0f,   1.0f,  10.0f,   0 },
    [P_MAX_TILT]           = {  4, 30.0f, 10.0f,  45.0f,   0 },
    [P_MAX_YAW_RATE]       = {  5, 120.0f, 30.0f, 360.0f,  0 },
    [P_MAX_CLIMB]          = {  6, 2.0f,   0.5f,   5.0f,   0 },
    [P_MAX_HSPEED]         = {  7, 8.0f,   1.0f,  15.0f,   0 },
    [P_BEGINNER]           = {  8, 0.0f,   0.0f,   1.0f,   0 },
    [P_FS_APP_SHORT]       = { 10, 0.0f,   0.0f,   1.0f,   0 },
    [P_FS_APP_LONG]        = { 11, 2.0f,   1.0f,   2.0f,   0 },               /* 0 (hover without end) until 0.21 */
    [P_FS_RADIO]           = { 12, 2.0f,   0.0f,   2.0f,   0 },
    [P_FS_GPS_LOST]        = { 13, 0.0f,   0.0f,   2.0f,   PV2_S_GNSS },
    [P_FS_FLOW_LOST]       = { 14, 0.0f,   0.0f,   1.0f,   PV2_S_FLOW },
    [P_BATT_WARN]          = { 20, 3.6f,   3.3f,   3.9f,   0 },
    [P_BATT_CRIT]          = { 21, 3.5f,   3.2f,   3.8f,   0 },
    [P_BATT_EMERG]         = { 22, 3.3f,   3.0f,   3.6f,   0 },
    [P_GF_MAX_ALT]         = { 30, 30.0f,  5.0f, 120.0f,   0 },
    [P_GF_CEILING]         = { 31, 2.0f,   1.0f,   4.0f,   PV2_S_TOF },
    [P_GF_MAX_DIST]        = { 32, 150.0f, 20.0f, 500.0f,  PV2_S_GNSS },
    [P_GF_ACTION]          = { 33, 0.0f,   0.0f,   2.0f,   0 },
    [P_RTH_ALT]            = { 40, 30.0f,  5.0f,  60.0f,   PV2_S_GNSS },
    [P_RTH_STICK_CANCEL]   = { 41, 1.0f,   0.0f,   1.0f,   PV2_S_GNSS },
    [P_ARM_REQUIRE_CHECKS] = { 50, 1.0f,   0.0f,   1.0f,   0 },
    [P_COMPASS_PRIMARY]    = { 60, 1.0f,   0.0f,   1.0f,   PV2_S_MAG_GPS },
    /* firmware extensions */
    [P_BATT_CRIT_ACT]      = { 25, 1.0f,   1.0f,   2.0f,   PV2_S_GNSS },      /* 1 land: nobody knows if the charge is enough to return */
    [P_BATT_CAPACITY]      = { 23, 0.0f,   0.0f, 20000.0f, PV2_S_CURRENT },   /* mAh, 0 = unknown */
    [P_BATT_CELLS]         = { 24, 0.0f,   0.0f,   6.0f,   0 },               /* 0 = detect */
    [P_LOG_MODE]           = { 70, 1.0f,   0.0f,   2.0f,   PV2_S_FLASH_LOG }, /* 0 off, 1 armed, 2 always */
    [P_RAW_LOG]            = { 122, 0.0f,   0.0f,    2.0f,    PV2_S_FLASH_LOG },   /* raw record of the IMUs: 0 off, 1 armed, 2 always */
    /* phase 3: mixer and loops (att_ctrl.c, mixer.c, ADR 0010); torque in normalised thrust per motor */
    [P_THR_CURVE]          = { 81, 1.0f,    0.0f,    1.0f,    0 },   /* thrust curve theta: 1 quadratic, 0 linear */
    [P_RATE_P]             = { 90, 0.020f,  0.002f,  0.100f,  0 },   /* roll/pitch rate P, per rad/s   */
    [P_RATE_I]             = { 91, 0.20f,   0.0f,    2.0f,    0 },   /* roll/pitch rate I, per rad     */
    [P_RATE_D]             = { 92, 0.0004f, 0.0f,    0.004f,  0 },   /* roll/pitch rate D, per rad/s^2 */
    [P_YAW_P]              = { 93, 0.040f,  0.002f,  0.200f,  0 },   /* yaw rate P                     */
    [P_YAW_I]              = { 94, 0.20f,   0.0f,    2.0f,    0 },   /* yaw rate I                     */
    [P_ATT_P]              = { 95, 6.0f,    1.0f,   15.0f,    0 },   /* tilt P, 1/s                    */
    [P_GYRO_LPF]           = { 96, 90.0f,  20.0f,  250.0f,    0 },   /* Hz                             */
    [P_DTERM_LPF]          = { 97, 70.0f,  20.0f,  250.0f,    0 },   /* Hz                             */
    [P_GYRO_NOTCH]         = { 98, 0.0f,    0.0f,  400.0f,    0 },   /* Hz, 0 = off                    */
    [P_MOTOR_IDLE]         = { 99, 0.05f,   0.02f,   0.15f,   0 },   /* normalised thrust when armed; with 0 a motor could stop in flight */
    [P_RC_PROTOCOL]        = { 100, 1.0f,   0.0f,    4.0f,    0 },   /* 0 none, 1 CRSF (ELRS), 2 SBUS, 3 i-BUS, 4 DSM */
    [P_RC_MAP]             = { 101, 0.0f,   0.0f,    1.0f,    0 },   /* channel order: 0 AETR, 1 TAER */
    [P_RC_ARM_SW_KILL]     = { 102, 1.0f,   0.0f,    1.0f,    0 },   /* arm switch off in the air: 1 motors off (KILL), 0 refused */
    [P_RC_MODE_MAP]        = { 103, 0.0f,   0.0f,    2.0f,    0 },   /* AUX2 modes: 0 off, 1 ANGLE/ALT_HOLD/POS_HOLD, 2 ACRO/ANGLE/ALT_HOLD */
    [P_LAUNCH_DROP]        = { 104, 0.0f,   0.0f,    1.0f,    0 },   /* hand launch: 1 accepts a drop (no push), T/W >= 1.7 */
    [P_CTL_LAW]            = { 105, 0.0f,   0.0f,    3.0f,    0 },   /* control law (ADR 0013), applied while disarmed */
    [P_FLIP_RATE]          = { 106, 1400.0f, 600.0f, 2000.0f, 0 },   /* flip: rotation rate, deg/s */
    [P_FLIP_MIN_H]         = { 107, 2.0f,   1.0f,    5.0f,    0 },   /* flip: least height above the floor / take-off, m */
    [P_FLIP_MIN_TW]        = { 108, 1.6f,   1.3f,    2.5f,    0 },   /* flip: least thrust-to-weight available now */
    [P_FLIGHT_AREA]        = {  34, 0.0f,   0.0f,    2.0f,    0 },   /* 0 auto (indoor without GNSS), 1 indoor, 2 outdoor */
    [P_FS_HOVER_TIME]      = {  15, 5.0f,   2.0f,   30.0f,    0 },   /* s without the link, then LAND or RTH */
    [P_RC_KILL_SW]         = { 121, 0.0f,   0.0f,    2.0f,    0 },   /* KILL switch of the radio: 0 off, 1 AUX3, 2 AUX4 */
    [P_BARO_TEMP_CO]       = { 123, 0.0f,  -1.0f,    1.0f,    PV2_S_BARO },   /* Pa/degC, measured on each board (app/board_temp.h) */
    [P_MOTOR_TONES]        = { 124, 1.0f,   0.0f,    1.0f,    0 },   /* warnings played by the motors on the ground: 0 off, 1 on */
    [P_FLOW_SCALE]         = { 109, 1.0f,   0.4f,    2.5f,    PV2_S_FLOW },   /* optical flow: true / measured distance (app/flow_tof.c) */
    [P_MOTOR_MAX]          = { 82, 0.80f,   0.50f,   1.0f,    0 },   /* highest motor command, F12; 0.80 so that a reset is safe */
    [P_FRAME]              = { 110, 0.0f,   0.0f,    3.0f,    0 },   /* 0 not chosen, 1 Mech B1, 3 custom (frame.h) */
    [P_MOTOR_LAYOUT]       = { 111, 0.0f,   0.0f,    4.0f,    0 },   /* 0 quad X, 1 hexa X, 2 octo X, 3 Y6, 4 X8 (motor_layout.h); read at boot */
    [P_MOTOR_OUT1]         = { 112, 0.0f,   0.0f,    8.0f,    0 },   /* output of each motor; all 0 = the default of the layout */
    [P_MOTOR_OUT2]         = { 113, 0.0f,   0.0f,    8.0f,    0 },
    [P_MOTOR_OUT3]         = { 114, 0.0f,   0.0f,    8.0f,    0 },
    [P_MOTOR_OUT4]         = { 115, 0.0f,   0.0f,    8.0f,    0 },
    [P_MOTOR_OUT5]         = { 116, 0.0f,   0.0f,    8.0f,    0 },
    [P_MOTOR_OUT6]         = { 117, 0.0f,   0.0f,    8.0f,    0 },
    [P_MOTOR_OUT7]         = { 118, 0.0f,   0.0f,    8.0f,    0 },
    [P_MOTOR_OUT8]         = { 119, 0.0f,   0.0f,    8.0f,    0 },
    [P_MOTOR_POLES]        = { 120, 14.0f,  2.0f,   40.0f,   PV2_S_ESC_TLM },   /* magnets of the rotor, only for the rpm shown */
    [P_HOVER_THR]          = { 80, 0.51f,   0.08f,   0.85f,   0 },   /* hover thrust seed (ADR 0010), HOVER_EST_MIN..MAX: T400 0.51, T800 0.58, T1200 0.65, +0.04 GPS */
};

static volatile float s_val[PARAM_COUNT];
static float          s_saved[PARAM_COUNT];

void params_defaults(void)
{
    for (int i = 0; i < PARAM_COUNT; ++i) s_val[i] = g_param_def[i].def;
}

int params_index(uint16_t id)
{
    /* the control law asks by id at every step: found once, then remembered (0 = not yet) */
    static uint8_t at[256];
    if (id < 256u && at[id]) return at[id] - 1;
    for (int i = 0; i < PARAM_COUNT; ++i)
        if (g_param_def[i].id == id) {
            if (id < 256u) at[id] = (uint8_t)(i + 1);
            return i;
        }
    return -1;
}

float param_get(int idx)
{
    if (idx < 0 || idx >= PARAM_COUNT) return 0.0f;
    return s_val[idx];
}

static int in_range(int i, float v)
{
    const float eps = 1e-6f;
    return isfinite(v) && v >= g_param_def[i].min - eps && v <= g_param_def[i].max + eps && (i != P_FRAME || frame_known(v));
}

uint8_t params_set(uint16_t id, float v, uint8_t *reason)
{
    const int i = params_index(id);
    if (i < 0) { *reason = PV2_R_UNKNOWN_PARAM; return PV2_ACK_INVALID; }
    if (!in_range(i, v)) { *reason = PV2_R_OUT_OF_RANGE; return PV2_ACK_INVALID; }
    /* battWarn > battCrit > battEmerg must hold after the change */
    float w = s_val[P_BATT_WARN], c = s_val[P_BATT_CRIT], e = s_val[P_BATT_EMERG];
    if (i == P_BATT_WARN) w = v;
    if (i == P_BATT_CRIT) c = v;
    if (i == P_BATT_EMERG) e = v;
    if (!(w > c && c > e)) { *reason = PV2_R_OUT_OF_RANGE; return PV2_ACK_INVALID; }
    s_val[i] = v;
    *reason = PV2_R_NONE;
    return PV2_ACK_OK;
}

void params_load(const float *values, uint16_t n)
{
    params_defaults();
    for (int i = 0; i < PARAM_COUNT && i < (int)n; ++i)
        if (in_range(i, values[i])) s_val[i] = values[i];
    if (!(s_val[P_BATT_WARN] > s_val[P_BATT_CRIT] && s_val[P_BATT_CRIT] > s_val[P_BATT_EMERG])) {
        s_val[P_BATT_WARN]  = g_param_def[P_BATT_WARN].def;
        s_val[P_BATT_CRIT]  = g_param_def[P_BATT_CRIT].def;
        s_val[P_BATT_EMERG] = g_param_def[P_BATT_EMERG].def;
    }
}

void params_get_all(float *values)
{
    for (int i = 0; i < PARAM_COUNT; ++i) values[i] = s_val[i];
}

void params_mark_saved(void)
{
    for (int i = 0; i < PARAM_COUNT; ++i) s_saved[i] = s_val[i];
}

uint8_t params_dirty(int idx)
{
    if (idx < 0 || idx >= PARAM_COUNT) return 0;
    return fabsf(s_val[idx] - s_saved[idx]) > 1e-6f ? 1u : 0u;
}

uint8_t params_visible(int idx, uint16_t sensors)
{
    if (idx < 0 || idx >= PARAM_COUNT) return 0;
    const uint16_t need = g_param_def[idx].needs;
    return (uint8_t)((need & sensors) == need);
}

uint16_t params_visible_count(uint16_t sensors)
{
    uint16_t n = 0;
    for (int i = 0; i < PARAM_COUNT; ++i) n += params_visible(i, sensors);
    return n;
}

int params_visible_pos(int idx, uint16_t sensors)
{
    if (!params_visible(idx, sensors)) return -1;
    int pos = 0;
    for (int i = 0; i < idx; ++i) pos += params_visible(i, sensors);
    return pos;
}
