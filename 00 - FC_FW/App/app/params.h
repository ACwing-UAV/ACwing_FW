/**
 * @file  params.h
 * @brief Drone parameters of protocol v2 (HANDOVER_FW.md §8, ids.ts PARAMS).
 *
 * Ids are stable forever: add new ids, never reuse one. Values are float32 on
 * the wire and here. RAM values are written only by the AppTask (one 32-bit
 * store each, atomic on Cortex-M); the flight core reads them at any time
 * with param_get() without locks.
 *
 * Host-testable: no HAL, no RTOS.
 */
#ifndef PARAMS_H
#define PARAMS_H

#include <stdint.h>

/** indices in the table (fast access from the flight core) */
enum {
    P_TAKEOFF_ALT = 0, P_LAND_SPEED, P_AUTO_DISARM, P_MAX_TILT, P_MAX_YAW_RATE, P_MAX_CLIMB,
    P_MAX_HSPEED, P_BEGINNER,
    P_FS_APP_SHORT, P_FS_APP_LONG, P_FS_RADIO, P_FS_GPS_LOST, P_FS_FLOW_LOST,
    P_BATT_WARN, P_BATT_CRIT, P_BATT_EMERG,
    P_GF_MAX_ALT, P_GF_CEILING, P_GF_MAX_DIST, P_GF_ACTION,
    P_RTH_ALT, P_RTH_STICK_CANCEL,
    P_ARM_REQUIRE_CHECKS,
    P_COMPASS_PRIMARY,
    /* firmware extensions (not in HANDOVER_FW.md §8 yet): appended, never reordered */
    P_BATT_CAPACITY, P_BATT_CELLS, P_LOG_MODE,
    /* phase 3 (firmware 0.7.0): mixer and loop tuning */
    P_THR_CURVE, P_RATE_P, P_RATE_I, P_RATE_D, P_YAW_P, P_YAW_I, P_ATT_P,
    P_GYRO_LPF, P_DTERM_LPF, P_GYRO_NOTCH, P_MOTOR_IDLE,
    P_HOVER_THR,               /* ADR 0010 §3: seed of the hover-thrust estimate */
    P_RC_PROTOCOL, P_RC_MAP,   /* RC receiver (control/rc_input.h) */
    P_RC_ARM_SW_KILL, P_RC_MODE_MAP, /* RC switches (control/rc_switches.h) */
    P_LAUNCH_DROP,             /* hand launch (ADR 0011): accept a drop without the push */
    P_CTL_LAW,                 /* control law (ADR 0013): index of ctl_register(), 0 = cascade PID */
    P_FLIP_RATE, P_FLIP_MIN_H, P_FLIP_MIN_TW, /* autonomous flip (ADR 0012) */
    P_FLIGHT_AREA,             /* indoor rules (control/indoor_rules.h): 0 auto, 1 indoor, 2 outdoor */
    P_FS_HOVER_TIME,           /* longest failsafe hover (control/hover_timeout.h), s */
    P_FLOW_SCALE,              /* optical flow, correction of the size of a count (app/flow_tof.h) */
    P_MOTOR_MAX,               /* highest ESC throttle (control/mixer.h) */
    P_FRAME,                   /* frame profile (control/frame.h): 0 not chosen = no arming */
    P_MOTOR_LAYOUT,            /* control/motor_layout.h, read at boot */
    P_MOTOR_OUT1, P_MOTOR_OUT2, P_MOTOR_OUT3, P_MOTOR_OUT4, P_MOTOR_OUT5, P_MOTOR_OUT6, P_MOTOR_OUT7, P_MOTOR_OUT8,
    P_MOTOR_POLES,             /* magnets of the rotor: electrical -> mechanical rpm (control/esc_tlm.h) */
    P_BATT_CRIT_ACT,           /* critical battery: 1 land, 2 return to home (ADR 0027) */
    P_RC_KILL_SW,              /* KILL switch of the radio: 0 off, 1 AUX3, 2 AUX4 (control/rc_switches.h) */
    P_RAW_LOG,                 /* raw record of the IMUs, values as logMode (04 - FC_H7_FW/app/raw_log.h) */
    P_BARO_TEMP_CO,            /* drift of the barometer with its temperature (app/board_temp.h) */
    P_MOTOR_TONES,             /* warnings with the motors on the ground (control/fc_tones.c) */
    PARAM_COUNT
};

typedef struct {
    uint16_t id;
    float    def, min, max;
    uint16_t needs;          /**< CAPS sensor bits required to list it (0 = always) */
} param_def_t;

extern const param_def_t g_param_def[PARAM_COUNT];

void     params_defaults(void);                  /**< RAM <- defaults (dirty until saved) */
int      params_index(uint16_t id);              /**< -1 if unknown */
float    param_get(int idx);                     /**< lock-free read, any thread */
#define  PARAM(i) param_get(i)

/** PARAM_SET rules: returns an ACK result (PV2_ACK_*) and sets *reason */
uint8_t  params_set(uint16_t id, float v, uint8_t *reason);

/** log modes (P_LOG_MODE) */
enum { PARAM_LOG_OFF = 0, PARAM_LOG_ARMED = 1, PARAM_LOG_ALWAYS = 2 };

/** flash image */
void     params_load(const float *values, uint16_t n);   /**< out-of-range values -> default */
void     params_get_all(float *values);                   /**< PARAM_COUNT values */
void     params_mark_saved(void);                         /**< saved <- RAM */
uint8_t  params_dirty(int idx);                           /**< RAM != flash */

/** listing: parameters whose sensor is missing are omitted */
uint8_t  params_visible(int idx, uint16_t sensors);
uint16_t params_visible_count(uint16_t sensors);
int      params_visible_pos(int idx, uint16_t sensors);   /**< index in PARAM_LIST, -1 if hidden */

#endif /* PARAMS_H */
