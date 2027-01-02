/**
 * @file  proto_v2.h
 * @brief ACwing Pilot app protocol v2: identifiers and frame layouts.
 *
 * Contract: 02 - Tools/02 - App/HANDOVER_FW.md. Executable reference (wins over
 * the text): 02 - Tools/02 - App/src/protocol/{ids,messages,commands}.ts.
 * Every number below is the same as in ids.ts; every packed struct has the
 * byte layout of the matching encodeX() in messages.ts (checked by
 * _Static_assert here and by the host test against the app decoders).
 *
 * v2 only ADDS frame types 0x05..0x0F and command opcodes >= 0x10: the phase-2
 * frames 0x01..0x04 and the legacy commands 0x01/0x02 are unchanged.
 *
 * Host-testable: no HAL, no RTOS.
 */
#ifndef PROTO_V2_H
#define PROTO_V2_H

#include <stdint.h>
#include <stddef.h>

#define PV2_PROTO_VERSION   2u
#define PV2_CMD_MAX_LEN     20u

/* ---------------- frame types, drone -> app ---------------- */
#define PV2_FT_STATE    0x01u
#define PV2_FT_INIT     0x02u
#define PV2_FT_STATUS   0x03u
#define PV2_FT_REPLAY   0x04u
#define PV2_FT_CAPS     0x05u
#define PV2_FT_FLIGHT   0x06u
#define PV2_FT_POWER    0x07u
#define PV2_FT_NAV      0x08u
#define PV2_FT_MOTORS   0x09u
#define PV2_FT_SYSTEM   0x0Au
#define PV2_FT_EVENT    0x0Bu
#define PV2_FT_PARAM    0x0Cu
#define PV2_FT_CALIB    0x0Du
#define PV2_FT_ACK      0x0Eu
#define PV2_FT_CHECKS   0x0Fu
/* USB link only (firmware extension, not used by the app over BLE) */
#define PV2_FT_LOG_ENTRY 0x10u  /**< answer to LOG_LIST, one per log        */
#define PV2_FT_LOG_DATA  0x11u  /**< answer to LOG_READ                     */
#define PV2_FT_FW        0x12u  /**< pv2_fw_t: firmware update (ADR 0024), both links */
#define PV2_FT_CMD       0x20u  /**< PC -> drone: payload = op, seq, args (as a BLE CMD write) */

/* ---------------- command opcodes, app -> drone ---------------- */
#define PV2_OP_SEND_INIT      0x01u   /**< legacy [0x01]           */
#define PV2_OP_STATE_DECIM    0x02u   /**< legacy [0x02, N]        */
#define PV2_OP_HEARTBEAT      0x10u
#define PV2_OP_RC             0x11u
#define PV2_OP_ARM            0x12u
#define PV2_OP_DISARM         0x13u
#define PV2_OP_TAKEOFF        0x14u
#define PV2_OP_LAND           0x15u
#define PV2_OP_RTH            0x16u
#define PV2_OP_HOLD           0x17u
#define PV2_OP_KILL           0x18u
#define PV2_OP_SET_MODE       0x19u
#define PV2_OP_LAUNCH         0x1Au   /**< ARM magic: hand launch (ADR 0011), firmware 0.11 */
#define PV2_OP_FLIP           0x1Bu   /**< axis u8: autonomous flip (ADR 0012), firmware 0.13 */
#define PV2_OP_FIND           0x1Cu   /**< seconds u8, 0 = stop: the motors play a siren, disarmed (firmware 0.56) */
#define PV2_OP_STAND          0x1Du   /**< ARM magic, axis u8 (0 roll, 1 pitch): one axis on the tuning stand (ADR 0030), firmware 0.57 */
#define PV2_OP_GUIDED         0x1Eu   /**< on u8, radius u8 (m, 0 = 5): guided mode (ADR 0033), firmware 0.59 */
#define PV2_OP_MOVE           0x1Fu   /**< id u8 (not 0), forward, left, up i16 cm, turn i16 0.1 deg (+ left), speed u16 cm/s (0 = 50) */
#define PV2_OP_VELOCITY       0x28u   /**< forward, left, up i16 cm/s, turn i16 0.1 deg/s (+ left): guided mode, holds for 0.5 s, firmware 0.60 */
#define PV2_OP_PARAM_GET      0x20u
#define PV2_OP_PARAM_SET      0x21u
#define PV2_OP_PARAM_SAVE     0x22u
#define PV2_OP_PARAM_DEFAULTS 0x23u
#define PV2_OP_PARAM_LIST     0x24u
#define PV2_OP_CAL_START      0x30u
#define PV2_OP_CAL_CAPTURE    0x31u
#define PV2_OP_CAL_ABORT      0x32u
#define PV2_OP_CAL_SAVE       0x33u
#define PV2_OP_CAL_RESTORE    0x34u
#define PV2_OP_CAL_SET_REF    0x35u
#define PV2_OP_MOTOR_TEST     0x36u
#define PV2_OP_MOTOR_REVERSE  0x37u
#define PV2_OP_MOTOR_REMAP    0x38u
#define PV2_OP_STREAM_RATES   0x40u
#define PV2_OP_REQUEST        0x41u
#define PV2_OP_SET_NAME       0x42u
#define PV2_OP_SET_TIME       0x43u   /**< unix_s u32, ms u16, tz_min i16: wall clock for the log */
#define PV2_OP_LOG_LIST       0x50u   /**< reserved in HANDOVER §16, USB link     */
#define PV2_OP_LOG_READ       0x51u   /**< id u16, offset u32, len u32            */
#define PV2_OP_LOG_ERASE      0x52u   /**< "WIPE" (firmware extension)            */
/* firmware update of the STM32H743 (ADR 0024), firmware 0.46 */
#define PV2_OP_FW_INFO        0x60u   /**< -> FW frame                            */
#define PV2_OP_FW_BEGIN       0x61u   /**< size u32, id u8[8]                     */
#define PV2_OP_FW_DATA        0x62u   /**< seq 0, offset u32, bytes: NO ACK, the FW frame says how far it is. The only
                                       *   command longer than PV2_CMD_MAX_LEN: up to 6 + pv2_fw_t.chunk bytes */
#define PV2_OP_FW_APPLY       0x63u   /**< restart with the received image        */
#define PV2_OP_FW_ABORT       0x64u

#define PV2_ARM_MAGIC0        0xA5u
#define PV2_ARM_MAGIC1        0x5Au
#define PV2_PROPS_OFF_MAGIC   0x50u   /**< 'P' */
/* KILL magic: "KILL" = 4B 49 4C 4C */

/* ---------------- ACK ---------------- */
enum { PV2_ACK_OK = 0, PV2_ACK_REJECTED = 1, PV2_ACK_BUSY = 2, PV2_ACK_INVALID = 3,
       PV2_ACK_UNSUPPORTED = 4, PV2_ACK_IN_PROGRESS = 5 };

enum {
    PV2_R_NONE = 0, PV2_R_NOT_LANDED = 1, PV2_R_CHECKS_FAILING = 2, PV2_R_THROTTLE_NOT_LOW = 3,
    PV2_R_NO_GPS = 4, PV2_R_BATTERY_LOW = 5, PV2_R_NO_HOME = 6, PV2_R_RADIO_OVERRIDE = 7,
    PV2_R_ARMED = 8, PV2_R_PROPS_CONFIRM_MISSING = 9, PV2_R_NOT_ARMED = 10, PV2_R_CALIBRATING = 11,
    PV2_R_NOT_CALIBRATING = 12, PV2_R_NOT_STILL = 13, PV2_R_OUT_OF_RANGE = 14,
    PV2_R_UNKNOWN_PARAM = 15, PV2_R_SENSOR_MISSING = 16,
    PV2_R_USB_CONNECTED = 17,   /**< ARM / TAKEOFF / MOTOR_TEST while a USB host is connected (ADR 0009) */
    PV2_R_NOT_OVER_USB = 18,    /**< flight command received over the USB link: ground link only        */
    PV2_R_OTHER_LINK = 19,      /**< configuration change from the link that does not have control       */
    PV2_R_THRUST_LOW = 20,      /**< not enough thrust-to-weight now for the manoeuvre (ADR 0011/0012)    */
    PV2_R_MOTORS_DISABLED = 21, /**< MOTOR_TEST / motors calibration: firmware built with MOTORS_ENABLE = 0 */
    PV2_R_FIXED_DIRECTION = 22, /**< MOTOR_REVERSE: not done in software, two of the three wires must be swapped */
    PV2_R_INDOOR = 23,          /**< ACRO, LAUNCH or FLIP while the indoor rules apply (parameter flightArea)     */
    PV2_R_NO_TOF = 24,          /**< ARM while the indoor rules apply, without a ToF that answers                 */
    PV2_R_NO_BRIDGE = 25,       /**< ARM, LAUNCH, TAKEOFF, MOTOR_TEST: the Bluetooth bridge does not answer (F4)     */
    PV2_R_NO_FRAME = 26,        /**< ARM, LAUNCH: no frame profile chosen, or no number of cells (control/frame.h)   */
    PV2_R_MOTOR_LAYOUT = 27,    /**< ARM, MOTOR_TEST, PARAM_SET: layout or outputs not possible, restart needed, or an ESC lost */
    PV2_R_FW_UPDATE = 28,       /**< a firmware update is running: only its commands, KILL, DISARM and the reads       */
    PV2_R_FW_UNCONFIRMED = 29,  /**< FW_BEGIN: the running firmware is on trial and still needs the previous one       */
    PV2_R_RADIO_KILL = 30,      /**< ARM, LAUNCH: the KILL switch of the radio is on (parameter rcKillSw)               */
    PV2_R_WRONG_BOARD = 31,     /**< ARM, LAUNCH, TAKEOFF, MOTOR_TEST: firmware for another revision of the board       */
    PV2_R_STICKS = 32           /**< GUIDED: a stick is not at the centre, or the app sends none                     */
};

/* ---------------- enums and bit masks ---------------- */
enum { PV2_MODE_ACRO = 0, PV2_MODE_ANGLE = 1, PV2_MODE_ALT_HOLD = 2, PV2_MODE_POS_HOLD = 3 };
enum { PV2_AUTO_NONE = 0, PV2_AUTO_TAKEOFF = 1, PV2_AUTO_LAND = 2, PV2_AUTO_RTH = 3,
       PV2_AUTO_HOLD = 4, PV2_AUTO_FAILSAFE = 5, PV2_AUTO_LAUNCH = 6, PV2_AUTO_FLIP = 7,
       PV2_AUTO_STAND = 8, PV2_AUTO_GUIDED = 9 };
enum { PV2_INPUT_NONE = 0, PV2_INPUT_APP = 1, PV2_INPUT_ELRS = 2 };

#define PV2_FS_APP_LINK   (1u << 0)
#define PV2_FS_RADIO      (1u << 1)
#define PV2_FS_BATTERY    (1u << 2)
#define PV2_FS_GEOFENCE   (1u << 3)
#define PV2_FS_GPS        (1u << 4)
#define PV2_FS_FLOW       (1u << 5)

#define PV2_FF_IN_AIR       (1u << 0)
#define PV2_FF_LANDED       (1u << 1)
#define PV2_FF_HOME_SET     (1u << 2)
#define PV2_FF_GEOFENCE_ON  (1u << 3)
#define PV2_FF_BEGINNER     (1u << 4)
#define PV2_FF_ARM_BLOCKED  (1u << 5)

#define PV2_S_IMU        (1u << 0)
#define PV2_S_BARO       (1u << 1)
#define PV2_S_MAG_FC     (1u << 2)
#define PV2_S_MAG_GPS    (1u << 3)
#define PV2_S_GNSS       (1u << 4)
#define PV2_S_FLOW       (1u << 5)
#define PV2_S_TOF        (1u << 6)
#define PV2_S_ESC_TLM    (1u << 7)
#define PV2_S_CURRENT    (1u << 8)
#define PV2_S_ELRS       (1u << 9)
#define PV2_S_LEDS       (1u << 10)
#define PV2_S_FLASH_LOG  (1u << 11)

enum { PV2_MODEL_INDOOR = 0, PV2_MODEL_OUTDOOR = 1 };
enum { PV2_FRAME_QUAD_X = 0, PV2_FRAME_HEXA_X = 1, PV2_FRAME_OCTO_X = 2, PV2_FRAME_Y6 = 3, PV2_FRAME_X8 = 4 };
enum { PV2_BATT_OK = 0, PV2_BATT_LOW = 1, PV2_BATT_CRITICAL = 2, PV2_BATT_EMERGENCY = 3 };
enum { PV2_EV_INFO = 0, PV2_EV_WARN = 1, PV2_EV_ERROR = 2, PV2_EV_CRITICAL = 3 };

enum {
    PV2_E_ARMED = 1,
    PV2_E_DISARMED = 2,             /**< INFO, arg = PV2_DISARM_* cause (firmware 0.16.3; 0 before it)       */
    PV2_E_TAKEOFF_STARTED = 3, PV2_E_LANDED = 4,
    PV2_E_MODE_CHANGED = 5, PV2_E_RTH_STARTED = 6, PV2_E_HOME_SET = 7,
    PV2_E_TAKEOFF_ABORTED = 8,      /**< firmware extension (WARN): no lift-off; the app shows the text */
    PV2_E_RADIO_REFUSED = 9,        /**< firmware 0.8 (WARN): a radio-switch command refused, arg = op << 8 | reason */
    PV2_E_LAUNCH_READY = 10,        /**< firmware 0.11 (INFO): armed in the hand, motors stopped (ADR 0011)  */
    PV2_E_LAUNCH_RELEASED = 11,     /**< firmware 0.11 (INFO): motors started, arg = ms from the release     */
    PV2_E_LAUNCH_ABORTED = 12,      /**< firmware 0.11 (WARN): arg = launch.h LN_AB_* reason                  */
    PV2_E_FLIP_DONE = 13,           /**< firmware 0.13 (INFO): arg = height lost, cm                          */
    PV2_E_FLIP_ABORTED = 14,        /**< firmware 0.13 (WARN): arg = phase << 8 | flip.h FL_AB_* reason       */
    /* tuning stand (ADR 0030), firmware 0.57 */
    PV2_E_STAND_ABORTED = 15,       /**< WARN: motors off; arg = phase << 8 | stand.h SD_AB_* reason          */
    PV2_E_STAND_GAIN = 16,          /**< INFO: arg = axis << 24 | error of the fit in 0.1 % << 16 | gain, rad/s^2 per unit of torque, stand included */
    PV2_E_STAND_LAG = 17,           /**< INFO, after GAIN: arg = motor lag << 16 | delay, both in 0.01 ms     */
    PV2_E_STAND_NO_MODEL = 18,      /**< WARN: the test ended but says nothing; arg = axis << 8 | tune_result_t */
    PV2_E_FAILSAFE_APP_LINK = 20, PV2_E_FAILSAFE_RADIO = 21, PV2_E_FAILSAFE_BATTERY = 22,
    PV2_E_GEOFENCE_BREACH = 23, PV2_E_GPS_LOST = 24 /* arg: PV2_GPS_LOST_* */, PV2_E_FLOW_LOST = 25,
    PV2_E_BATTERY_LOW = 30, PV2_E_BATTERY_CRITICAL = 31, PV2_E_BATTERY_EMERGENCY = 32,
    PV2_E_BATTERY_MONITOR_LOST = 33, /**< firmware extension (ERROR): BattTask silent, battery unknown */
    PV2_E_MAG_INTERFERENCE = 40, PV2_E_HIGH_VIBRATION = 41, PV2_E_MOTOR_HOT = 42,
    PV2_E_RADIO_OVERRIDE = 43,
    PV2_E_HOVER_THRUST = 44,         /**< firmware 0.7 (WARN): hover thrust outside 0.69..1.47 x hoverThr or > 0.75, arg = t_h x 1000 */
    PV2_E_IMU_LOST = 45,             /**< firmware 0.16.9 (ERROR): no gyro sample for 50 ms; recovery under way, arg = outages since boot */
    PV2_E_IMU_RECOVERED = 46,        /**< firmware 0.16.9 (INFO): IMU back after a bus recovery and re-init, arg = outage ms */
    PV2_E_CRASH_STOP = 47,           /**< firmware 0.19 (CRITICAL): crash or grab, motors off; arg = rule << 8 | value (crash_detect.h) */
    PV2_E_FLIGHT_RECORD = 48,        /**< firmware 0.24 (INFO): at every disarm, before DISARMED; arg = flight_rec.h fr_pack() */
    PV2_E_FC_RESTARTED = 52,         /**< firmware 0.27 (ERROR): the previous run ended badly; arg: restart.h, sent at every connection until the first ARM */
    PV2_E_BRIDGE_RESET = 49,         /**< firmware 0.25 (ERROR): the Bluetooth bridge did not answer and was reset; arg = resets since the start */
    PV2_E_NO_STICKS = 53,            /**< firmware 0.28 (ERROR): the app sends no RC but its link works; arg = PV2_AUTO_* started (HOLD, then LAND) */
    PV2_E_TOF_LOST = 54,             /**< firmware 0.28 (ERROR): indoors, no height from the ToF for 2 s: landing     */
    PV2_E_ESC_LOST = 55,             /**< firmware 0.33 (CRITICAL): one ESC of two stopped, landing at once on the other; arg 0 = A, 1 = B */
    PV2_E_MOTOR_STOPPED = 57,        /**< firmware 0.40 (CRITICAL): armed, this motor does not turn although it is asked to, or its ESC is silent; arg = motor */
    PV2_E_MOTOR_OUT = 58,            /**< firmware 0.41 (CRITICAL): the drone flies on without this motor; arg = motor, + 256: the heading is not controlled, + 512: landing at once. Motor 0: it turns too fast, landing */
    PV2_E_IMU_SPARE = 59,            /**< firmware 0.43: the second IMU; arg PV2_IMU2_*, level CRITICAL, ERROR, WARN, INFO */
    PV2_E_COMPASS = 56,              /**< firmware 0.38: the compass in use stopped in flight; arg PV2_COMPASS_*, level WARN, ERROR, INFO */
    PV2_E_CALIB_DONE = 50, PV2_E_CALIB_FAILED = 51,
    PV2_E_RTH_STOPPED = 61,          /**< firmware 0.49 (ERROR): the return cannot go on, landing on the spot; arg: rth.h 1 no position, 2 not getting closer, 3 no height, 4 away from home */
    PV2_E_GUIDED_DONE = 62,          /**< firmware 0.59 (INFO): the order is done; arg = its id */
    PV2_E_GUIDED_ENDED = 63,         /**< firmware 0.59: guided mode over; arg = PV2_GUIDED_* << 8 | id of the order cut short, 0 = none */
    PV2_E_PARAMS_SAVED = 60, PV2_E_MOTOR_KILLED = 70
};

/** EVENT DISARMED arg: why the motors stopped, so the app can say it (issue #61: "it disarms by itself") */
enum {
    PV2_DISARM_COMMAND    = 0,  /**< DISARM from the app or the radio switch                         */
    PV2_DISARM_NO_TAKEOFF = 1,  /**< armed on the ground, no take-off within FC_NO_TAKEOFF_MS (10 s)  */
    PV2_DISARM_LANDED     = 2,  /**< on the ground after a flight for autoDisarm seconds              */
    PV2_DISARM_APP_LINK   = 3,  /**< armed on the ground, app silent for FC_GROUND_DISARM_MS (3 s)    */
    PV2_DISARM_RADIO_LINK = 4,  /**< radio failsafe: disarm                                           */
    PV2_DISARM_KILL       = 5,  /**< KILL                                                             */
    PV2_DISARM_LAUNCH     = 6,  /**< hand launch cancelled                                            */
    PV2_DISARM_IMU        = 7,  /**< firmware 0.16.9: no gyro for 50 ms while armed (imu_watch, #106)  */
    PV2_DISARM_CRASH      = 8,  /**< firmware 0.19: crash or grab detected (crash_detect.h)            */
    PV2_DISARM_CONTROL    = 9,  /**< firmware 0.27: the control gave a number that is not one         */
    PV2_DISARM_MOTOR      = 10, /**< firmware 0.41: a motor does not turn, on the ground              */
    PV2_DISARM_STAND      = 11  /**< firmware 0.57: end of a test on the tuning stand, or its abort   */
};

/** EVENT GUIDED_ENDED arg >> 8 */
enum {
    PV2_GUIDED_COMMAND     = 1, /**< GUIDED off: hovering                                          */
    PV2_GUIDED_STICKS      = 2, /**< the pilot moved a stick, or the radio has control             */
    PV2_GUIDED_OTHER       = 3, /**< another command, a failsafe, a disarm, a motor lost           */
    PV2_GUIDED_NO_POSITION = 4, /**< hovering                                                      */
    PV2_GUIDED_STUCK       = 5  /**< the drone does not get closer to the goal: hovering           */
};

/** EVENT GPS_LOST arg (firmware 0.48) */
enum { PV2_GPS_LOST_FIX = 0, PV2_GPS_LOST_HEADING = 1 /* the motion says that the compass is wrong */ };

/** EVENT COMPASS arg */
enum {
    PV2_COMPASS_OTHER = 1,      /**< the heading now comes from the other compass */
    PV2_COMPASS_NONE  = 2,      /**< from the gyro alone: it drifts slowly        */
    PV2_COMPASS_BACK  = 3       /**< the compass measures again                   */
};

/** EVENT IMU_SPARE arg */
enum {
    PV2_IMU2_FLYING  = 1,       /**< the first IMU stopped in flight: flying on the second, there is no other one   */
    PV2_IMU2_STOPPED = 2,       /**< the second does not measure: no spare                                         */
    PV2_IMU2_DIFFER  = 3,       /**< the two do not agree: one of them is wrong, and nobody can say which          */
    PV2_IMU2_GOOD    = 4        /**< the second measures, or they agree, again                                     */
};

/** CHECKS item COMPASS: bits 0-7 of the value = interference %, above them why it is a warning (firmware 0.38) */
#define PV2_CHKV_COMPASS_DIFFER  0x100   /**< the two compasses do not agree */
#define PV2_CHKV_COMPASS_LOST    0x200   /**< the compass in use does not measure */

/** CHECKS item RADIO: bits 0-7 of the value = link quality %, above them why it is a warning (firmware 0.51) */
#define PV2_CHKV_RADIO_NO_KILL   0x100   /**< rcKillSw is 0: no switch of the radio stops the motors at once */

enum { PV2_CAL_ACCEL = 1, PV2_CAL_LEVEL = 2, PV2_CAL_GYRO = 3, PV2_CAL_COMPASS = 4,
       PV2_CAL_FLOW_TOF = 5, PV2_CAL_BATTERY = 6, PV2_CAL_MOTORS = 7, PV2_CAL_STICKS = 8 };
enum { PV2_CS_IDLE = 0, PV2_CS_RUNNING = 1, PV2_CS_WAITING_USER = 2, PV2_CS_DONE = 3,
       PV2_CS_FAILED = 4, PV2_CS_SAVED = 5 };

enum { PV2_CHK_BATTERY = 1, PV2_CHK_IMU = 2, PV2_CHK_COMPASS = 3, PV2_CHK_GNSS = 4,
       PV2_CHK_HOME = 5, PV2_CHK_RADIO = 6, PV2_CHK_EKF = 7, PV2_CHK_FAILSAFE = 8,
       PV2_CHK_FLOW = 9, PV2_CHK_THROTTLE = 10, PV2_CHK_CALIBRATION = 11,
       PV2_CHK_USB = 12, /**< FAIL while a USB host is connected: no ARM */
       PV2_CHK_THRUST = 13 /**< firmware 0.7: thrust margin, value = hover thrust needed now, % of the maximum */ };
enum { PV2_CK_OK = 0, PV2_CK_WARN = 1, PV2_CK_FAIL = 2, PV2_CK_NA = 3 };

/* ---------------- payload layouts (little-endian, packed) ----------------
 * As in telemetry.h: fill float fields through memcpy from aligned locals. */
#pragma pack(push, 1)
typedef struct {                  /**< 0x05 CAPS */
    uint8_t  proto;
    uint8_t  fw[3];
    uint8_t  hw_rev;              /**< ASCII letter */
    uint8_t  model;
    uint16_t sensors;
    uint8_t  n_motors;
    uint8_t  frame;
    uint8_t  cells;
    char     name[16];            /**< zero padded */
    char     serial[12];          /**< zero padded */
} pv2_caps_t;                     /**< 39 */

typedef struct {                  /**< 0x06 FLIGHT */
    uint8_t  arm, mode, autom, failsafe;
    uint16_t flags;
    uint8_t  input;
    uint16_t flight_time_s;
    int32_t  alt_rel_cm;
    int16_t  vz_cms;
    uint16_t ground_speed_cms;
    uint16_t heading_cdeg;
    uint16_t home_dist_m;         /**< 0xFFFF n/a */
    uint16_t home_bearing_cdeg;
    uint16_t rth_eta_s;           /**< 0xFFFF n/a */
} pv2_flight_t;                   /**< 25 */

typedef struct {                  /**< 0x07 POWER */
    uint16_t vbat_mv;
    int16_t  current_ca;
    uint16_t used_mah;
    uint8_t  cells;
    uint16_t cell_mv;
    uint8_t  pct;
    uint16_t remain_s;            /**< 0xFFFF n/a */
    uint8_t  warn;
} pv2_power_t;                    /**< 13 */

typedef struct {                  /**< 0x08 NAV */
    uint8_t  fix;                 /**< 0xFF = no GNSS hardware */
    uint8_t  sats;
    uint16_t hdop_x100;
    int32_t  lat_e7, lon_e7;
    int32_t  alt_msl_cm;
    int16_t  vel_ned_cms[3];
    uint16_t tof_mm;              /**< 0xFFFF n/a */
    uint8_t  flow_q;              /**< 0xFF n/a */
    uint32_t baro_pa;
    uint16_t wind_cms;            /**< 0xFFFF n/a */
} pv2_nav_t;                      /**< 31 */

typedef struct {                  /**< 0x09 MOTORS, one entry (after n u8) */
    uint16_t rpm;                 /**< 0xFFFF n/a */
    int8_t   temp_c;              /**< -128 n/a */
    uint8_t  out_pct;
} pv2_motor_t;                    /**< 4 */

typedef struct {                  /**< 0x0A SYSTEM */
    uint8_t  lq;                  /**< 0xFF no receiver / not linked */
    int8_t   rssi, snr;
    uint16_t pkt_rate_hz, tx_power_mw;
    uint8_t  cpu_pct;
    uint16_t loop_hz, jitter_us;
    uint8_t  log_pct;
    int16_t  imu_temp_cc;
    uint16_t vibration_mg;
    uint16_t acc_clip;
    uint16_t att_unc_cdeg;
    uint8_t  est_flags;           /**< bit0 EKF ok, bit1 acc gated, bit2 mag gated, bit3 mag interference */
    uint8_t  mag_interf_pct;
    /* firmware 0.14: memory health (appended; a 23-byte frame from an older firmware has none of it) */
    uint16_t heap_min_free;       /**< bytes, lowest free RTOS heap since boot; 0xFFFF n/a */
    uint16_t stack_min_free;      /**< bytes, smallest stack margin of any task since boot; 0xFFFF n/a */
    char     stack_min_task[4];   /**< name of that task, first 4 chars, NUL padded */
} pv2_system_t;                   /**< 31 */

typedef struct {                  /**< 0x0B EVENT header, then text[len] */
    uint8_t  level;
    uint16_t code;
    int32_t  arg;
    uint8_t  len;
} pv2_event_hdr_t;                /**< 8 */

typedef struct {                  /**< 0x0C PARAM */
    uint16_t id;
    float    value;
    uint8_t  flags;               /**< bit0 dirty (RAM != flash), bit1 read-only */
    uint16_t index, count;
} pv2_param_t;                    /**< 11 */

typedef struct {                  /**< 0x10 LOG_ENTRY (USB) */
    uint16_t id;
    uint8_t  index, count;        /**< position in the list, list size       */
    uint8_t  flags;               /**< bit0 truncated (oldest, beginning overwritten), bit1 being written */
    uint16_t sectors;
    uint32_t t0_ms;               /**< uptime when the log started           */
    uint32_t bytes;               /**< sectors × 4096                        */
} pv2_log_entry_t;                /**< 15 */

typedef struct {                  /**< 0x11 LOG_DATA header (USB), then data */
    uint16_t id;
    uint32_t offset;
} pv2_log_data_hdr_t;             /**< 6 */
#define PV2_LOG_DATA_MAX 240u

/* firmware update */
enum { PV2_FW_IDLE = 0, PV2_FW_ERASING = 1, PV2_FW_RECEIVING = 2, PV2_FW_CHECKING = 3,
       PV2_FW_READY = 4,        /**< complete, signature good: waits for FW_APPLY */
       PV2_FW_RESTARTING = 5, PV2_FW_FAILED = 6 };
enum { PV2_FWE_NONE = 0, PV2_FWE_FLASH = 1,
       PV2_FWE_IMAGE = 2,       /**< damaged, not signed with our key, or for another board */
       PV2_FWE_TIMEOUT = 3 };   /**< no data for 2 minutes */
#define PV2_FWF_CONFIRMED 0x01u /**< the running firmware stays; 0 = on trial: a restart brings the previous one back */
typedef struct {                /**< 0x12 FW: answer to FW_INFO, 5 Hz during an update */
    uint8_t  phase, error, flags;
    uint8_t  progress;          /**< % of the erase */
    uint8_t  chunk;             /**< bytes of image in one FW_DATA, on this link */
    uint16_t room;              /**< bytes it can take after 'next': never send further */
    uint32_t next;              /**< offset it expects; everything before has arrived */
    uint32_t size;              /**< of the image being received */
    uint32_t max;               /**< largest image */
    uint32_t board;             /**< first 4 bytes of the board number in the image (TLV 0x75) */
    uint8_t  id[8];             /**< image being received: start of its SHA-256 (TLV 0x10) */
    uint8_t  run[8];            /**< the same of the running image */
} pv2_fw_t;                     /**< 39 */

typedef struct {                  /**< 0x0D CALIB header */
    uint8_t type, state, step, progress, quality, reason;
} pv2_calib_hdr_t;                /**< 6 */

typedef struct { uint8_t done_mask, current, still_pct; int16_t offset_mg[3]; uint16_t scale_e4[3]; uint16_t fit_err_x100; } pv2_cal_accel_t;   /**< 17 */
typedef struct { int16_t roll_cdeg, pitch_cdeg; uint16_t remaining_ms; int16_t trim_roll_cdeg, trim_pitch_cdeg; } pv2_cal_level_t;              /**< 10 */
typedef struct { uint16_t remaining_ms; int16_t bias_mdps[3]; uint16_t noise_mdps; int16_t temp_cc; } pv2_cal_gyro_t;                            /**< 12 */
typedef struct { uint8_t coverage[5]; uint8_t interf_fc, interf_gps, quality_fc, quality_gps; } pv2_cal_compass_t;                               /**< 9 */
typedef struct { uint16_t tof_mm, height_mm; uint8_t flow_q, match_pct, axes_done; uint16_t scale_x_e4, scale_y_e4; int16_t tof_offset_mm; } pv2_cal_flow_t; /**< 13 */
typedef struct { uint16_t vbat_mv, scale_v_x10, scale_i_e4, used_mah; } pv2_cal_battery_t;                                                         /**< 8 */
typedef struct { uint8_t motor, spinning, rev_mask, ok_mask; } pv2_cal_motors_t;                                                                   /**< 4 */
typedef struct { uint16_t centre[4], min[4], max[4]; uint8_t aux_pos[4]; } pv2_cal_sticks_t;                                                      /**< 28 */

typedef struct {                  /**< 0x0E ACK */
    uint8_t op, seq, result, reason;
} pv2_ack_t;                      /**< 4 */

typedef struct {                  /**< 0x0F CHECKS item (after ready u8, n u8) */
    uint8_t id, state;
    int16_t value;
} pv2_check_t;                    /**< 4 */
#pragma pack(pop)

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(pv2_caps_t)        == 39, "CAPS layout");
_Static_assert(sizeof(pv2_flight_t)      == 25, "FLIGHT layout");
_Static_assert(sizeof(pv2_power_t)       == 13, "POWER layout");
_Static_assert(sizeof(pv2_nav_t)         == 31, "NAV layout");
_Static_assert(sizeof(pv2_motor_t)       == 4,  "MOTORS entry layout");
_Static_assert(sizeof(pv2_system_t)      == 31, "SYSTEM layout");
_Static_assert(sizeof(pv2_event_hdr_t)   == 8,  "EVENT header layout");
_Static_assert(sizeof(pv2_param_t)       == 11, "PARAM layout");
_Static_assert(sizeof(pv2_calib_hdr_t)   == 6,  "CALIB header layout");
_Static_assert(sizeof(pv2_cal_accel_t)   == 17, "CALIB accel layout");
_Static_assert(sizeof(pv2_cal_level_t)   == 10, "CALIB level layout");
_Static_assert(sizeof(pv2_cal_gyro_t)    == 12, "CALIB gyro layout");
_Static_assert(sizeof(pv2_cal_compass_t) == 9,  "CALIB compass layout");
_Static_assert(sizeof(pv2_cal_flow_t)    == 13, "CALIB flow layout");
_Static_assert(sizeof(pv2_cal_battery_t) == 8,  "CALIB battery layout");
_Static_assert(sizeof(pv2_cal_motors_t)  == 4,  "CALIB motors layout");
_Static_assert(sizeof(pv2_cal_sticks_t)  == 28, "CALIB sticks layout");
_Static_assert(sizeof(pv2_ack_t)         == 4,  "ACK layout");
_Static_assert(sizeof(pv2_check_t)       == 4,  "CHECKS item layout");
_Static_assert(sizeof(pv2_log_entry_t)   == 15, "LOG_ENTRY layout");
_Static_assert(sizeof(pv2_log_data_hdr_t) == 6, "LOG_DATA layout");
_Static_assert(sizeof(pv2_fw_t)          == 39, "FW layout");
#endif

#define PV2_EVENT_TEXT_MAX   40u
#define PV2_CHECKS_MAX       13u
#define PV2_MOTORS_MAX       8u
#define PV2_PAYLOAD_MAX      (2u + 4u * PV2_CHECKS_MAX)   /**< largest v2 payload: 54 */
/* ---------------- encoders: payload -> complete frame (A5 5A ... CRC) ----------------
 * Each returns the frame length, 0 if cap is too small. */
size_t pv2_frame(uint8_t type, const void *payload, uint8_t len, uint8_t *out, size_t cap);
size_t pv2_event(uint8_t level, uint16_t code, int32_t arg, const char *text, uint8_t *out, size_t cap);
size_t pv2_ack(uint8_t op, uint8_t seq, uint8_t result, uint8_t reason, uint8_t *out, size_t cap);
size_t pv2_param(uint16_t id, float value, uint8_t flags, uint16_t index, uint16_t count, uint8_t *out, size_t cap);
size_t pv2_checks(uint8_t ready, const pv2_check_t *items, uint8_t n, uint8_t *out, size_t cap);
size_t pv2_motors(const pv2_motor_t *m, uint8_t n, uint8_t *out, size_t cap);
size_t pv2_calib(const pv2_calib_hdr_t *h, const void *data, uint8_t data_len, uint8_t *out, size_t cap);

/** little-endian readers for command payloads (unaligned-safe) */
static inline uint16_t pv2_rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline int16_t  pv2_rd_i16(const uint8_t *p) { return (int16_t)pv2_rd_u16(p); }
float pv2_rd_f32(const uint8_t *p);

#endif /* PROTO_V2_H */
