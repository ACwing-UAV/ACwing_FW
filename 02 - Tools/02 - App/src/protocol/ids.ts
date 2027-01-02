/**
 * ACwing app protocol v2 – identifiers.
 *
 * Single source of truth for the app side. The firmware side is specified in
 * `HANDOVER_FW.md` (same folder as this app) and must use the same numbers.
 *
 * Transport (unchanged from phase 2, App/bsp/ble_tlm_svc.c):
 *   service 7E4A0001-…, TLM notify 7E4A0002-…, CMD write 7E4A0003-… (≤ 20 bytes)
 * Frames (unchanged, App/telemetry/telemetry.h):
 *   A5 5A | TYPE | LEN | PAYLOAD | CRC16-CCITT-FALSE (LSB, MSB), little-endian
 */

export const BLE = {
  service: "7e4a0001-2c6b-4f8e-9a5d-3b1c0e1d2f30",
  tlm: "7e4a0002-2c6b-4f8e-9a5d-3b1c0e1d2f30",
  cmd: "7e4a0003-2c6b-4f8e-9a5d-3b1c0e1d2f30",
  namePrefixes: ["ACw", "IEKF", "STM32WB"],
  cmdMaxLen: 20,
} as const;

export const PROTO_VERSION = 2;

/** Telemetry frame types, drone → app. 0x01–0x04 already exist in the firmware. */
export const FT = {
  STATE: 0x01, // 71 B, existing
  INIT: 0x02, // 137 B, existing
  STATUS: 0x03, // 62 B (54 B phase 1), existing
  REPLAY: 0x04, // USB only, ignored by the app
  CAPS: 0x05,
  FLIGHT: 0x06,
  POWER: 0x07,
  NAV: 0x08,
  MOTORS: 0x09,
  SYSTEM: 0x0a,
  EVENT: 0x0b,
  PARAM: 0x0c,
  CALIB: 0x0d,
  ACK: 0x0e,
  CHECKS: 0x0f,
  // flight log (firmware 0.5.0): answers to LOG_LIST / LOG_READ, over BLE and USB
  LOG_ENTRY: 0x10,
  LOG_DATA: 0x11,
  /** firmware update of the STM32H743 (ADR 0024, firmware 0.46), over BLE and USB */
  FW: 0x12,
  /** PC/app → drone over USB only: payload = op, seq, args (the bytes a BLE CMD write carries) */
  CMD: 0x20,
} as const;

/** Command opcodes, app → drone, written on CMD. Format: [op][seq][payload…] (except legacy 0x01/0x02). */
export const OP = {
  SEND_INIT: 0x01, // legacy, [0x01]
  STATE_DECIM: 0x02, // legacy, [0x02, N]
  HEARTBEAT: 0x10,
  RC: 0x11,
  ARM: 0x12,
  DISARM: 0x13,
  TAKEOFF: 0x14,
  LAND: 0x15,
  RTH: 0x16,
  HOLD: 0x17,
  KILL: 0x18,
  SET_MODE: 0x19,
  LAUNCH: 0x1a, // hand launch (ADR 0011), ARM magic, firmware >= 0.11
  FLIP: 0x1b, // autonomous flip (ADR 0012), axis u8, firmware >= 0.13
  STAND: 0x1d, // one axis on the tuning stand: ARM magic, axis u8 (0 roll, 1 pitch), firmware >= 0.57
  FIND: 0x1c, // the motors play a siren on the ground, seconds u8 (0 = stop), firmware >= 0.56
  GUIDED: 0x1e, // guided mode (ADR 0033): on u8, radius u8 (m, 0 = 5), firmware >= 0.59
  MOVE: 0x1f, // one order of it: id u8, forward, left, up i16 cm, turn i16 0.1 deg (+ left), speed u16 cm/s
  VELOCITY: 0x28, // a speed instead, holds for 0.5 s: forward, left, up i16 cm/s, turn i16 0.1 deg/s (+ left), firmware >= 0.60
  PARAM_GET: 0x20,
  PARAM_SET: 0x21,
  PARAM_SAVE: 0x22,
  PARAM_DEFAULTS: 0x23,
  PARAM_LIST: 0x24,
  CAL_START: 0x30,
  CAL_CAPTURE: 0x31,
  CAL_ABORT: 0x32,
  CAL_SAVE: 0x33,
  CAL_RESTORE: 0x34,
  CAL_SET_REF: 0x35,
  MOTOR_TEST: 0x36,
  MOTOR_REVERSE: 0x37,
  MOTOR_REMAP: 0x38,
  STREAM_RATES: 0x40,
  REQUEST: 0x41,
  SET_NAME: 0x42,
  /** unix_s u32, ms u16, tz_min i16: wall clock for the flight log (firmware >= 0.6) */
  SET_TIME: 0x43,
  // flight log (firmware 0.5.0). BLE: last flight only, no erase. USB: every log, erase.
  LOG_LIST: 0x50,
  LOG_READ: 0x51,
  LOG_ERASE: 0x52,
  // firmware update (ADR 0024, firmware 0.46), BLE and USB
  FW_INFO: 0x60,
  FW_BEGIN: 0x61,
  /** seq 0, offset u32, bytes: no ACK; the only command longer than BLE.cmdMaxLen */
  FW_DATA: 0x62,
  FW_APPLY: 0x63,
  FW_ABORT: 0x64,
} as const;

export const ARM_MAGIC = [0xa5, 0x5a] as const;
export const KILL_MAGIC = [0x4b, 0x49, 0x4c, 0x4c] as const; // "KILL"
export const PROPS_OFF_MAGIC = 0x50; // 'P'
export const WIPE_MAGIC = [0x57, 0x49, 0x50, 0x45] as const; // "WIPE", LOG_ERASE

/** FC USB port: CDC virtual COM port (ST development pair until a product id is assigned). */
export const USB_IDS = { vendorId: 0x0483, productId: 0x5740 } as const;

/** ACK result codes */
export enum AckResult {
  OK = 0,
  REJECTED = 1,
  BUSY = 2,
  INVALID = 3,
  UNSUPPORTED = 4,
  IN_PROGRESS = 5,
}

/** ACK detail / rejection reasons */
export enum Reason {
  NONE = 0,
  NOT_LANDED = 1,
  CHECKS_FAILING = 2,
  THROTTLE_NOT_LOW = 3,
  NO_GPS = 4,
  BATTERY_LOW = 5,
  NO_HOME = 6,
  RADIO_OVERRIDE = 7,
  ARMED = 8,
  PROPS_CONFIRM_MISSING = 9,
  NOT_ARMED = 10,
  CALIBRATING = 11,
  NOT_CALIBRATING = 12,
  NOT_STILL = 13,
  OUT_OF_RANGE = 14,
  UNKNOWN_PARAM = 15,
  SENSOR_MISSING = 16,
  /** ARM / TAKEOFF / MOTOR_TEST while a USB host is connected (firmware >= 0.6) */
  USB_CONNECTED = 17,
  /** flight command over the USB link: ground link only */
  NOT_OVER_USB = 18,
  /** configuration change from the link that does not have control (the first link opened has it) */
  OTHER_LINK = 19,
  /** not enough thrust-to-weight now for the manoeuvre (hand launch, flip; firmware >= 0.11) */
  THRUST_LOW = 20,
  /** MOTOR_TEST / motors calibration on a firmware built without motor outputs (MOTORS_ENABLE = 0; firmware >= 0.16.2) */
  MOTORS_DISABLED = 21,
  /** MOTOR_REVERSE: not done in software, two of the three wires must be swapped (firmware >= 0.16.4) */
  FIXED_DIRECTION = 22,
  /** ACRO, LAUNCH or FLIP while the indoor rules apply (parameter flightArea; firmware >= 0.18) */
  INDOOR = 23,
  /** ARM while the indoor rules apply, without a ToF that answers (firmware >= 0.18) */
  NO_TOF = 24,
  NO_BRIDGE = 25, // firmware 0.25: the Bluetooth module does not answer (flight boards with a separate one)
  NO_FRAME = 26, // firmware 0.30: no frame profile chosen, or number of cells not set or wrong
  MOTOR_LAYOUT = 27, // firmware 0.30: motor layout or outputs not possible on this board, or changed and not restarted yet
  FW_UPDATE = 28, // firmware 0.46: a firmware update is running
  FW_UNCONFIRMED = 29, // firmware 0.46: the running firmware is still on trial, no update yet
  RADIO_KILL = 30, // firmware 0.50: the KILL switch of the radio is on (rcKillSw)
  WRONG_BOARD = 31, // firmware 0.55: built for another revision of the board
  STICKS = 32, // firmware 0.59: GUIDED with a stick out of the centre, or without RC
}

/** phases of a firmware update on the drone (FW frame) */
export enum FwPhase { IDLE, ERASING, RECEIVING, CHECKING, READY, RESTARTING, FAILED }

export enum FlightMode {
  ACRO = 0,
  ANGLE = 1,
  ALT_HOLD = 2,
  POS_HOLD = 3,
}

export enum ArmState {
  DISARMED = 0,
  ARMED = 1,
}

export enum AutoAction {
  NONE = 0,
  TAKEOFF = 1,
  LAND = 2,
  RTH = 3,
  HOLD = 4,
  FAILSAFE = 5,
  /** hand launch (ADR 0011): armed with the motors stopped until the toss, then recovery */
  LAUNCH = 6,
  /** autonomous flip (ADR 0012) */
  FLIP = 7,
  /** one axis on the tuning stand (ADR 0030) */
  STAND = 8,
  /** a program flies (ADR 0033) */
  GUIDED = 9,
}

/** FLIGHT.failsafe bits */
export const FS = {
  APP_LINK: 1 << 0,
  RADIO: 1 << 1,
  BATTERY: 1 << 2,
  GEOFENCE: 1 << 3,
  GPS: 1 << 4,
  FLOW: 1 << 5,
} as const;

/** FLIGHT.flags bits */
export const FF = {
  IN_AIR: 1 << 0,
  LANDED: 1 << 1,
  HOME_SET: 1 << 2,
  GEOFENCE_ON: 1 << 3,
  BEGINNER: 1 << 4,
  ARM_BLOCKED: 1 << 5,
} as const;

export enum InputSource {
  NONE = 0,
  APP = 1,
  ELRS = 2,
}

/** CAPS.sensors bits */
export const SENSOR = {
  IMU: 1 << 0,
  BARO: 1 << 1,
  MAG_FC: 1 << 2,
  MAG_GPS: 1 << 3,
  GNSS: 1 << 4,
  FLOW: 1 << 5,
  TOF: 1 << 6,
  ESC_TLM: 1 << 7,
  CURRENT: 1 << 8,
  ELRS: 1 << 9,
  LEDS: 1 << 10,
  FLASH_LOG: 1 << 11,
} as const;

export enum Model {
  INDOOR = 0,
  OUTDOOR = 1,
}

export enum FrameType {
  QUAD_X = 0,
  HEXA_X = 1,
  OCTO_X = 2,
  Y6 = 3, // firmware 0.30
  X8 = 4,
}

export enum BattWarn {
  OK = 0,
  LOW = 1,
  CRITICAL = 2,
  EMERGENCY = 3,
}

export enum EventLevel {
  INFO = 0,
  WARN = 1,
  ERROR = 2,
  CRITICAL = 3,
}

/** EVENT DISARMED arg: why the motors stopped (firmware >= 0.16.3; 0 before it). proto_v2.h PV2_DISARM_* */
export enum DisarmCause {
  COMMAND = 0,
  NO_TAKEOFF = 1,
  LANDED = 2,
  APP_LINK = 3,
  RADIO_LINK = 4,
  KILL = 5,
  LAUNCH = 6,
  IMU = 7, // firmware 0.16.9: no gyro for 50 ms while armed (#106)
  CRASH = 8, // firmware 0.19: crash or grab detected
  CONTROL = 9, // firmware 0.27: the control gave a number that is not one
  MOTOR = 10, // firmware 0.41: a motor does not turn, on the ground
  STAND = 11, // firmware 0.57: end of a test on the tuning stand
}

/** EVENT codes. The app translates known codes; unknown ones show the text sent by the drone. */
export enum EventCode {
  ARMED = 1,
  DISARMED = 2,
  TAKEOFF_STARTED = 3,
  LANDED = 4,
  MODE_CHANGED = 5,
  RTH_STARTED = 6,
  HOME_SET = 7,
  /** firmware extension: no lift-off within 6 s, back on the ground */
  TAKEOFF_ABORTED = 8,
  /** WARN: a radio-switch command refused, arg = op << 8 | reason (firmware >= 0.8) */
  RADIO_REFUSED = 9,
  /** hand launch (firmware >= 0.11): INFO ready, INFO released (arg = ms to the motor start), WARN aborted (arg = reason) */
  LAUNCH_READY = 10,
  LAUNCH_RELEASED = 11,
  LAUNCH_ABORTED = 12,
  /** flip (firmware >= 0.13): INFO done (arg = height lost, cm), WARN aborted (arg = phase << 8 | reason) */
  FLIP_DONE = 13,
  FLIP_ABORTED = 14,
  /** tuning stand (firmware >= 0.57): the texts of the drone carry the numbers. proto_v2.h PV2_E_STAND_* */
  STAND_ABORTED = 15,
  STAND_GAIN = 16,
  STAND_LAG = 17,
  STAND_NO_MODEL = 18,
  FAILSAFE_APP_LINK = 20,
  FAILSAFE_RADIO = 21,
  FAILSAFE_BATTERY = 22,
  GEOFENCE_BREACH = 23,
  GPS_LOST = 24, // firmware 0.48: arg 0 = no good solution, 1 = the motion says that the compass is wrong
  FLOW_LOST = 25,
  BATTERY_LOW = 30,
  BATTERY_CRITICAL = 31,
  BATTERY_EMERGENCY = 32,
  /** firmware extension (ERROR): the battery task stopped, battery unknown */
  BATTERY_MONITOR_LOST = 33,
  MAG_INTERFERENCE = 40,
  HIGH_VIBRATION = 41,
  MOTOR_HOT = 42,
  RADIO_OVERRIDE = 43,
  /** WARN: hover thrust estimate outside 0.35..0.75, arg = thrust x 1000 (firmware >= 0.7) */
  HOVER_THRUST = 44,
  IMU_LOST = 45, // firmware 0.16.9 (ERROR): no gyro for 50 ms, the sensor is being restarted; arg = outages since boot
  IMU_RECOVERED = 46, // firmware 0.16.9 (INFO): arg = outage ms
  CRASH_STOP = 47, // firmware 0.19 (CRITICAL): crash or grab, motors off; arg = rule << 8 | value (1 tilt deg, 2 blocked torque %, 3 spin rad/s)
  FLIGHT_RECORD = 48, // firmware 0.24 (INFO): at every disarm; arg: link/flightRecord.ts
  BRIDGE_RESET = 49, // firmware 0.25 (ERROR): the Bluetooth module did not answer and was reset; arg = resets since the start
  NO_STICKS = 53, // firmware 0.28 (ERROR): HEARTBEAT but no RC in the air; arg = AutoAction started: HOLD, then LAND after fsHoverTime
  TOF_LOST = 54, // firmware 0.28 (ERROR): indoors, no height from the ToF for 2 s: landing
  ESC_LOST = 55, // firmware 0.33 (CRITICAL): one ESC of two stopped (X8, octo X), landing at once on the other; arg 0 = A, 1 = B
  COMPASS = 56, // firmware 0.38: in flight the heading changed compass; arg 1 = the other one (WARN), 2 = none, gyro only (ERROR), 3 = back (INFO)
  MOTOR_STOPPED = 57, // firmware 0.40 (CRITICAL): armed, this motor does not turn although it is asked to; arg = motor 1..n
  IMU_SPARE = 59, // firmware 0.43 (CRITICAL, ERROR, WARN, INFO): second IMU; arg 1 = flying on it, 2 = it does not measure, 3 = the two disagree, 4 = good again
  MOTOR_OUT = 58, // firmware 0.41 (CRITICAL): flying on without this motor; arg = motor 1..n, + 256 heading not controlled, + 512 landing at once; motor 0: turns too fast, landing
  CALIB_DONE = 50,
  CALIB_FAILED = 51,
  FC_RESTARTED = 52, // firmware 0.27 (ERROR): the previous run ended badly; arg = reason << 24 | address (restart.h)
  RTH_STOPPED = 61, // firmware 0.49: the return cannot go on, landing here; arg 1 no position, 2 not getting closer, 3 no height, 4 away from home
  GUIDED_DONE = 62, // firmware 0.59 (INFO): the order is done; arg = its id
  GUIDED_ENDED = 63, // firmware 0.59: arg = reason << 8 | id cut short; reason 1 off, 2 sticks, 3 another command or failsafe, 4 no position, 5 not getting closer
  PARAMS_SAVED = 60,
  MOTOR_KILLED = 70,
}

export enum CalType {
  ACCEL = 1,
  LEVEL = 2,
  GYRO = 3,
  COMPASS = 4,
  FLOW_TOF = 5,
  BATTERY = 6,
  MOTORS = 7,
  STICKS = 8,
}

export enum CalState {
  IDLE = 0,
  RUNNING = 1,
  WAITING_USER = 2,
  DONE = 3,
  FAILED = 4,
  SAVED = 5,
}

/** CHECKS item ids */
export enum CheckId {
  BATTERY = 1,
  IMU = 2,
  COMPASS = 3,
  GNSS = 4,
  HOME = 5,
  RADIO = 6,
  EKF = 7,
  FAILSAFE = 8,
  FLOW = 9,
  THROTTLE = 10,
  CALIBRATION = 11,
  /** FAIL while a USB host is connected: no ARM (firmware >= 0.6) */
  USB = 12,
  /** thrust margin: hover thrust at the present voltage, % of the maximum; WARN above 80 (firmware >= 0.7) */
  THRUST = 13,
}

export enum CheckState {
  OK = 0,
  WARN = 1,
  FAIL = 2,
  NA = 3,
}

/** Drone-side parameters (PARAM_GET/SET, PARAM frame). Values are float32 on the wire. */
export interface ParamDef {
  id: number;
  key: string;
  def: number;
  min: number;
  max: number;
  step: number;
  unit?: string;
  /** enum options (value → i18n key) */
  options?: number[];
  /** sensor bits required for the parameter to be shown */
  needs?: number;
}

export const PARAMS: ParamDef[] = [
  { id: 1, key: "takeoffAlt", def: 1.0, min: 0.5, max: 3, step: 0.1, unit: "m" },
  { id: 2, key: "landSpeed", def: 0.7, min: 0.3, max: 1.5, step: 0.1, unit: "m/s" },
  { id: 3, key: "autoDisarm", def: 2, min: 1, max: 10, step: 1, unit: "s" },
  { id: 4, key: "maxTilt", def: 30, min: 10, max: 45, step: 1, unit: "°" },
  { id: 5, key: "maxYawRate", def: 120, min: 30, max: 360, step: 10, unit: "°/s" },
  { id: 6, key: "maxClimb", def: 2.0, min: 0.5, max: 5, step: 0.1, unit: "m/s" },
  { id: 7, key: "maxHSpeed", def: 8, min: 1, max: 15, step: 1, unit: "m/s" },
  { id: 8, key: "beginner", def: 0, min: 0, max: 1, step: 1 },
  { id: 10, key: "fsAppShort", def: 0, min: 0, max: 1, step: 1, options: [0, 1] },
  { id: 11, key: "fsAppLong", def: 2, min: 1, max: 2, step: 1, options: [2, 1] },
  { id: 12, key: "fsRadio", def: 2, min: 0, max: 2, step: 1, options: [2, 1, 0] },
  { id: 13, key: "fsGpsLost", def: 0, min: 0, max: 2, step: 1, options: [0, 1, 2], needs: SENSOR.GNSS },
  { id: 14, key: "fsFlowLost", def: 0, min: 0, max: 1, step: 1, options: [0, 1], needs: SENSOR.FLOW },
  { id: 20, key: "battWarn", def: 3.6, min: 3.3, max: 3.9, step: 0.05, unit: "V" },
  { id: 21, key: "battCrit", def: 3.5, min: 3.2, max: 3.8, step: 0.05, unit: "V" },
  { id: 22, key: "battEmerg", def: 3.3, min: 3.0, max: 3.6, step: 0.05, unit: "V" },
  // firmware extensions (0.5.0): 0 = unknown capacity / cells detected automatically
  { id: 25, key: "battCritAct", def: 1, min: 1, max: 2, step: 1, options: [1, 2], needs: SENSOR.GNSS },   // firmware 0.49.1
  { id: 23, key: "battCapacity", def: 0, min: 0, max: 20000, step: 10, unit: "mAh", needs: SENSOR.CURRENT },
  { id: 24, key: "battCells", def: 0, min: 0, max: 6, step: 1, unit: "S", options: [0, 1, 2, 3, 4, 5, 6] },
  { id: 30, key: "gfMaxAlt", def: 30, min: 5, max: 120, step: 1, unit: "m" },
  { id: 31, key: "gfCeiling", def: 2.0, min: 1, max: 4, step: 0.1, unit: "m", needs: SENSOR.TOF },
  // gfMaxDist and gfAction: applied since firmware 0.49 (link/goesHome.ts)
  { id: 32, key: "gfMaxDist", def: 150, min: 20, max: 500, step: 10, unit: "m", needs: SENSOR.GNSS },
  { id: 33, key: "gfAction", def: 0, min: 0, max: 2, step: 1, options: [0, 1, 2] },
  { id: 40, key: "rthAlt", def: 30, min: 5, max: 60, step: 1, unit: "m", needs: SENSOR.GNSS },
  { id: 41, key: "rthStickCancel", def: 1, min: 0, max: 1, step: 1, needs: SENSOR.GNSS },
  { id: 50, key: "armRequireChecks", def: 1, min: 0, max: 1, step: 1 },
  { id: 60, key: "compassPrimary", def: 1, min: 0, max: 1, step: 1, options: [1, 0], needs: SENSOR.MAG_GPS },
  // firmware extension (0.5.0): flight log in the drone flash
  { id: 70, key: "logMode", def: 1, min: 0, max: 2, step: 1, options: [1, 2, 0], needs: SENSOR.FLASH_LOG },
  // raw record of the IMUs on the memory card, for the vibration (firmware 0.52); changed on the ground only
  { id: 122, key: "rawLog", def: 0, min: 0, max: 2, step: 1, options: [0, 1, 2], needs: SENSOR.FLASH_LOG },
  // phase 3 (firmware 0.7.0): mixer and loop tuning. Torques in normalised thrust per motor (att_ctrl.h, mixer.h)
  { id: 80, key: "hoverThr", def: 0.51, min: 0.08, max: 0.85, step: 0.01 },
  { id: 81, key: "thrCurve", def: 1, min: 0, max: 1, step: 0.05 },
  // highest ESC throttle (firmware 0.30): 0.80 so that a reset of the settings is safe
  { id: 82, key: "motorMax", def: 0.8, min: 0.5, max: 1, step: 0.01 },
  { id: 90, key: "rateP", def: 0.02, min: 0.002, max: 0.1, step: 0.001 },
  { id: 91, key: "rateI", def: 0.2, min: 0, max: 2, step: 0.01 },
  { id: 92, key: "rateD", def: 0.0004, min: 0, max: 0.004, step: 0.0001 },
  { id: 93, key: "yawP", def: 0.04, min: 0.002, max: 0.2, step: 0.001 },
  { id: 94, key: "yawI", def: 0.2, min: 0, max: 2, step: 0.01 },
  { id: 95, key: "attP", def: 6, min: 1, max: 15, step: 0.1, unit: "1/s" },
  { id: 96, key: "gyroLpf", def: 90, min: 20, max: 250, step: 1, unit: "Hz" },
  { id: 97, key: "dtermLpf", def: 70, min: 20, max: 250, step: 1, unit: "Hz" },
  { id: 98, key: "gyroNotch", def: 0, min: 0, max: 400, step: 1, unit: "Hz" },
  { id: 99, key: "motorIdle", def: 0.05, min: 0.02, max: 0.15, step: 0.01 },
  // RC receiver (firmware 0.7.0): protocol and channel order of the receiver on the FC (control/rc_input.h)
  { id: 100, key: "rcProtocol", def: 1, min: 0, max: 4, step: 1, options: [1, 2, 3, 4, 0] },
  { id: 101, key: "rcMap", def: 0, min: 0, max: 1, step: 1, options: [0, 1] },
  // RC switches (firmware 0.8.0, control/rc_switches.h): arm switch AUX1, mode switch AUX2
  { id: 102, key: "rcArmSwKill", def: 1, min: 0, max: 1, step: 1, options: [1, 0] },
  { id: 103, key: "rcModeMap", def: 0, min: 0, max: 2, step: 1, options: [0, 1, 2] },
  // KILL switch of the radio on AUX3 or AUX4: it acts whoever flies (firmware 0.50)
  { id: 121, key: "rcKillSw", def: 0, min: 0, max: 2, step: 1, options: [0, 1, 2] },
  // hand launch (firmware 0.11, ADR 0011)
  { id: 104, key: "launchDrop", def: 0, min: 0, max: 1, step: 1, options: [0, 1] },
  // control law (firmware 0.12, ADR 0013): 0 the default cascade, 1-3 laws registered in the firmware
  { id: 105, key: "ctlLaw", def: 0, min: 0, max: 3, step: 1, options: [0, 1, 2, 3] },
  // autonomous flip (firmware 0.13, ADR 0012)
  { id: 106, key: "flipRate", def: 1400, min: 600, max: 2000, step: 50, unit: "°/s" },
  { id: 107, key: "flipMinH", def: 2, min: 1, max: 5, step: 0.1, unit: "m" },
  { id: 108, key: "flipMinTw", def: 1.6, min: 1.3, max: 2.5, step: 0.05 },
  // indoor rules (firmware 0.18, control/indoor_rules.h): 0 auto = indoor without a GNSS board
  { id: 34, key: "flightArea", def: 0, min: 0, max: 2, step: 1, options: [0, 1, 2] },
  // optical flow (firmware 0.29, app/flow_tof.h): true distance / distance measured by the sensor
  { id: 109, key: "flowScale", def: 1, min: 0.4, max: 2.5, step: 0.01, needs: SENSOR.FLOW },
  // drift of the barometer with its temperature, measured on each board (firmware 0.54, app/board_temp.h)
  { id: 123, key: "baroTempCo", def: 0, min: -1, max: 1, step: 0.01, unit: "Pa/°C", needs: SENSOR.BARO },
  // frame profile (firmware 0.30, control/frame.h): choosing it writes hoverThr, thrCurve, motorMax and battCells; 0 = no arming
  { id: 110, key: "frame", def: 0, min: 0, max: 3, step: 1, options: [0, 1, 3] },
  // motor layout and ESC output of each motor (firmware 0.30, control/motor_layout.h), read when the drone starts; all outputs 0 = default
  { id: 111, key: "motorLayout", def: 0, min: 0, max: 4, step: 1, options: [0, 1, 3, 2, 4] },
  ...[1, 2, 3, 4, 5, 6, 7, 8].map((m) => ({ id: 111 + m, key: `motorOut${m}`, def: 0, min: 0, max: 8, step: 1, options: [0, 1, 2, 3, 4, 5, 6, 7, 8] })),
  // magnets of the motors (firmware 0.40, control/esc_tlm.h): turns the electrical speed of the ESC into the rpm shown
  { id: 120, key: "motorPoles", def: 14, min: 2, max: 40, step: 2, needs: SENSOR.ESC_TLM },
  // warnings played by the motors on the ground (firmware 0.56, control/fc_tones.c)
  { id: 124, key: "motorTones", def: 1, min: 0, max: 1, step: 1, options: [0, 1] },
  // longest failsafe hover (firmware 0.22, control/hover_timeout.h): seconds without the link, then the drone lands
  { id: 15, key: "fsHoverTime", def: 5, min: 2, max: 30, step: 1, unit: "s" },
];

export const PARAM_BY_KEY: Record<string, ParamDef> = Object.fromEntries(PARAMS.map((p) => [p.key, p]));
export const PARAM_BY_ID: Record<number, ParamDef> = Object.fromEntries(PARAMS.map((p) => [p.id, p]));

/** Failsafe/geofence action values used by the enum parameters */
export const ACTION = {
  fsAppShort: { 0: "hover", 1: "land" },
  fsAppLong: { 0: "hover", 1: "land", 2: "rth" },
  fsRadio: { 0: "hover", 1: "land", 2: "rth" },
  battCritAct: { 1: "land", 2: "rth" },
  fsGpsLost: { 0: "useFlow", 1: "altHold", 2: "land" },
  fsFlowLost: { 0: "altHoldWarn", 1: "land" },
  flightArea: { 0: "areaAuto", 1: "areaIndoor", 2: "areaOutdoor" },
  gfAction: { 0: "stopBack", 1: "hover", 2: "rth" },
  compassPrimary: { 0: "compassFc", 1: "compassGps" },
  battCells: { 0: "cellsNotSet" },
  frame: { 0: "frameNone", 1: "frameB1", 3: "frameCustom" },
  motorLayout: { 0: "layoutQuad", 1: "layoutHexa", 2: "layoutOcto", 3: "layoutY6", 4: "layoutX8" },
  ...Object.fromEntries([1, 2, 3, 4, 5, 6, 7, 8].map((m) => [`motorOut${m}`, { 0: "outDefault" }])),
  logMode: { 0: "logOff", 1: "logArmed", 2: "logAlways" },
  rawLog: { 0: "logOff", 1: "logArmed", 2: "logAlways" },
  rcProtocol: { 0: "rcNone", 1: "rcCrsf", 2: "rcSbus", 3: "rcIbus", 4: "rcDsm" },
  rcMap: { 0: "mapAetr", 1: "mapTaer" },
  rcArmSwKill: { 0: "swRefused", 1: "swKill" },
  rcKillSw: { 0: "modeMapOff", 1: "killAux3", 2: "killAux4" },
  rcModeMap: { 0: "modeMapOff", 1: "modeMapHold", 2: "modeMapAcro" },
  launchDrop: { 0: "launchTossOnly", 1: "launchDropToo" },
  ctlLaw: { 0: "ctlLawCascade", 1: "ctlLawUser1", 2: "ctlLawUser2", 3: "ctlLawUser3" },
} as Record<string, Record<number, string>>;
