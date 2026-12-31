/**
 * @file  app_config.h
 * @brief Configuration of the shared flight code: rates and filters of the IMU, estimator, axes of the compasses, Bluetooth
 *        telemetry. What belongs to one board is in 04 - FC_H7_FW/board/.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#define DEG2RAD_F 0.017453292519943295f

/* ---------------- IMU ---------------- */
#define APP_IMU_ODR            IMU_ODR_960HZ
#define APP_GY_LPF1_BW         LSM6DSV16X_GY_LIGHT    /**< gyro anti-alias filter: to be tuned */
#define APP_XL_LPF2_ENABLE     1
#define APP_XL_LPF2_BW         LSM6DSV16X_XL_STRONG
#define APP_MAG_FAST           1       /**< LIS2MDL 100 Hz, hub 120 Hz: halves the age of mag data */
/* ---------------- rates (derived) ---------------- */
#define APP_STEP_HZ            960u    /**< propagation + rate loop                */
#define APP_STEPS_PER_ACC      4u      /**< -> 240 Hz acc update + attitude loop   */
/* ---------------- static calibration ---------------- */
#define APP_CALIB_SAMPLES      100u    /**< mag samples at ~50 Hz -> ~2 s standing still */
#define APP_CALIB_GYRO_STILL   (5.0f * DEG2RAD_F)

/* ---------------- IEKF ----------------
 * State: attitude (3) + gyro bias (3). IEKF_ESTIMATE_BIAS = 0 -> 3 states.
 * sigma_gyro is the EFFECTIVE gyro process noise (Q = sigma^2 * dt).
 * It must cover not only the sensor noise (~0.003 deg/s/rtHz from the datasheet)
 * but also what the model ignores: scale-factor error, misalignment,
 * acceleration sensitivity. In simulation with 1% scale error and 1 deg of
 * misalignment: sigma 0.1 -> RMSE 1.17 deg, sigma 0.5 -> 0.42 deg.
 * Hence 0.5: it can be lowered only after calibrating gyro scale and
 * misalignment (see 03 - Docs/theory/iekf-embedded.md). */
#define IEKF_SIGMA_GYRO        (0.5f * DEG2RAD_F)
#define IEKF_SIGMA_BIAS        1e-4f
#define IEKF_SIGMA_VEC_MIN     0.01f
#define IEKF_ACC_TOL           0.08f
#define IEKF_MAG_TOL           0.08f
#define IEKF_P0_ATT            ((2.0f * DEG2RAD_F) * (2.0f * DEG2RAD_F))
#define IEKF_P0_BIAS           ((0.2f * DEG2RAD_F) * (0.2f * DEG2RAD_F))
#define IEKF_ESTIMATE_BIAS     1
#define IEKF_ADAPTIVE          1
#define IEKF_TILT_COMP_MAG     1

/* ---------------- robustness (external accelerations / magnetic disturbances) ----
 * Accelerometer: R inflated by NIS/gate when the innovation is inconsistent with
 * the covariance (this also catches accelerations PERPENDICULAR to gravity, which
 * the magnitude check barely sees), with a memory of IEKF_INFL_TAU_S.
 * Magnetometer: de-weighted when the measured field-gravity angle departs from
 * the calibration value (independent of the estimate: it does not slow down yaw
 * recovery).
 * Stillness detector: board at rest -> the accelerometer is trusted again at once. */
#define IEKF_ACC_NIS_GATE      4.0f
#define IEKF_MAG_NIS_GATE      0.0f                  /**< not recommended, see iekf.h */
#define IEKF_INFL_TAU_S        0.5f
#define IEKF_DIP_TOL           (5.0f * DEG2RAD_F)
#define IEKF_DECOUPLE          0                     /**< tried: does not help, see 03 - Docs/theory/iekf-embedded.md */
/* "Lockout" protection: without it, a true attitude error during motion inflates
 * R_acc forever (recovery > 20 s). The inflation is capped and, if the innovation
 * is persistent in the world frame (a true error, not shaking), after
 * IEKF_LOCKOUT_S the covariance is reopened and the accelerometer trusted again. */
#define IEKF_RESET_JACOBIAN    1
/* Tangential vector innovation: the radial part of y - yhat (along yhat) is
 * dropped, it is outside the range of H and only inflated the NIS of large
 * errors (see 03 - Docs/theory/iekf-embedded.md, "Tangential innovation"). */
#define IEKF_TANGENT_INNOV     1
#define IEKF_INFL_MAX          100.0f
#define IEKF_LOCKOUT_S         0.5f
#define IEKF_LOCKOUT_BUMP      ((10.0f * DEG2RAD_F) * (10.0f * DEG2RAD_F))
#define IEKF_GRACE_S           0.25f
#define IEKF_PERSIST_TAU_S     1.0f
#define IEKF_PERSIST_RATIO     0.6f
#define IEKF_PERSIST_MIN       0.02f

/* ---------------- diagnostic comparison profile ----------------
 * 1 = filter as in the earlier "works better" version: no inflation cap,
 *     no lockout protection, no error reset. */
#define APP_PROFILE_PREVIOUS   0
#if APP_PROFILE_PREVIOUS
#undef  IEKF_RESET_JACOBIAN
#define IEKF_RESET_JACOBIAN    0
#undef  IEKF_INFL_MAX
#define IEKF_INFL_MAX          1e4f
#undef  IEKF_LOCKOUT_S
#define IEKF_LOCKOUT_S         0.0f
#endif
#define APP_STILL_ACC_TOL      0.02f
#define APP_STILL_GYRO_THR     (3.0f * DEG2RAD_F)
#define APP_STILL_TIME_S       0.3f

/* ---------------- comparison with the original MATLAB filter ----------------
 * 1 = disables the extensions that the original iekfAttitude.m does not have
 *     (NIS inflation, dip check, stillness detector, variance due to the age of
 *     the mag sample, error reset). The embedded filter must then match the
 *     original up to float32 precision: this proves that the C code implements
 *     the equations validated in MATLAB.
 * 0 = full configuration: the comparison quantifies the effect of the extensions. */
#ifndef APP_COMPARE_ORIGINAL            /* REPLAY=2 of 04 - FC_H7_FW */
#define APP_COMPARE_ORIGINAL   0
#endif
/* 1 = every call of the filter goes to the PC over USB (REPLAY frames, 03 - Docs/tools/validation.md): REPLAY=1 or 2 of 04 - FC_H7_FW */
#ifndef APP_TLM_REPLAY
#define APP_TLM_REPLAY         0
#endif

/* ---------------- compass of the GPS board -> body ----------------
 * The matrices of the other sensors are in board_pins.h of each board. */
/* IIS2MDC of the GPS board -> body (x forward, y left, z up), board mounted with the chevrons to the front. Rev A and rev C,
 * from the layout: bottom side, 0 deg, so x to the right, y forward, and z down because the axes are left-handed (ADR 0029).
 * On rev B the layout has it turned by 180 deg: { 0, -1, 0,  1, 0, 0,  0, 0, -1 }. */
#ifndef APP_GPS_MAG_MAP
#define APP_GPS_MAG_MAP { 0.0f, 1.0f, 0.0f,   -1.0f, 0.0f, 0.0f,   0.0f, 0.0f, -1.0f }
#endif
/** Age of a sample when the estimator uses it: 0 to 10 ms for the ExtTask, 0 to 4 ms for the flight loop, 1 ms on the bus */
#define APP_GPS_MAG_LATENCY_S      0.008f
#define APP_GPS_MAG_LATENCY_STD_S  0.0031f
/* ---------------- telemetry over Bluetooth (03 - Docs/firmware/ble.md) ----------------
 * Same frames as on the USB link, as a byte stream on a GATT notification. */
#define APP_BLE_STATE_DECIM    4u      /* STATE over BLE: 240/4 = 60 Hz (~5.4 kB/s in
                                          total with STATUS and INIT). Changeable at run
                                          time with the CMD characteristic.            */
#define APP_BLE_FLUSH_MS       10u     /* TX thread period: groups frames in one
                                          notification when the MTU allows it          */
#define APP_BLE_CONN_INT_MIN   12u     /**< x1.25 ms = 15 ms (iOS minimum)               */
#define APP_BLE_CONN_INT_MAX   24u     /**< x1.25 ms = 30 ms (iOS: max >= min + 15 ms)   */
#define APP_BLE_SUPERV_TIMEOUT 400u    /**< x10 ms   = 4 s                               */
/* ---------------- ACwing Pilot protocol v2 ---------------- */
/* ACwing Flow: PMW3901 counts -> body axes (frame C2: board t forward, s left).
 * To be confirmed on the first build (FLOW_TOF calibration, "match"). */
#define APP_FLOW_SIGN_X   (1.0f)
#define APP_FLOW_SIGN_Y   (1.0f)
/* PMW3901 minimum working distance (datasheet: 80 mm). Landed, the lens is
 * ~11 mm above the floor (frame C2): below this height the flow is not used
 * (no velocity, no POS_HOLD, no FLOW_LOST failsafe); usable again 20 mm above. */
#define APP_FLOW_MIN_H    0.08f

/* ---------------- RC receiver (RcTask, drivers/rc, control/rc_input) ---------------- */
#ifndef APP_RC_UART                          /* 1 from the Makefile of 04 - FC_H7_FW: UART4. 0: host tests without a port */
#define APP_RC_UART         0
#endif

#endif /* APP_CONFIG_H */
