/**
 * @file  flight_loop.h
 * @brief The flight loop, the same on every board: IMU samples -> estimator -> altitude filter -> flight core ->
 *        control -> motors, with the IMU stall watch and the watchdog hand-over.
 *
 * One call of floop_step() is one turn of the loop:
 *
 *   1. watchdog fed, unless the IMU has been lost for too long while disarmed (imu_watch.h)
 *   2. every service_ms: calibrations, ToF and flow, fc_service(), ctrl_service() (rate-loop watchdog), flight log,
 *      published estimate
 *   3. IMU stall watch: event, disarm, restart of the IMU
 *   4. wait for the IMU interrupt, FIFO level, burst read, decoding, calibration of the samples, sample period
 *   5. est_process(): for every gyro step ctrl_rate_step() (law, mixer, motors_set), for every accelerometer window
 *      the altitude prediction, the samples for a calibration in progress and ctrl_attitude_step()
 *
 * The board gives the functions of floop_board_t and the rates of floop_cfg_t. It keeps the start-up (clocks, buses,
 * imu_init), the tasks and the interrupts. No HAL, no RTOS; one instance, everything in one task, the only one that may feed the
 * watchdog. Tests: Tests/host/test_flight_loop.c.
 */
#ifndef FLIGHT_LOOP_H
#define FLIGHT_LOOP_H

#include <stdint.h>
#include "est_pipeline.h"
#include "imu_lsm6dsv16x.h"
#include "imu_spare.h"

/** Rate of the accelerometer windows (attitude loop, altitude prediction). The low-pass gains of the loop and the
 *  parameter refresh of ctrl_loop.c assume it: a board with another gyro step rate keeps it with est->steps_per_acc
 *  (960 / 4, 1920 / 8). */
#define FLOOP_ACC_HZ      240u
#define FLOOP_IMU_STALE_MS 50u    /**< no gyro for this long: estimate not usable */

typedef struct {
    uint32_t (*now_ms)(void);                 /**< clock of the flight core, ms                             */
    uint32_t (*cycles)(void);                 /**< free-running counter at floop_cfg_t.cycles_hz               */
    /** waits for the IMU interrupt, at most timeout_ms (0: poll). 1 = it came, 0 = time-out. *edge_cyc: counter at the
     *  last interrupt edge, also after a time-out */
    uint8_t  (*wait_samples)(uint32_t timeout_ms, uint32_t *edge_cyc);
    int32_t  (*fifo_read)(uint8_t *raw, uint16_t len);   /**< burst read from IMU_FIFO_REG; 0 = done        */
    /** the IMU stopped: recovers the bus and configures the IMU again (imu_init on floop_cfg_t.imu); IMU_OK = done. A delay
     *  inside it that can reach the watchdog period calls floop_wdg_feed() */
    int32_t  (*imu_restart)(void);
    uint32_t (*idle_cycles)(void);            /**< cycles spent in the idle task; NULL: cpu_pct covers this loop only */
    void     (*wdg_feed)(void);
    void     (*on_state)(const est_t *e);     /**< after every accelerometer window (telemetry); may be NULL */
    void     (*on_init)(const est_t *e);      /**< end of the static calibration (telemetry); may be NULL    */
    /** new samples of a compass and a barometer that are not in the FIFO of the IMU: at most cap events, returns how many.
     *  Called once after every FIFO read, must not wait; NULL: none */
    size_t   (*more_events)(imu_event_t *ev, size_t cap);
    /** every burst read from a FIFO as it came, imu 0 or 1, with the counter before the read. Must not wait; NULL: none */
    void     (*raw)(uint8_t imu, const uint8_t *fifo, uint16_t words, uint32_t cyc);
} floop_board_t;

/** a second IMU of the board (imu_spare.h). Its functions as in floop_board_t, on its own bus and interrupt */
typedef struct {
    imu_t       *imu;                         /**< initialised by the board, if it answered                      */
    const float *imu_map;                     /**< its axes -> body FLU                                           */
    uint8_t      up;                          /**< it answered at the start                                       */
    uint8_t  (*wait_samples)(uint32_t timeout_ms, uint32_t *edge_cyc);      /**< used only while it flies              */
    int32_t  (*fifo_read)(uint8_t *raw, uint16_t len);
    int32_t  (*imu_restart)(void);            /**< called only disarmed                                           */
} floop_spare_t;

typedef struct {
    imu_t              *imu;                  /**< initialised by the board                                  */
    const est_config_t *est;                  /**< copied; the compass calibration replaces its mag offsets. no_mag:
                                                   the board has no compass of its own (compass_sel.h)          */
    const float        *imu_map;              /**< 3x3 by rows, IMU axes -> body FLU (est->mag_map is the one of the compass).
                                                   Kept by reference; NULL: the IMU is mounted along the body axes */
    const floop_spare_t *spare;               /**< kept by reference; NULL: a board with one IMU                  */
    uint32_t            step_hz;              /**< gyro steps per s: propagation and rate loop               */
    uint32_t            watermark_words;      /**< FIFO words per interrupt, half gyro and half accelerometer */
    uint32_t            cycles_hz;            /**< rate of floop_board_t.cycles, at most 2^32 / 2 s             */
    uint32_t            service_ms;           /**< period of the flight core                                 */
    uint8_t             trace;                /**< est_t.trace_enable (REPLAY frames)                        */
} floop_cfg_t;

/** counters for STATUS and for the debugger (Live Expressions: s_diag) */
typedef struct {
    uint32_t bus_err;                         /**< failed FIFO level or burst reads                          */
    uint32_t fifo_ovr;                        /**< more words than the burst buffer                          */
    uint32_t drain_reads;                     /**< immediate re-reads (INT1 edge recovery)                   */
    uint32_t words_max;
    uint32_t proc_cyc_last, proc_cyc_max;     /**< cycles of est_process, control and motors included        */
    uint32_t n_gyro, n_acc, n_mag;           /**< samples; n_mag: of the compass that gives the heading */
    uint32_t n_spare, spare_err;              /**< second IMU: gyro samples, failed reads                         */
    float    odr_hz;                          /**< IMU sample rate measured against the MCU clock            */
} floop_diag_t;

/** the IMU answers: filters, estimator (with the saved calibrations already posted) and control ready */
void floop_init(const floop_board_t *board, const floop_cfg_t *cfg);
/** right before the first floop_step(), with the watchdog running: the time-outs count from here */
void floop_start(void);
void floop_step(void);                           /**< one turn of the loop; blocks in wait_samples              */

/** feeds the watchdog unless the loop has decided to let it expire */
void floop_wdg_feed(void);

const volatile floop_diag_t *floop_diag(void);      /**< any task                                                  */
const est_t *floop_est(void);                    /**< any task, single fields only                              */

/** bench (debugger, Live Expressions): 1 = switch the IMU off by register (accel and gyro ODR off), as a sensor that
 *  lost its configuration; the IMU watch must notice it and configure the sensor again (#106). Cleared when done. */
extern volatile uint8_t g_dbg_imu_off;

const isp_t *floop_spare(void);                  /**< any task, single fields only                              */

#endif /* FLIGHT_LOOP_H */
