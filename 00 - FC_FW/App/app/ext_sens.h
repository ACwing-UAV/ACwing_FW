/**
 * @file  ext_sens.h
 * @brief Expansion sensors on the Qwiic bus. Own low-priority task (ExtTask).
 *        ACwing Flow rev A: VL53L1X ToF and the optical-flow bridge.
 *        ACwing GPS: its receiver, u-blox M10 (0x42) or Teseo-LIV4F (0x3A, rev C), and its IIS2MDC compass (0x1E).
 *
 * Logic (ext_init / ext_step) is portable and host-tested: the devices are
 * probed at boot and every 5 s while one is missing (the board can be plugged
 * in later), polled every 10 ms, declared lost after 50 consecutive bus
 * errors or without samples, and every new sample is handed to the flight-control context
 * through a lock-free SPSC queue (ext_take). The GNSS solution is a
 * latest-value slot instead (seqlock, ext_gnss_read): 5 Hz, only the newest
 * fix matters. A device whose bus has no read function is not fitted.
 * The firmware of the flow bridge is loaded from here too, one bus transaction for each cycle (flow_load.h). The
 * bus bindings are in bsp/ext_i2c.h, one for each board; the RTOS task shell is at the end of ext_sens.c.
 */
#ifndef EXT_SENS_H
#define EXT_SENS_H

#include <stdint.h>
#include "vl53l1x.h"
#include "flow_load.h"
#include "sensor_bus.h"
#include "gnss_pvt.h"

#define EXT_PERIOD_MS   10u
#define EXT_PROBE_MS    5000u
#define EXT_FIND_MS     1000u    /**< the same, on a board that has ext_buses_t.find */
#define EXT_ERR_LIMIT   50u      /**< consecutive errors: device lost, probe again */
#define EXT_SILENT_MS   500u     /**< ToF or compass that answers and does not measure (supply lost for a moment): lost, probe again */
#define EXT_GNSS_SILENT_MS 2000u /**< no solution for this long: GNSS lost, probe again */
#define EXT_S_FLOW_ROM  (1u << 15) /**< only in ext_buses_t.find */
enum { EXT_TOF = 1, EXT_FLOW = 2, EXT_MAG = 3 };

typedef struct {
    uint8_t  kind;            /**< EXT_TOF / EXT_FLOW */
    uint8_t  status;          /**< ToF range status (0 valid) / flow STATUS byte */
    uint16_t tof_mm;
    int16_t  dx, dy;          /**< flow counts (0 without new motion) */
    uint8_t  squal;
    float    dt_s;            /**< flow: time covered by dx/dy, 0 = status only */
    int16_t  mag[3];          /**< EXT_MAG: IIS2MDC raw, sensor axes, IIS2MDC_MG_PER_LSB */
    uint32_t t_ms;
} ext_sample_t;

typedef struct {
    vl53_bus_t   tof;
    sensor_bus_t flow;
    sensor_bus_t gnss;        /**< M10 DDC (8-bit registers)                        */
    sensor_bus_t teseo;       /**< Teseo-LIV4F of the GPS rev C: write and recv     */
    sensor_bus_t mag;         /**< IIS2MDC of the GPS board                         */
    sensor_bus_t flow_rom;    /**< the bridge in its ROM bootloader, 0x64: write and recv. Optional, with flow_img */
    const flow_image_t *flow_img;   /**< firmware of the bridge that goes with this one (flow_load.h)                 */
    uint8_t    (*still)(void);      /**< motors off and staying off: only then the bridge is loaded. NULL = never      */
    /** Optional: called before each probe; frees the bus and says which devices answer, PV2_S_TOF | FLOW | GNSS | MAG_GPS,
     *  EXT_S_FLOW_ROM. The others are not probed: a missing ToF costs 100 ms, in which the other devices are not read. */
    uint16_t   (*find)(void);
    void       (*service)(void);    /**< Optional: called at every step, for the supply of the ports                  */
} ext_buses_t;

/** latest GNSS solution */
typedef struct {
    gnss_pvt_t pvt;
    uint32_t  t_ms;           /**< ExtTask time of reception                        */
    uint32_t  count;          /**< solutions received since boot                    */
} ext_gnss_t;

/* ---- logic (ExtTask context; host-testable) ---- */
void     ext_init(const ext_buses_t *buses);
void     ext_step(uint32_t now_ms);       /**< one 10 ms cycle */

/* ---- RTOS shell (firmware only) ---- */
void    *ext_sens_start(void);            /**< creates the task (after imu_i2c_bus_init): its osThreadId_t, NULL = no memory */

/* ---- readers ---- */
int      ext_take(ext_sample_t *s);       /**< flight context: 1 if a sample was taken */
uint16_t ext_sensors(void);               /**< PV2_S_TOF | FLOW | GNSS | MAG_GPS currently detected */
/** any task: 1 with *g filled if a solution was ever received (check t_ms for its age) */
int      ext_gnss_read(ext_gnss_t *g);
uint32_t ext_errors(void);

#endif /* EXT_SENS_H */
