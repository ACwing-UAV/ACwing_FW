/**
 * @file  app_task.h
 * @brief AppTask: ACwing Pilot protocol v2 (HANDOVER_FW.md) on the drone side.
 *
 * Owns, in one low-priority task (period 5 ms):
 *   - the command dispatcher (ACK cache, core commands forwarded to the flight
 *     core, parameters, calibrations, requests, name);
 *   - the flash store (parameters, name, calibrations + one backup per type);
 *   - the v2 telemetry scheduler: CAPS, FLIGHT, NAV, MOTORS, SYSTEM, CHECKS,
 *     CALIB, EVENT (x3 for ERROR and above), PARAM lists paced to the TX pool;
 *   - the pre-flight checks and the ground information for the flight core.
 *
 * Nothing in here is on the flight path: the flight core (ImuTask) keeps
 * flying and runs the failsafes if this task, the USB or the Bluetooth bridge stall.
 * Every frame goes to the high-priority BLE ring (tlm_ble_push_hi).
 */
#ifndef APP_TASK_H
#define APP_TASK_H

#include <stdint.h>
#include <stddef.h>
#include "calib_mgr.h"
#include "esc_tlm.h"
#include "proto_v2.h"

#define APP_FW_MAJOR  0u
#define APP_FW_MINOR  57u
#define APP_FW_PATCH  0u

/** Firmware update (app/fw_update.h of 04 - FC_H7_FW). link: 0 = BLE, 1 = USB. All in the AppTask */
typedef struct {
    /** FW_BEGIN, FW_APPLY, FW_ABORT. Returns the result of the ACK, *why its reason */
    uint8_t (*cmd)(uint8_t link, uint8_t op, const uint8_t *p, uint8_t len, uint32_t now_ms, uint8_t *why);
    /** the flash belongs to the update: no arming, no saving */
    uint8_t (*busy)(void);
    /** at every step: 1 = send *m on *link */
    uint8_t (*step)(uint32_t now_ms, uint8_t *link, pv2_fw_t *m);
    /** the state now, for that link */
    void    (*info)(uint8_t link, pv2_fw_t *m);
} app_fw_t;

typedef struct {
    char     hw_rev;              /**< CAPS hwRev: 'N' NUCLEO-H753ZI, 'A' ACwing FC rev A */
    uint8_t  n_motors;
    uint8_t  motor_outputs;      /**< outputs of the board: a layout with more motors is refused (0 = 4) */
    uint8_t  motors_built;
    uint32_t uid[3];              /**< MCU unique id -> serial "ACW-xxxxxxxx"         */
    /** INIT frame of the estimator (copy; 0 if not ready yet) */
    size_t (*get_init)(uint8_t *dst, size_t cap);
    uint8_t  batt_monitor;        /**< a BattTask runs: POWER, CHECKS item 1, BATTERY calibration */
    uint16_t board_sensors;       /**< CAPS bits of the board itself (CURRENT, FLASH_LOG)        */
    /** flash log used %, 0xFF = no log; may be NULL */
    uint8_t (*log_pct)(void);
    /** what the ESC of motor 1..n said last (0 = nothing recent), as in fc_config_t; NULL = no telemetry. CAPS says
     *  ESC_TLM from the first answer */
    uint8_t (*esc_tlm)(uint8_t motor, esc_tlm_t *t);
    /** memory health for SYSTEM: lowest free heap, smallest stack margin (bytes) and its task; NULL = n/a */
    void    (*mem_health)(uint16_t *heap_min_free, uint16_t *stack_min_free, char task[4]);
    /** MCUboot build: confirm the running image (bsp/boot_slot.c, ADR 0015); NULL = no bootloader, nothing to do */
    int     (*boot_confirm)(void);
    const app_fw_t *fw;           /**< NULL = this firmware cannot update itself: UNSUPPORTED */
    uint32_t restart;             /**< how the previous run ended (restart.h), 0 = well: EVENT 52 */
} app_task_cfg_t;

/** Before the scheduler starts: loads the flash image (parameters, name,
 * calibrations) and posts the saved calibrations to the ImuTask
 * (fsh_apply_post). Returns the calibration set in effect. */
const cal_set_t *app_task_boot(const float mag_hi_default[3]);

int  app_task_start(const app_task_cfg_t *cfg);   /**< app_init + the RTOS task; 0 = running, -1 = no memory */

/** protocol logic, also used by the host test */
void app_init(const app_task_cfg_t *cfg);
void app_step(uint32_t now_ms);

#endif /* APP_TASK_H */
