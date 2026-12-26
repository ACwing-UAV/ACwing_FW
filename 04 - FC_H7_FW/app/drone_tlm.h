/**
 * @file  drone_tlm.h
 * @brief STATE, STATUS and INIT frames for the phone, straight into the low-priority queue of tlm_ble.h, and for the PC
 *        when a program has the USB port open (usb_link.h, USBL_SRC_TLM).
 *
 * All calls from the task of the flight loop: those queues have one producer. No RTOS, no HAL.
 */
#ifndef DRONE_TLM_H
#define DRONE_TLM_H

#include <stddef.h>
#include <stdint.h>
#include "est_pipeline.h"

/** on_state, on_init of floop_board_t */
void   drone_tlm_state(const est_t *e);
void   drone_tlm_init_frame(const est_t *e);
/** every turn: STATUS at 10 Hz, INIT when it is asked and once per second. imu: IMU state for STATUS (0 = working) */
void   drone_tlm_step(uint32_t now_ms, int8_t imu, uint32_t irq_count);
/** get_init of app_task_cfg_t (AppTask) */
size_t drone_tlm_get_init(uint8_t *dst, size_t cap);

#endif /* DRONE_TLM_H */
