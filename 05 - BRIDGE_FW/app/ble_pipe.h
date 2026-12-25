/**
 * @file  ble_pipe.h
 * @brief The bridge behind the GATT service of the flight firmware.
 *
 * App/bsp/ble_tlm_svc.c is compiled unchanged. In the flight firmware it calls tlm_ble.c (telemetry queues) and app_link.c
 * (commands). Here ble_pipe.c gives it the same functions, joined to the serial link: a CMD write goes to bwb_on_write(),
 * a notification comes from bwb_data_peek(). So the phone sees the same service, and there is one copy of it.
 *
 * No HAL, no RTOS.
 */
#ifndef BLE_PIPE_H
#define BLE_PIPE_H

#include "bridge_wb.h"

/** written: called after every write of the app, to wake the sender */
void ble_pipe_init(bwb_t *b, void (*written)(void));
/** BLE thread, before each event is handled: when it arrived (evt_time.h) */
void ble_pipe_arrival(uint32_t t_ms);
/** state of the connection for STATUS; the other fields of *s are not touched */
void ble_pipe_status(bl_status_t *s);

#endif /* BLE_PIPE_H */
