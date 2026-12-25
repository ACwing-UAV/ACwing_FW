/**
 * @file  bridge.h
 * @brief The bridge: phone <-> serial link <-> flight MCU. Threads:
 *
 *   link    highest priority: next frame to the flight MCU, every ms, at the end of a frame and after an app write
 *   health  every 100 ms: asks the BLE thread and the radio core for an answer (blive_* of bridge_sup.h). No answer for
 *           0.3 s: no more STATUS, and the flight MCU resets this MCU
 *   the threads of the ST stack (app_entry.c, app_ble.c) and of the GATT service (ble_tlm_svc.c)
 */
#ifndef BRIDGE_H
#define BRIDGE_H

#include <stdint.h>

#define BR_FW_MAJOR 0u
#define BR_FW_MINOR 1u
#define BR_FW_PATCH 0u

/** Before the scheduler starts. reset_cause: RCC_CSR bits 24..31 */
void bridge_start(uint8_t reset_cause);

#endif /* BRIDGE_H */
