/**
 * @file  hover_timeout.c
 * @brief A failsafe hover is temporary (see hover_timeout.h).
 */
#include "hover_timeout.h"
#include "proto_v2.h"

uint8_t ht_over(uint32_t silence_ms, float limit_s) { return (uint8_t)!((float)silence_ms <= limit_s * 1000.0f); }

uint8_t ht_then(uint8_t action) { return (action == PV2_AUTO_RTH) ? PV2_AUTO_RTH : PV2_AUTO_LAND; }

uint8_t ht_keep(uint8_t running, uint8_t action) { return (running == PV2_AUTO_LAND || running == PV2_AUTO_RTH) ? running : action; }
