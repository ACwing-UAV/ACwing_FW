/**
 * @file  indoor_rules.c
 * @brief What is refused indoors (see indoor_rules.h).
 */
#include "indoor_rules.h"
#include "proto_v2.h"

uint8_t indr_active(float area, uint16_t sensors)
{
    if (area > (float)INDR_AREA_OUTDOOR - 0.5f) return 0u;
    if (area > (float)INDR_AREA_INDOOR - 0.5f)  return 1u;
    return (uint8_t)((sensors & PV2_S_GNSS) == 0u);
}

uint8_t indr_mode_refusal(uint8_t indoor, uint8_t mode)
{
    return (uint8_t)((indoor && mode == PV2_MODE_ACRO) ? PV2_R_INDOOR : PV2_R_NONE);
}

uint8_t indr_stunt_refusal(uint8_t indoor)
{
    return (uint8_t)(indoor ? PV2_R_INDOOR : PV2_R_NONE);
}

uint8_t indr_arm_refusal(uint8_t indoor, uint8_t mode, uint8_t tof_ok)
{
    if (indoor && !tof_ok) return PV2_R_NO_TOF;
    return indr_mode_refusal(indoor, mode);
}

float indr_limit(uint8_t indoor, float param, float room)
{
    return (indoor && param > room) ? room : param;
}
