/**
 * @file  teseo_pvt.h
 * @brief One solution from the sentences that a Teseo sends for it. No HAL, no RTOS: host-tested.
 *
 *   GGA        quality, position, satellites, height   needed
 *   RMC        valid, speed and course, date           needed
 *   PSTMPVRAW  velocity north, east, vertical          the only one with the vertical velocity, not in every firmware of the module
 *   GSA        2D or 3D, pDOP                          no time inside: the last one, not older than TESEO_KEEP solutions
 *   PSTMKFCOV  accuracy                                the same
 *
 * GGA, RMC and PSTMPVRAW belong together when they carry the same time. The solution is ready with the last of them, in any
 * order; PSTMPVRAW is waited for only if the solutions before had it. Without it the velocity comes from speed and course and
 * no_vel_d is set. Without GSA the fix counts as 2D: nothing uses it.
 *
 * ST does not say the sign of the vertical velocity: taken as positive up, as ArduPilot does. To be checked with the module.
 */
#ifndef TESEO_PVT_H
#define TESEO_PVT_H

#include "gnss_pvt.h"

#define TESEO_KEEP 3u

typedef struct {
    gnss_pvt_t v;                   /* being filled */
    int32_t    time_ms;             /* of the day, -1 = the module does not know it */
    uint8_t    have;                /* sentences of this solution */
    uint8_t    raw_age, gsa_age, cov_age;       /* solutions since the last one, 255 = never */
    uint8_t    gsa_fix;
    uint16_t   gsa_pdop;
    uint32_t   cov_h_mm, cov_v_mm, cov_s_mms;
    int32_t    raw_ned[3];
} teseo_pvt_t;

void teseo_pvt_reset(teseo_pvt_t *t);
/** One sentence with the right checksum, any; 1 = *out is a new solution */
int  teseo_pvt_sentence(teseo_pvt_t *t, const char *s, gnss_pvt_t *out);

#endif /* TESEO_PVT_H */
