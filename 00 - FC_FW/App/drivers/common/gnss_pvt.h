/**
 * @file  gnss_pvt.h
 * @brief A GNSS solution, whatever the receiver: position, velocity, time. Units of the u-blox NAV-PVT message.
 */
#ifndef GNSS_PVT_H
#define GNSS_PVT_H

#include <stdint.h>

enum { GNSS_FIX_NONE = 0, GNSS_FIX_DR = 1, GNSS_FIX_2D = 2, GNSS_FIX_3D = 3, GNSS_FIX_GNSS_DR = 4, GNSS_FIX_TIME = 5 };

#define GNSS_ACC_UNKNOWN 0xFFFFFFFFu

typedef struct {
    uint32_t itow_ms;             /**< time of the solution: of the GPS week (u-blox) or of the UTC day (Teseo)  */
    uint16_t year;
    uint8_t  month, day, hour, min, sec;
    uint8_t  valid;               /**< bit0 date, bit1 time, bit2 fully resolved                 */
    uint8_t  fix_type;            /**< GNSS_FIX_*                                                */
    uint8_t  flags;               /**< bit0 fix OK                                               */
    uint8_t  num_sv;
    int32_t  lon_e7, lat_e7;
    int32_t  h_ellips_mm, h_msl_mm;
    uint32_t h_acc_mm, v_acc_mm;  /**< 1 sigma, GNSS_ACC_UNKNOWN                                 */
    int32_t  vel_ned_mms[3];
    int32_t  gspeed_mms;
    int32_t  head_mot_e5;         /**< heading of motion, 1e-5 deg                               */
    uint32_t s_acc_mms;           /**< GNSS_ACC_UNKNOWN                                          */
    uint16_t pdop_x100;
    uint8_t  invalid_llh;         /**< 1 = lat / lon / height not valid                          */
    uint8_t  no_vel_d;            /**< 1 = the receiver gives no vertical velocity: vel_ned_mms[2] is 0 */
} gnss_pvt_t;

/** it can be used for navigation: 3D (or GNSS + DR) fix, fix OK, position valid */
static inline uint8_t gnss_pvt_usable(const gnss_pvt_t *v)
{
    return (uint8_t)((v->fix_type == GNSS_FIX_3D || v->fix_type == GNSS_FIX_GNSS_DR) && (v->flags & 0x01u) && !v->invalid_llh);
}

#endif /* GNSS_PVT_H */
