/**
 * @file  rc_gone.h
 * @brief The sticks of the app stop while its HEARTBEAT goes on (cockpit closed, page blocked): nobody flies.
 *
 *   no RC for RCG_HOLD_MS after it went stale -> RCG_HOLD: hover
 *   still none after fsHoverTime              -> RCG_LAND
 *   RC back during that hover                 -> RCG_BACK: the pilot flies again
 *
 * The app-link failsafe does not see this: the link works. It counts only while no automatic action runs, so a HOLD
 * ordered by the pilot has no limit, as before. Pure logic. No HAL, no RTOS.
 */
#ifndef RC_GONE_H
#define RC_GONE_H

#include <stdint.h>

#define RCG_HOLD_MS 250u      /* 0.5 s after the last RC: in ACRO / ANGLE the last collective goes on until then */

enum { RCG_NONE = 0, RCG_HOLD, RCG_LAND, RCG_BACK };

typedef struct { uint32_t ms; uint8_t holding; } rcg_t;

typedef struct {
    uint8_t  watched;         /**< armed, in the air, app in control                                     */
    uint8_t  link;            /**< the app is not silent: otherwise its own failsafe acts, this one waits */
    uint8_t  stale;           /**< no recent RC                                                          */
    uint8_t  autom;           /**< PV2_AUTO_* that runs                                                  */
    uint32_t dt_ms;
    float    hover_s;         /**< fsHoverTime                                                           */
} rcg_in_t;

void    rcg_reset(rcg_t *g);
uint8_t rcg_step(rcg_t *g, const rcg_in_t *in);

#endif /* RC_GONE_H */
