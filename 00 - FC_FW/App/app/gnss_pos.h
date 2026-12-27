/**
 * @file  gnss_pos.h
 * @brief From the solutions of the GNSS receiver to the position the flight core uses: horizontal estimator, check of the
 *        heading, and when the result may be used. Flight context.
 *
 * Usable = the estimator says so (pos_est.h), the heading came from a calibrated compass that measured at the arming,
 * and the motion does not contradict it (heading_watch.h). A heading found wrong stays wrong until the disarm.
 */
#ifndef GNSS_POS_H
#define GNSS_POS_H

#include <stdint.h>
#include "ext_sens.h"
#include "fc_core.h"
#include "heading_watch.h"
#include "pos_est.h"

typedef struct {
    pos_est_t       e;
    heading_watch_t w;
    uint32_t        count;        /**< of the last solution taken                             */
    uint32_t        flow_ms;
    uint8_t         heading_ok;   /**< kept from the arming to the disarm                     */
} gnss_pos_t;

void gp_init(gnss_pos_t *g);
/** the heading started again (another compass, a calibration) */
void gp_heading_restart(gnss_pos_t *g);
/** 240 Hz; a: world acceleration without gravity, m/s^2 */
void gp_predict(gnss_pos_t *g, const float a[2], float dt);
/** every service, after the other fields of *v are filled (yaw, flow); adds the ones of the GNSS */
void gp_service(gnss_pos_t *g, fc_vert_t *v, uint8_t armed, uint8_t heading_ok, uint32_t now_ms);

#endif /* GNSS_POS_H */
