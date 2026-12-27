/**
 * @file  log_nav.h
 * @brief The record of the position (LR_NAV) for the flight log. ImuTask.
 */
#ifndef LOG_NAV_H
#define LOG_NAV_H

#include "gnss_pos.h"

/** nothing without an open log or before the first good solution */
void logf_nav(uint32_t t_ms, const gnss_pos_t *g, const fc_vert_t *v);

#endif /* LOG_NAV_H */
