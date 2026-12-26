/**
 * @file  gnss_rx.h
 * @brief The GNSS receiver that is on the bus: u-blox M10 (ACwing GPS rev A/B) or ST Teseo-LIV4F (rev C). ExtTask only; host-tested.
 */
#ifndef GNSS_RX_H
#define GNSS_RX_H

#include "gnss_pvt.h"
#include "sensor_bus.h"

enum { GNSS_RX_NONE = 0, GNSS_RX_M10, GNSS_RX_TESEO };
/** gnss_rx_poll() results */
#define GNSS_RX_NEW       1
#define GNSS_RX_NOTHING   0
#define GNSS_RX_E_BUS    (-1)
#define GNSS_RX_E_LOST   (-2)      /**< to be probed again */

void    gnss_rx_reset(void);
/** 0 = one of the two answered (a bus without functions is not fitted). may_save: see teseo_init() */
int32_t gnss_rx_probe(const sensor_bus_t *m10, const sensor_bus_t *teseo, uint32_t now_ms, uint8_t may_save);
int32_t gnss_rx_poll(uint32_t now_ms, gnss_pvt_t *pvt);
/** 1 = the configuration is over: solutions must come */
uint8_t gnss_rx_running(void);

/* any task, for the console */
uint8_t gnss_rx_kind(void);
uint8_t gnss_rx_configured(void);

#endif /* GNSS_RX_H */
