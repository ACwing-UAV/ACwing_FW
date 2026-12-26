/**
 * @file  gnss_rx.c
 */
#include "gnss_rx.h"
#include "m10.h"
#include "teseo.h"
#include <string.h>

/* one of the two at a time; the count of the saves of the Teseo is kept when an M10 takes its place */
static m10_t            s_m10;
static teseo_t          s_teseo;
static volatile uint8_t s_kind;

void gnss_rx_reset(void)
{
    memset(&s_teseo, 0, sizeof s_teseo);
    s_kind = GNSS_RX_NONE;
}

int32_t gnss_rx_probe(const sensor_bus_t *m10, const sensor_bus_t *teseo, uint32_t now, uint8_t may_save)
{
    if (m10->read && m10_init(&s_m10, m10, now) == 0) { s_kind = GNSS_RX_M10; return 0; }
    if (teseo->recv && teseo_init(&s_teseo, teseo, now, may_save) == 0) { s_kind = GNSS_RX_TESEO; return 0; }
    return GNSS_RX_E_BUS;
}

int32_t gnss_rx_poll(uint32_t now, gnss_pvt_t *pvt)
{
    if (s_kind == GNSS_RX_TESEO) return teseo_poll(&s_teseo, now, pvt);
    if (s_kind != GNSS_RX_M10) return GNSS_RX_E_LOST;
    return m10_poll(&s_m10, now, pvt);
}

uint8_t gnss_rx_running(void)
{
    return (uint8_t)(s_kind == GNSS_RX_M10 ? s_m10.state == M10_RUN : s_kind == GNSS_RX_TESEO && s_teseo.state == TESEO_RUN);
}

uint8_t gnss_rx_kind(void) { return s_kind; }

uint8_t gnss_rx_configured(void)
{
    return (uint8_t)(s_kind == GNSS_RX_M10 ? s_m10.state == M10_RUN : s_kind == GNSS_RX_TESEO && s_teseo.configured);
}

_Static_assert(GNSS_RX_NEW == M10_NEW_PVT && GNSS_RX_NEW == TESEO_NEW_PVT && GNSS_RX_NOTHING == M10_NONE &&
               GNSS_RX_NOTHING == TESEO_NONE && GNSS_RX_E_BUS == M10_E_BUS && GNSS_RX_E_BUS == TESEO_E_BUS &&
               GNSS_RX_E_LOST == M10_E_CONFIG && GNSS_RX_E_LOST == TESEO_E_LOST, "gnss_rx_poll() hands on the results of the drivers");
