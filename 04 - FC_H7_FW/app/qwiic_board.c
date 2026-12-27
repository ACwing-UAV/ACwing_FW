/**
 * @file  qwiic_board.c
 */
#include "qwiic_board.h"
#include "battery.h"
#include "compass_sel.h"
#include "console.h"
#include "ext_i2c.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "flow_image.h"
#include "gnss_rx.h"
#include "i2c_bus.h"
#include "pins.h"
#include "proto_v2.h"
#include "qwiic.h"
#include "cmsis_os2.h"
#include <string.h>

/* ------------------------------------------------------------ hardware */
static i2c_bus_t bus_of(uint8_t port) { return port ? I2C_BUS_QWB : I2C_BUS_QWA; }

static int32_t rd(uint8_t p, uint8_t a, uint16_t reg, uint8_t size, uint8_t *d, uint16_t n)       { return i2c_bus_read(bus_of(p), a, reg, size, d, n); }
static int32_t wr(uint8_t p, uint8_t a, uint16_t reg, uint8_t size, const uint8_t *d, uint16_t n) { return i2c_bus_write(bus_of(p), a, reg, size, d, n); }
static int32_t ping(uint8_t p, uint8_t a) { return i2c_bus_ping(bus_of(p), a); }
static void    reset(uint8_t p)           { i2c_bus_reset(bus_of(p)); }
static void    delay_ms(uint32_t ms)      { (void)osDelay(ms); }

#if BOARD_QW_SWITCH
static void power(uint8_t p, uint8_t on)
{
    const pin_t flt = p ? PIN_QWB_FLT : PIN_QWA_FLT;
    pin_pull(flt, PIN_PULL_UP);             /* open drain of the regulator, no resistor on the board */
    pin_input(flt);
    pin_write(p ? PIN_QWB_EN : PIN_QWA_EN, on);
}
static uint8_t power_good(uint8_t p) { return pin_read(p ? PIN_QWB_FLT : PIN_QWA_FLT); }
#else
static void    power(uint8_t p, uint8_t on) { (void)p; (void)on; }
static uint8_t power_good(uint8_t p)        { (void)p; return 1u; }
#endif

/* 1S and 2S: the lower the voltage, the more current for the same load, through one contact of the ESC connector */
#if BOARD_QW_SWITCH
static uint8_t supply_short(void)
{
    batt_state_t b;
    memset(&b, 0, sizeof b);
    batt_read(&b);
    return (uint8_t)(b.present && b.cells && b.cells <= 2u && b.level != PV2_BATT_OK);
}
#else
#define supply_short NULL
#endif

static uint8_t motors_still(void)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    return (uint8_t)(!f.armed && !f.test_motor);
}

void ext_i2c_buses(ext_buses_t *b)
{
    static const qw_hw_t hw = { rd, wr, ping, reset, power, power_good, delay_ms, supply_short };
    qw_init(&hw, b);
    b->flow_img = flow_image();
    b->still = motors_still;
}

/* ------------------------------------------------------------ console */
static void report_device(const char *name, uint16_t bit, uint8_t port)
{
    console_str(name);
    if (port == QW_NO_PORT) { console_str(" -"); return; }
    console_str(port ? " B" : " A");
    console_str(ext_sensors() & bit ? " ok" : " LOST");
}

static void report_off(const char *text, uint8_t on, uint8_t saving)
{
    if (on) return;
    console_str(text);
    if (saving) console_str(" (battery low)");
}

static void report_flow_load(void)
{
    static const char *const k[] = { "", " ASKED TO UPDATE", " UPDATING", " updated", " UPDATE FAILED" };
    console_str(k[flow_load_state()]);
    if (flow_load_busy()) console_kv("percent", flow_load_percent());
}

static void report_gnss(void)
{
    ext_gnss_t g;
    if (gnss_rx_kind() != GNSS_RX_NONE && !gnss_rx_configured()) console_str(" NOT CONFIGURED");
    if (!ext_gnss_read(&g)) return;
    console_kv("fix", g.pvt.fix_type);
    console_kv("sats", g.pvt.num_sv);
}

/* which compass gives the heading, and what the other one says (ADR 0019) */
static void report_heading(const fsh_est_t *e)
{
    console_str("; heading ");
    console_str(e->mag_src == CSEL_GPS ? "gps" : e->mag_src == CSEL_FC ? "fc" : "none");
    if (e->mag_lost) console_str(" LOST");
    if (!e->mag_compared) return;
    console_kd("mag_diff", e->mag_diff_deg);
    if (e->mag_differ) console_str(" DIFFER");
}

void qwiic_report(void)
{
    static fsh_est_t e;                          /* a race keeps the previous one */
    qw_info_t i;
    qw_info(&i);
    fsh_est_read(&e);
    console_str("qwiic");
    report_off(" A OFF", i.on[0], i.saving[0]);
    report_off(" B OFF", i.on[1], i.saving[1]);
    report_device(" tof", PV2_S_TOF, i.port[QW_TOF]);
    report_device("; flow", PV2_S_FLOW, i.port[QW_FLOW]);
    report_flow_load();
    report_device("; compass", PV2_S_MAG_GPS, i.port[QW_MAG]);
    report_device(gnss_rx_kind() == GNSS_RX_TESEO ? "; gnss teseo" : "; gnss", PV2_S_GNSS,
                  i.port[gnss_rx_kind() == GNSS_RX_TESEO ? QW_TESEO : QW_GNSS]);
    if (ext_sensors() & PV2_S_TOF) console_kv("tof_mm", e.tof_mm);
    if (ext_sensors() & PV2_S_FLOW) console_kv("flow_q", e.flow_q);
    report_gnss();
    report_heading(&e);
    console_kv("err", ext_errors());
    console_kv("off_a", i.faults[0]);
    console_kv("off_b", i.faults[1]);
    console_str("\r\n");
}
