/**
 * @file  ext_sens.c
 * @brief ExtTask: VL53L1X, flow bridge, GNSS receiver and IIS2MDC on the Qwiic bus (see ext_sens.h).
 */
#include "ext_sens.h"
#include "flow_bridge.h"
#include "gnss_rx.h"
#include "iis2mdc.h"
#include "proto_v2.h"
#include "spsc.h"

#define EXT_TOF_BUDGET_MS 33u

SPSC_DEFINE(s_q, ext_sample_t, 16u);

static ext_buses_t       s_bus;
static vl53_t            s_tof;
static flow_t            s_flow;
static iis2mdc_t         s_mag;
static uint8_t           s_gnss_ok;
static uint32_t          s_tof_last, s_mag_last;   /* last sample, or the probe time */
static uint32_t          s_gnss_last;          /* last solution, or the probe time */
static uint32_t          s_next_probe, s_tof_err, s_flow_err, s_gnss_err, s_mag_err;
/* GNSS latest-value slot (seqlock, one writer: ExtTask) */
static volatile uint32_t s_gseq;
static ext_gnss_t        s_gfix;
static uint8_t           s_probed;
static volatile uint16_t s_sens;
static volatile uint32_t s_err;

/* The STM32WB55 has no image of the flow bridge inside, and its slots are almost full: there the loader is not even linked */
#ifdef STM32WB55xx
#define LOADS_FLOW 0
#else
#define LOADS_FLOW 1
#endif

void ext_init(const ext_buses_t *b)
{
    s_bus = *b;
    s_tof.ok = 0; s_flow.ok = 0; s_gnss_ok = 0; s_mag.ok = 0;
    s_tof_err = s_flow_err = s_gnss_err = s_mag_err = 0; s_err = 0;
    s_gseq = 0; s_gfix.count = 0;
    gnss_rx_reset();
    if (LOADS_FLOW) flow_load_init(&b->flow_rom, b->flow_img);
    s_probed = 0; s_sens = 0;
    spsc_reset(&s_q);
}

static void publish(void)
{
    s_sens = (uint16_t)((s_tof.ok ? PV2_S_TOF : 0u) | (s_flow.ok ? PV2_S_FLOW : 0u) |
                        (s_gnss_ok ? PV2_S_GNSS : 0u) | (s_mag.ok ? PV2_S_MAG_GPS : 0u));
}

/* a device is fitted when its bus has a read function (the host tests leave some out) */
static uint8_t fitted(const sensor_bus_t *b) { return (uint8_t)(b->read != 0); }

static uint8_t missing(void)
{
    return (uint8_t)(!s_tof.ok || !s_flow.ok || ((fitted(&s_bus.gnss) || s_bus.teseo.recv) && !s_gnss_ok) || (fitted(&s_bus.mag) && !s_mag.ok));
}

static void gnss_store(const gnss_pvt_t *p, uint32_t now)
{
    s_gseq++;
    SPSC_BARRIER();
    s_gfix.pvt = *p;
    s_gfix.t_ms = now;
    s_gfix.count++;
    SPSC_BARRIER();
    s_gseq++;
}

static uint32_t probe_ms(void) { return s_bus.find ? EXT_FIND_MS : EXT_PROBE_MS; }

/* a lost device: probe again, not at once */
static void lost(uint8_t *ok, uint32_t now) { *ok = 0; s_next_probe = now + probe_ms(); }

static void gnss_step(uint32_t now)
{
    gnss_pvt_t p;
    const int32_t r = gnss_rx_poll(now, &p);
    if (r == GNSS_RX_E_LOST) { lost(&s_gnss_ok, now); return; }
    if (r < 0) {
        s_err++;
        if (++s_gnss_err > EXT_ERR_LIMIT) lost(&s_gnss_ok, now);
        return;
    }
    s_gnss_err = 0;
    if (r == GNSS_RX_NEW) { s_gnss_last = now; gnss_store(&p, now); }
    else if (!gnss_rx_running()) s_gnss_last = now;             /* its configuration can take seconds */
    else if ((now - s_gnss_last) > EXT_GNSS_SILENT_MS) lost(&s_gnss_ok, now);
}

static void mag_step(uint32_t now)
{
    int16_t m[3];
    const int32_t r = iis2mdc_poll(&s_mag, m);
    if (r < 0) {
        s_err++;
        if (++s_mag_err > EXT_ERR_LIMIT) lost(&s_mag.ok, now);
        return;
    }
    s_mag_err = 0;
    if (r > 0) {
        const ext_sample_t s = { .kind = EXT_MAG, .mag = { m[0], m[1], m[2] }, .t_ms = now };
        (void)spsc_push(&s_q, &s);
        s_mag_last = now;
    } else if (now - s_mag_last > EXT_SILENT_MS) lost(&s_mag.ok, now);
}

static uint8_t still(void) { return (uint8_t)(s_bus.still && s_bus.still()); }

/* another version than the one in this firmware: to its bootloader, where the next probe finds it */
static void flow_check_version(uint32_t now)
{
    if (!LOADS_FLOW || !flow_load_wants(&s_flow) || !still()) return;
    flow_load_ask(&s_flow);
    lost(&s_flow.ok, now);
}

static void probe(uint32_t now)
{
    const uint16_t here = s_bus.find ? s_bus.find() : 0xFFFFu;
    if (!s_tof.ok && (here & PV2_S_TOF) && vl53_init(&s_tof, &s_bus.tof, EXT_TOF_BUDGET_MS) == 0) { s_tof_err = 0; s_tof_last = now; }
    if (!s_flow.ok && (here & PV2_S_FLOW) && flow_init(&s_flow, &s_bus.flow) == 0) s_flow_err = 0;
    if (LOADS_FLOW && !s_flow.ok && s_bus.find && (here & EXT_S_FLOW_ROM) && still()) (void)flow_load_start();
    /* a receiver that already gave a solution is not restarted for its configuration: the drone can be flying */
    if (!s_gnss_ok && (here & PV2_S_GNSS) && gnss_rx_probe(&s_bus.gnss, &s_bus.teseo, now, (uint8_t)(s_gfix.count == 0u)) == 0) {
        s_gnss_ok = 1; s_gnss_err = 0; s_gnss_last = now;
    }
    if (fitted(&s_bus.mag) && !s_mag.ok && (here & PV2_S_MAG_GPS) && iis2mdc_init(&s_mag, &s_bus.mag) == 0) { s_mag_err = 0; s_mag_last = now; }
}

void ext_step(uint32_t now)
{
    if (s_bus.service) s_bus.service();
    /* a search sets up the bus again: not while the bridge is being loaded. Armed, the loading waits */
    const uint8_t loading = (uint8_t)(LOADS_FLOW && flow_load_busy() && still());
    if (LOADS_FLOW && loading) flow_load_step(now);

    /* probe the missing devices at the first step and then regularly */
    if (!loading && (!s_probed || (int32_t)(now - s_next_probe) >= 0) && missing()) {
        s_probed = 1;
        s_next_probe = now + probe_ms();
        probe(now);
        publish();
    }

    if (s_tof.ok) {
        vl53_sample_t v;
        const int32_t r = vl53_poll(&s_tof, &v);
        if (r < 0) {
            s_err++;
            if (++s_tof_err > EXT_ERR_LIMIT) lost(&s_tof.ok, now);
        } else {
            s_tof_err = 0;
            if (r > 0) {
                const ext_sample_t s = { .kind = EXT_TOF, .status = v.status, .tof_mm = v.mm, .t_ms = now };
                (void)spsc_push(&s_q, &s);
                s_tof_last = now;
            } else if (now - s_tof_last > EXT_SILENT_MS) lost(&s_tof.ok, now);
        }
    }
    if (s_flow.ok) flow_check_version(now);
    if (s_flow.ok) {
        flow_frame_t f;
        const int32_t r = flow_read(&s_flow, &f);
        if (r < 0) {
            s_err++;
            if (++s_flow_err > EXT_ERR_LIMIT) lost(&s_flow.ok, now);
        } else {
            /* every frame goes up, also without new motion: the FC needs the
             * sensor status and SQUAL on the ground too (below the PMW3901
             * minimum height every sample is rejected by the bridge) */
            s_flow_err = 0;
            const ext_sample_t s = { .kind = EXT_FLOW, .status = f.status,
                                     .dx = r > 0 ? f.dx : 0, .dy = r > 0 ? f.dy : 0,
                                     .squal = f.squal, .dt_s = r > 0 ? f.dt_s : 0.0f, .t_ms = now };
            (void)spsc_push(&s_q, &s);
        }
    }
    if (s_gnss_ok) gnss_step(now);
    if (s_mag.ok)  mag_step(now);
    publish();
}

int      ext_take(ext_sample_t *s) { return spsc_pop(&s_q, s); }
uint16_t ext_sensors(void)         { return s_sens; }
uint32_t ext_errors(void)          { return s_err; }

int ext_gnss_read(ext_gnss_t *out)
{
    for (int tries = 0; tries < 8; ++tries) {
        const uint32_t s0 = s_gseq;
        if (s0 & 1u) continue;
        SPSC_BARRIER();
        const ext_gnss_t v = s_gfix;
        SPSC_BARRIER();
        if (s_gseq == s0) {
            if (!v.count) return 0;
            *out = v;
            return 1;
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ RTOS shell */
#ifndef HOST_TEST
#include "cmsis_os2.h"
#include "ext_i2c.h"

static void ExtTask(void *arg)
{
    (void)arg;
    osDelay(500);                                /* let the IMU start first */
    for (;;) {
        ext_step(osKernelGetTickCount());
        osDelay(EXT_PERIOD_MS);
    }
}

void *ext_sens_start(void)
{
    ext_buses_t b = { 0 };
    ext_i2c_buses(&b);
    ext_init(&b);
    static const osThreadAttr_t a = { .name = "ext", .priority = osPriorityBelowNormal,
                                      .stack_size = 1024 };   /* + the 64-byte DDC chunk and the solution */
    return osThreadNew(ExtTask, NULL, &a);
}
#endif
