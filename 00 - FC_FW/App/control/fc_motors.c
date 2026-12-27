/**
 * @file  fc_motors.c
 * @brief Flight core: what the telemetry of the ESCs says about each motor (spin_watch.h), told to the app. No reaction.
 */
#include "control_hooks.h"
#include "fc_int.h"

static void read_motors(spw_in_t *in)
{
    in->n = g_fc_cfg.n_motors;
    in->on = in->known = 0u;
    for (uint8_t i = 0; i < in->n; ++i) {
        if (ctrl_motor_pct(i)) in->on |= (uint8_t)(1u << i);
        if (g_fc_cfg.esc_tlm((uint8_t)(i + 1u), &in->v[i])) in->known |= (uint8_t)(1u << i);
    }
}

void fci_motor_watch(uint32_t dt)
{
    if (!g_fc_cfg.esc_tlm) return;
    if (!fc.armed) { spw_reset(&fc.spw); return; }
    spw_in_t in;
    read_motors(&in);
    const spw_news_t r = spw_step(&fc.spw, &in, dt);
    for (uint8_t i = 0; i < in.n; ++i) {
        if (r.stopped & (1u << i)) fci_event(PV2_EV_CRITICAL, PV2_E_MOTOR_STOPPED, i + 1);
        if (r.hot & (1u << i))     fci_event(PV2_EV_WARN, PV2_E_MOTOR_HOT, i + 1);
    }
}
