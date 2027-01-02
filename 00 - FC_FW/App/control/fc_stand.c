/**
 * @file  fc_stand.c
 * @brief Flight core: one axis on the tuning stand (ADR 0030). stand.c decides, tune_run.c measures, this connects them.
 *
 * For the other rules the drone is armed on the ground: DISARM works, the silence of the app disarms, no failsafe flies.
 */
#include "fc_int.h"
#include "ctl_io.h"
#include "tune_run.h"

#define STAND_TOP_K 0.5f                     /* never more than this part of the highest thrust, whatever the hover estimate says */

static void look(sd_in_t *in, uint8_t axis, uint8_t est_running)
{
    memset(in, 0, sizeof *in);
    float q[4];
    ctl_get_attitude(q);
    sd_angles(q, axis, &in->angle, &in->other);
    in->w = fc.v.w_b[axis];
    in->w_other = fc.v.w_b[1u - axis];
    in->est_ok = (uint8_t)(est_running && fc.have_v && !fc.v.gyro_sat);
    in->link_ok = (uint8_t)(fci_pilot_link_ok() && !fc.radio_ctrl);
    in->stick = fci_sticks_moved(fc.sd_thr);
    in->command = fc.sd_stop;
    in->batt_bad = fci_batt_unusable();
    in->usb = (uint8_t)(g_fc_cfg.usb_host && g_fc_cfg.usb_host());
    in->signal_over = (uint8_t)!tune_run_on();
}

/* what STAND needs besides arming; PV2_R_NONE = may start */
uint8_t fci_stand_refusal(uint8_t axis, uint8_t est_running)
{
    sd_in_t in;
    look(&in, axis, est_running);
    if (!in.est_ok || !tune_run_free()) return PV2_R_CHECKS_FAILING;
    if (!sd_level(&in)) return PV2_R_OUT_OF_RANGE;
    return sd_still(&in) ? PV2_R_NONE : PV2_R_NOT_STILL;
}

void fci_stand_start(uint8_t axis)
{
    sd_in_t in;
    fc.sd_axis = axis;
    fc.sd_stop = 0u;
    fc.sd_thr = fc.stick[0];
    look(&in, axis, 1u);
    sd_start(&fc.sd, &in);
    fc.autom = PV2_AUTO_STAND;
}

/* another command of the app: motors off at this step */
void fci_stand_stop(void) { fc.sd_stop = 1u; }

/* the result of the calculation, which the AppTask does after the motors have stopped */
static void tell(void)
{
    tune_news_t n;
    if (!tune_run_news(&n)) return;
    if (n.result != TUNE_OK) { fci_event(PV2_EV_WARN, PV2_E_STAND_NO_MODEL, ((int32_t)n.axis << 8) | (int32_t)n.result); return; }
    fci_event(PV2_EV_INFO, PV2_E_STAND_GAIN, ((int32_t)n.axis << 24) | ((int32_t)(n.err * 1000.0f + 0.5f) << 16) | (int32_t)fminf(n.model.gain + 0.5f, 65535.0f));
    fci_event(PV2_EV_INFO, PV2_E_STAND_LAG, ((int32_t)(n.model.lag * 1e5f + 0.5f) << 16) | (int32_t)(n.model.delay * 1e5f + 0.5f));
}

void fci_stand_service(uint8_t est_running, uint32_t dt_ms)
{
    tell();
    if (fc.autom != PV2_AUTO_STAND) {                    /* ended by DISARM, KILL or a failsafe */
        if (fc.sd.phase) { sd_cancel(&fc.sd); tune_run_stop(); }
        return;
    }
    sd_in_t in;
    uint8_t begin;
    look(&in, fc.sd_axis, est_running);
    const uint8_t phase = fc.sd.phase;
    const uint8_t now = sd_step(&fc.sd, &in, dt_ms, &begin);
    if (begin) (void)tune_run_start(fc.sd_axis, SD_AMP);
    if (now == SD_ABORT) fci_event(PV2_EV_WARN, PV2_E_STAND_ABORTED, ((int32_t)phase << 8) | fc.sd.reason);
    if (now != SD_ABORT && now != SD_DONE) return;
    sd_cancel(&fc.sd);
    tune_run_stop();
    fci_disarm(PV2_DISARM_STAND);
}

/* collective near the hover, the free axis level, the others without torque */
void fci_stand_ref(void)
{
    fc.ref_sp.roll = fc.ref_sp.pitch = fc.ref_sp.roll_rate = fc.ref_sp.pitch_rate = fc.ref_sp.yaw_rate = 0.0f;
    fc.ref.att = CTL_ATT_ANGLE;
    fc.ref.vert = CTL_V_COLLECTIVE;
    fc.ref.collective = sd_thrust(&fc.sd) * fminf(fc.hover, STAND_TOP_K * fci_thrust_top());
    fc.ref.only_axis = (uint8_t)(1u + fc.sd_axis);
}
