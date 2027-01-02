/**
 * @file  app_tx.c
 * @brief Frames to the links, ACK, events and their copies (see app_int.h).
 */
#include "app_int.h"
#include "ack_cache.h"
#include "app_link.h"
#include "calib_mgr.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "tlm_ble.h"
#include "usb_link.h"
#include <string.h>

#define REPEAT_N         3u       /* ERROR / CRITICAL events: 3 copies ...               */
#define REPEAT_MS        100u     /* ... 100 ms apart                                     */
#define EV_RATE_MS       30000u   /* MAG_INTERFERENCE / HIGH_VIBRATION                   */
#define VIB_WARN_MG      1500.0f

/* rate-limited events */
static uint32_t s_t_ev_mag, s_t_ev_vib;
static uint8_t  s_have_ev_mag, s_have_ev_vib;

/* to the links of app.dest */
void app_tx(const uint8_t *f, size_t len)
{
    if (!len) return;
    if (app.dest == DEST_ALL || app.dest == LINK_BLE) (void)tlm_ble_push_hi(f, (uint16_t)len);
    if ((app.dest == DEST_ALL || app.dest == LINK_USB) && app.usb_now) (void)usbl_put_frame(USBL_SRC_APP, f, (uint32_t)len);
}

/* the ACK cache keeps the two links apart: USB entries have bit 7 of op set
 * (every opcode is < 0x80) */
uint8_t app_ack_key(uint8_t link, uint8_t op) { return (uint8_t)(link == LINK_USB ? (op | 0x80u) : op); }

void app_ack_link(uint8_t link, uint8_t op, uint8_t seq, uint8_t res, uint8_t why)
{
    ackc_finish(app_ack_key(link, op), seq, res, why);
    const uint8_t d = app.dest;
    app.dest = link;                                     /* an ACK goes back where the command came from */
    app_tx(app.frame, pv2_ack(op, seq, res, why, app.frame, sizeof app.frame));
    app.dest = d;
}

void app_ack(uint8_t op, uint8_t seq, uint8_t res, uint8_t why) { app_ack_link(app.link, op, seq, res, why); }

static const char *ev_text(uint16_t code)
{
    switch (code) {
    case PV2_E_ARMED:              return "Armed";
    case PV2_E_DISARMED:           return "Disarmed";
    case PV2_E_TAKEOFF_STARTED:    return "Takeoff";
    case PV2_E_LANDED:             return "Landed";
    case PV2_E_MODE_CHANGED:       return "Mode changed";
    case PV2_E_RTH_STARTED:        return "Return to home";
    case PV2_E_HOME_SET:           return "Home set";
    case PV2_E_TAKEOFF_ABORTED:    return "Takeoff aborted: no lift-off";
    case PV2_E_RADIO_REFUSED:      return "Radio switch refused";
    case PV2_E_LAUNCH_READY:       return "Launch ready: toss it up";
    case PV2_E_LAUNCH_RELEASED:    return "Launched";
    case PV2_E_LAUNCH_ABORTED:     return "Launch cancelled";
    case PV2_E_FLIP_DONE:          return "Flip done";
    case PV2_E_FLIP_ABORTED:       return "Flip cut short";
    case PV2_E_STAND_ABORTED:      return "Stand test stopped";
    case PV2_E_STAND_NO_MODEL:     return "Stand test: no usable result";
    case PV2_E_FAILSAFE_APP_LINK:  return "App link lost: failsafe";
    case PV2_E_FAILSAFE_RADIO:     return "Radio lost: failsafe";
    case PV2_E_FAILSAFE_BATTERY:   return "Battery failsafe";
    case PV2_E_GEOFENCE_BREACH:    return "Geofence reached";
    case PV2_E_GPS_LOST:           return "GPS lost";
    case PV2_E_FLOW_LOST:          return "Optical flow lost";
    case PV2_E_BATTERY_LOW:        return "Battery low";
    case PV2_E_BATTERY_CRITICAL:   return "Battery critical";
    case PV2_E_BATTERY_EMERGENCY:  return "Battery emergency: landing";
    case PV2_E_BATTERY_MONITOR_LOST: return "Battery monitor stopped";
    case PV2_E_MAG_INTERFERENCE:   return "Magnetic interference";
    case PV2_E_HIGH_VIBRATION:     return "High vibration";
    case PV2_E_MOTOR_HOT:          return "ESC hot";
    case PV2_E_MOTOR_STOPPED:      return "Motor stopped";
    case PV2_E_RADIO_OVERRIDE:     return "Radio took control";
    case PV2_E_HOVER_THRUST:       return "Hover thrust abnormal";
    case PV2_E_IMU_SPARE:          return "Second IMU";
    case PV2_E_COMPASS:            return "Compass in use changed";
    case PV2_E_IMU_LOST:           return "IMU lost: restarting the sensor";
    case PV2_E_IMU_RECOVERED:      return "IMU back";
    case PV2_E_CRASH_STOP:         return "Crash or grab: motors stopped";
    case PV2_E_FC_RESTARTED:       return "Flight controller restarted after an error";
    case PV2_E_NO_STICKS:          return "No sticks from the app";
    case PV2_E_TOF_LOST:           return "Height sensor lost: landing";
    case PV2_E_BRIDGE_RESET:       return "Bluetooth module restarted";
    case PV2_E_CALIB_DONE:         return "Calibration saved";
    case PV2_E_CALIB_FAILED:       return "Calibration failed";
    case PV2_E_RTH_STOPPED:        return "Return not possible: landing here";
    case PV2_E_GUIDED_DONE:        return "Move done";
    case PV2_E_GUIDED_ENDED:       return "Guided mode ended";
    case PV2_E_PARAMS_SAVED:       return "Settings saved";
    case PV2_E_MOTOR_KILLED:       return "Motors killed";
    default:                       return "";
    }
}

/* the numbers of the tuning stand in the text: an app that does not know these events shows them anyway */
typedef struct { char s[PV2_EVENT_TEXT_MAX + 1u]; uint8_t n; } text_t;
static void put(text_t *t, const char *s) { while (*s && t->n < PV2_EVENT_TEXT_MAX) t->s[t->n++] = *s++; }
/* v / 10^dec */
static void put_num(text_t *t, uint32_t v, uint8_t dec)
{
    char b[13];
    uint8_t i = sizeof b - 1u;
    b[i] = '\0';
    for (uint8_t k = 0u; i && (v || k <= dec); ++k) {
        if (k && k == dec) b[--i] = '.';
        b[--i] = (char)('0' + v % 10u);
        v /= 10u;
    }
    put(t, &b[i]);
}
static const char *stand_text(uint16_t code, uint32_t arg, text_t *t)
{
    memset(t, 0, sizeof *t);
    if (code == PV2_E_STAND_GAIN) {
        put(t, (arg >> 24) ? "Pitch " : "Roll "); put_num(t, arg & 0xFFFFu, 0u);
        put(t, " rad/s2, fit error "); put_num(t, (arg >> 16) & 0xFFu, 1u); put(t, " %");
    } else {
        put(t, "Motor lag "); put_num(t, arg >> 16, 2u); put(t, " ms, delay "); put_num(t, arg & 0xFFFFu, 2u); put(t, " ms");
    }
    return t->s;
}

void app_send_event(uint8_t level, uint16_t code, int32_t arg, uint32_t now)
{
    text_t t;
    const char *const text = (code == PV2_E_STAND_GAIN || code == PV2_E_STAND_LAG) ? stand_text(code, (uint32_t)arg, &t) : ev_text(code);
    const size_t n = pv2_event(level, code, arg, text, app.frame, sizeof app.frame);
    app_tx(app.frame, n);
    if (level < PV2_EV_ERROR || !n) return;
    for (unsigned i = 0; i < sizeof app.rep / sizeof app.rep[0]; ++i) {
        if (app.rep[i].left) continue;
        memcpy(app.rep[i].f, app.frame, n);
        app.rep[i].len = (uint8_t)n;
        app.rep[i].left = REPEAT_N - 1u;
        app.rep[i].next = now + REPEAT_MS;
        return;
    }
}

void app_repeats(uint32_t now)
{
    for (unsigned i = 0; i < sizeof app.rep / sizeof app.rep[0]; ++i) {
        app_rep_t *r = &app.rep[i];
        if (!r->left || (int32_t)(now - r->next) < 0) continue;
        app_tx(r->f, r->len);
        r->left--;
        r->next = now + REPEAT_MS;
    }
}

void app_events(uint32_t now)
{
    fc_event_t e;
    while (fc_take_event(&e)) app_send_event(e.level, e.code, e.arg, now);

    const uint8_t failed = cal_take_failed();
    if (failed) app_send_event(PV2_EV_ERROR, PV2_E_CALIB_FAILED, failed, now);

    fsh_est_t s;
    memset(&s, 0, sizeof s);
    fsh_est_read(&s);
    if (s.running && (app.sensors & (PV2_S_MAG_FC | PV2_S_MAG_GPS)) && s.mag_interf_pct > 30.0f &&
        (!s_have_ev_mag || (now - s_t_ev_mag) > EV_RATE_MS)) {
        app_send_event(PV2_EV_WARN, PV2_E_MAG_INTERFERENCE, (int32_t)(s.mag_interf_pct + 0.5f), now);
        s_t_ev_mag = now; s_have_ev_mag = 1u;
    }
    if (app_armed() && s.vib_mg > VIB_WARN_MG && (!s_have_ev_vib || (now - s_t_ev_vib) > EV_RATE_MS)) {
        app_send_event(PV2_EV_WARN, PV2_E_HIGH_VIBRATION, (int32_t)s.vib_mg, now);
        s_t_ev_vib = now; s_have_ev_vib = 1u;
    }
}
