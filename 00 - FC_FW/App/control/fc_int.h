/**
 * @file  fc_int.h
 * @brief Inside of the flight core: its state and the functions its files share. Only for fc_*.c.
 *
 *   fc_core.c       queues, one step (fc_service), snapshot for the other tasks
 *   fc_cmd.c        commands of the app and of the radio switches, KILL
 *   fc_arm.c        conditions to arm, arming, disarming, motor test
 *   fc_sticks.c     who flies and with which sticks, HOLD cancelled by them
 *   fc_failsafe.c   app link, sticks, radio, battery, ToF, flow, ESC
 *   fc_gnss.c       home, position of the GNSS lost
 *   fc_home.c       return to home, largest distance from it
 *   fc_air.c        lift-off, touchdown, aborted take-off, when the hover thrust can be learned
 *   fc_ref.c        geofence and reference of the control law
 *   fc_manoeuvre.c  hand launch, flip, crash detection
 *   fc_guided.c     guided mode: moves and turns asked by a program
 *   fc_tones.c      tones of the motors on the ground, FIND
 *   fc_stand.c      one axis on the tuning stand
 *
 * One state for all of them, `fc`, written only in the context of the flight core (ImuTask). The members of the first
 * group are written by other tasks.
 */
#ifndef FC_INT_H
#define FC_INT_H

#include "fc_core.h"
#include "clampf.h"
#include "app_link.h"
#include "params.h"
#include "proto_v2.h"
#include "ctl_io.h"
#include "hover_track.h"
#include "input_arb.h"
#include "rc_input.h"
#include "radio_fs.h"
#include "launch.h"
#include "flight_rec.h"
#include "flip.h"
#include "stand.h"
#include "guided.h"
#include "indoor_rules.h"
#include "land_lock.h"
#include "rc_gone.h"
#include "tof_watch.h"
#include "esc_watch.h"
#include "spin_watch.h"
#include "motor_fault.h"
#include "hover_timeout.h"
#include "rth.h"
#include "dist_fence.h"
#include "crash_detect.h"
#include "floor_near.h"
#include "motor_tones.h"
#include <string.h>
#include <math.h>

#define DEG2RAD 0.017453292519943295f

/* ---- set by other tasks: one writer each, read here ---- */
typedef struct {
    volatile uint16_t sensors;
    volatile uint8_t  checks_ready, batt_fail, calibrating;     /* ground information from the AppTask */
    volatile uint8_t  fw_busy;                                  /* a firmware update runs */
    volatile uint8_t  flash_busy;                               /* a flash write runs: no arming */
    volatile uint32_t batt_hb_ms;                               /* heartbeat of the BattTask */
    volatile uint8_t  batt_hb_set;
    volatile uint16_t br_total;                                 /* resets of the Bluetooth bridge */
    volatile uint32_t app_ms;                                   /* last step of the AppTask */
    volatile uint8_t  app_ever;

    /* flight */
    uint8_t  armed, mode, autom, in_air;
    uint8_t  failsafe;                      /* PV2_FS_* */
    uint8_t  area_indoor;                   /* indoor rules, as they were at the arming */
    uint8_t  took_off, landed;
    uint32_t now, last_ms, arm_ms, landed_ms, lift_ms, flight_ms;
    uint8_t  have_last;
    fr_t     rec;                           /* link and landing record of this flight (flight_rec.c) */

    /* sticks and radio (fc_sticks.c) */
    ia_sticks_t app;                        /* last app RC */
    ia_sticks_t rc;                         /* sticks of the source in control (input_arb.c) */
    rc_state_t  radio;                      /* last receiver state (switches) */
    uint8_t     radio_ctrl, radio_took;     /* the RC radio has control; it took it on this step */
    uint8_t     radio_kill;                 /* its KILL switch is on: no arming, no motor test */
    uint32_t    radio_sil;                  /* since the last valid radio frame */
    uint8_t     exec_radio;                 /* the command being executed comes from the radio switches */
    float       stick[4];                   /* throttle, yaw, pitch, roll: -1 .. 1 */
    float       last_thr;
    uint8_t     rc_stale;
    uint8_t     hold_prev;                  /* HOLD active at the previous step (stick-cancel reference) */
    float       hold_thr;                   /* throttle stick when HOLD began */
    uint8_t     sticks_wait;                /* they cancel nothing until they have been at the centre */

    /* failsafes (fc_failsafe.c) */
    uint32_t silence;                       /* of the app link, or of the AppTask */
    uint8_t  fs_long, fs_short_hold;
    uint8_t  rfs_hold;                      /* the radio failsafe chose HOLD */
    uint32_t flow_bad_ms;
    uint8_t  gps_used;                      /* flying with the position of the GNSS at the previous step */
    uint8_t  home_set;
    float    home[2];                       /* m from the origin of fc.v.pos */
    uint8_t  rth_on;                        /* the return runs */
    uint8_t  pos_bad;                       /* the drone went the wrong way with it: not used until the disarm */
    rth_t    rth;
    df_t     fence;
    ll_t     ll;                            /* indoors: a landing that is not given back (land_lock.c) */
    rcg_t    rcg;
    tofw_t   tofw;
    ew_t     ew;                            /* one ESC of two stopped (esc_watch.c) */
    spw_t    spw;                           /* a motor that does not turn, a hot ESC (spin_watch.c) */
    mft_t    mft;                           /* the torque says that it is gone (motor_fault.c) */
    uint8_t  suspect;                       /* motors that the telemetry suspects now */
    uint8_t  motor_out;                     /* flying without a motor (fc_motors.c) */
    uint32_t out_spin_ms;                   /* turning faster than FC_OUT_SPIN for so long */
    float    out_yaw;                       /* heading when it was lost: the sticks keep it if the drone turns */
    uint32_t esc_ms;                        /* time of the last sample of the currents */
    uint8_t  esc_lost;                      /* landing on the other one: nothing but KILL and DISARM changes it */
    uint8_t  batt_level, batt_present, batt_lock, batt_stale, batt_have_hb;

    /* vertical estimate, take-off and touchdown (fc_air.c) */
    fc_vert_t v;
    uint8_t   have_v;
    float     h_ref;                        /* take-off point (FLIGHT.altRel = 0) */
    float     h_ground;                     /* ground level for lift-off detection */
    float     to_target;                    /* TAKEOFF target height (h frame) */
    uint32_t  to_t0;
    uint8_t   to_lifted;
    float     to_tilt[2];                   /* roll, pitch of the frame on the ground at TAKEOFF, rad */
    uint8_t   dbg_forced;                   /* in the air because the debugger says so (g_fc_dbg_in_air) */
    uint32_t  touch_ms;
    uint32_t  floor_ms;                     /* ToF "on the floor" with little thrust, descent commanded */
    uint32_t  desc_ms, sink_ms;             /* no ToF: descent commanded for, sinking for (#98) */
    uint8_t   land_idle;                    /* touched down: idle until disarm or stick at the bottom */
    uint8_t   air_thr;                      /* in air detected from the collective */
    uint32_t  air_thr_ms;                   /* collective above the lift-off level for this long */
    float     hover;                        /* hover thrust in use (hover_track.c) */

    /* reference of the control law (fc_ref.c) */
    float         h_sp;                     /* height held */
    uint8_t       prev_alt_ok, prev_autom;  /* of the previous step */
    uint8_t       geofence, geofence_ev;
    uint8_t       land_ol;                  /* open-loop LAND running (no altitude estimate) */
    uint32_t      land_ol_t0;
    float         land_ol_from;             /* collective when it started */
    ctl_ref_t     ref;                      /* for the law (ctl_api.h) */
    fc_setpoint_t ref_sp;                   /* its manager part, before the law */
    fc_setpoint_t sp;                       /* the same, with what the law did */
    uint8_t       ctl_sat;                  /* the law's collective at a limit */

    /* hand launch, flip, crash detection (fc_manoeuvre.c) */
    ln_t     ln;
    ln_out_t lno;
    fl_t     fl;
    fl_out_t flo;
    uint8_t  fl_mode;                       /* mode before the flip, restored after it */
    float    fl_h0, fl_hmin;
    sd_t     sd;                            /* one axis on the tuning stand (fc_stand.c) */
    uint8_t  sd_axis, sd_stop;              /* 0 roll, 1 pitch; the app asked for something else */
    float    sd_thr;                        /* throttle stick when it began */
    gd_t     gd;                            /* guided mode (fc_guided.c) */
    uint8_t  gd_on, gd_id, gd_last;         /* the order that runs, 0 = none; the last one accepted */
    float    gd_radius, gd_thr;             /* m; throttle stick when it began */
    float    gd_up, gd_vz;                  /* m/s, vertical speed asked by the program; the same within the limits */
    cd_t     cd;
    fn_t     fn;                            /* how close the floor is, for the crash detection */

    /* commands (fc_cmd.c) */
    uint8_t  kill_wait;                     /* KILL latched by the receive interrupt: its copy is still in the queue */
    uint8_t  kill_ever;
    uint32_t kill_ms;
    uint16_t br_seen, br_arm;
    uint8_t  test_motor, test_pct;
    uint32_t test_until;

    /* tones on the ground (fc_tones.c) */
    mtn_t    tones;
    uint8_t  find, refused;                 /* the app looks for the drone; ARM refused at this step */
    uint8_t  tone_mute;                     /* after a KILL, until the next ARM or FIND */
    uint8_t  lost;                          /* the last flight ended without a link */
    uint8_t  bad_motors;                    /* stopped since the last ARM, bit i = motor i + 1 */
    uint32_t find_until, end_ms;
} fc_ctx_t;

extern fc_ctx_t     fc;
extern fc_config_t  g_fc_cfg;

/* ---- fc_core.c ---- */
void     fci_event(uint8_t level, uint16_t code, int32_t arg);
void     fci_result(const fc_cmd_t *c, uint8_t res, uint8_t why);   /**< a command of the radio has no ACK */
int      fci_next_cmd(fc_cmd_t *c);
int      fci_next_batt(fc_batt_sig_t *b);
uint32_t fci_app_task_silence(uint32_t now);

/* ---- fc_cmd.c ---- */
void     fci_kill_latch(uint32_t now);
void     fci_commands(uint32_t now, uint8_t est_running);
void     fci_radio_switches(uint32_t now, uint8_t est_running);

/* ---- fc_arm.c ---- */
uint8_t  fci_area_indoor(void);
uint8_t  fci_tof_ok(void);
float    fci_thrust_top(void);
uint8_t  fci_batt_unusable(void);
uint8_t  fci_arm_refusal(uint32_t now, uint8_t est_running);
void     fci_arm_now(uint32_t now);
void     fci_ground_here(void);          /* the ground, for the geofence and the lift-off, is the present height */
void     fci_disarm(uint8_t cause);
void     fci_auto_disarm(uint32_t now);
void     fci_test_stop(void);
void     fci_test_end(uint32_t now);

/* ---- fc_sticks.c ---- */
void     fci_update_sticks(uint32_t now);
void     fci_stick_cancel(void);
uint8_t  fci_sticks_moved(float thr0);    /**< one is out of the centre, or the throttle away from thr0 */

/* ---- fc_failsafe.c ---- */
uint8_t  fci_pilot_link_ok(void);
void     fci_app_link_failsafe(uint32_t now);
void     fci_no_sticks_failsafe(uint32_t dt);
void     fci_tof_failsafe(uint32_t dt);
void     fci_radio_failsafe(void);
void     fci_flow_failsafe(uint32_t dt);
void     fci_battery(uint32_t now);
void     fci_esc_failsafe(uint8_t est_running, uint32_t dt);

/* ---- fc_gnss.c ---- */
void     fci_home_service(void);
uint8_t  fci_home_vector(float d[2]);    /**< m to home, true north and west; 0 = unknown */
void     fci_gps_failsafe(void);

/* ---- fc_home.c ---- */
void     fci_rth_service(uint32_t dt_ms);
uint16_t fci_rth_eta(void);              /**< s, 0xFFFF = no return now */
void     fci_rth_velocity(float vel[2]); /**< m/s, heading frame */
void     fci_fence_service(void);
void     fci_fence_cut(float vel[2]);    /**< the velocity that the pilot asks for, heading frame */

/* ---- fc_motors.c ---- */
void     fci_motor_watch(uint8_t est_running, uint32_t dt);
void     fci_sticks_frame(float *fwd, float *right);     /**< sticks -> body, when the drone turns by itself */

/* ---- fc_tones.c ---- */
void     fci_tones(uint32_t now);
void     fci_tones_flight_end(uint8_t cause);    /**< before the failsafes and the in-air state are cleared */
void     fci_tones_refused(void);                /**< ARM or LAUNCH refused */
void     fci_tones_stop(void);                   /**< the end of FIND */
void     fci_tones_kill(void);
uint8_t  fci_find_refusal(void);
void     fci_find(uint8_t seconds, uint32_t now);

/* ---- fc_air.c ---- */
void     fci_lift_off(void);
void     fci_air_ground(uint32_t now, uint32_t dt);
void     fci_hover_update(uint32_t now);

/* ---- fc_ref.c ---- */
float    fci_ceiling_h(void);
float    fci_speed_max(void);            /**< m/s, horizontal */
void     fci_setpoints(uint32_t now);
void     fci_horizontal_ref(void);
void     fci_control_step(uint32_t dt_ms);

/* ---- fc_manoeuvre.c ---- */
uint8_t  fci_launch_refusal(void);
uint8_t  fci_flip_refusal(void);
void     fci_flip_start(uint8_t axis);
void     fci_launch_start(uint8_t drop);
void     fci_launch_service(uint8_t est_running, uint32_t dt_ms);
void     fci_torque_commanded(float t[2]);   /**< roll, pitch, last rate step */
void     fci_flip_service(uint8_t est_running, uint32_t dt_ms);
void     fci_crash_service(uint8_t est_running, uint32_t dt_ms);

/* ---- fc_stand.c ---- */
uint8_t  fci_stand_refusal(uint8_t axis, uint8_t est_running);
void     fci_stand_start(uint8_t axis);
void     fci_stand_stop(void);
void     fci_stand_service(uint8_t est_running, uint32_t dt_ms);
void     fci_stand_ref(void);

/* ---- fc_guided.c ---- */
typedef struct { float fwd, left, up, turn, v; } gd_order_t;     /**< m, deg (+ left), m/s */
uint8_t  fci_guided_refusal(void);
uint8_t  fci_guided_busy(void);          /**< 1 = something else has the drone */
void     fci_guided_start(uint8_t radius_m);
uint8_t  fci_guided_order(uint8_t id, const gd_order_t *o);
void     fci_guided_velocity(const gd_order_t *o);               /**< fwd, left, up m/s, turn deg/s */
void     fci_guided_stop(void);
void     fci_guided_service(uint32_t dt_ms);

/* ---- what the flight core knows ---- */
static inline uint8_t has(uint16_t bits) { return (uint8_t)((fc.sensors & bits) != 0u); }
/* GNSS usable for navigation: not the GPS board found (PV2_S_GNSS, CAPS), but a position now (gnss_pos.h). Never indoors */
static inline uint8_t gnss(void)         { return (uint8_t)(fc.have_v && fc.v.gnss_ok && !fc.pos_bad && !fci_area_indoor()); }
/* a horizontal position source for POS_HOLD: the GNSS solution outdoors, the optical flow indoors */
static inline uint8_t pos_source(void)   { return (uint8_t)(gnss() || has(PV2_S_FLOW)); }
static inline uint8_t home_set(void)     { return fc.home_set; }
static inline uint8_t alt_sensor(void)   { return has(PV2_S_BARO | PV2_S_TOF); }
static inline uint8_t alt_ok(void)       { return (uint8_t)(alt_sensor() && fc.have_v && fc.v.valid); }
/* a return can be flown now */
static inline uint8_t rth_ready(void)    { return (uint8_t)(gnss() && home_set() && alt_ok()); }
/* off the floor: a take-off that has not left it yet is not */
static inline uint8_t fci_off_ground(void) { return (uint8_t)(fc.in_air && !(fc.autom == PV2_AUTO_TAKEOFF && !fc.to_lifted)); }
static inline uint8_t hold_mode(void)    { return fc.mode == PV2_MODE_ALT_HOLD || fc.mode == PV2_MODE_POS_HOLD; }
/* age of a timestamp from another task: it may be a few ms newer than `now` */
static inline uint32_t age_ms(uint32_t now, uint32_t t) { const int32_t d = (int32_t)(now - t); return d > 0 ? (uint32_t)d : 0u; }

/* less authority for a beginner */
static inline float beginner_k(void) { return (PARAM(P_BEGINNER) > 0.5f) ? 0.5f : 1.0f; }

#endif /* FC_INT_H */
