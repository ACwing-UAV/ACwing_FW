/**
 * Failsafes in closed loop on the vertical simulation of vert_sim.h: the app sends no sticks although its link works
 * (rc_gone.c), the ToF lost indoors (tof_watch.c), a floor that is not the one of the take-off, and a radio receiver
 * that sends its presets.
 */
#include "vert_sim.h"
#include "flight_rec.h"
#include "rc_gone.h"
#include "rc_input.h"
#include "tof_watch.h"

#define HOVER 0.195f        /* Mech B1 */

static int      s_nev[64], s_arg[64];
static uint32_t s_record;
static void on_event(const fc_event_t *e)
{
    if (e->code < 64u) { s_nev[e->code]++; s_arg[e->code] = e->arg; }
    if (e->code == PV2_E_FLIGHT_RECORD) s_record = (uint32_t)e->arg;
}
static fc_state_t state(void) { fc_state_t st; fc_snapshot(&st); return st; }
static uint8_t    autom(void) { return state().autom; }
static void       order(sim_t *s, uint8_t op) { cmd(op, NULL, 0); run(s, 8); }
static void       mode(sim_t *s, uint8_t m) { cmd(PV2_OP_SET_MODE, &m, 1); run(s, 8); }

static void fly(sim_t *s, uint8_t indoor, uint8_t fitted, uint16_t cm)
{
    sim_init(s, HOVER, HOVER, fitted);
    (void)set(34, indoor ? 1.0f : 2.0f);
    (void)set(3, 10.0f);
    arm(s); takeoff(s, cm); run(s, 7000);
    CHECK(state().in_air && autom() == PV2_AUTO_NONE, "flying (auto %d, h %.2f)", autom(), s->pl.p[2]);
    memset(s_nev, 0, sizeof s_nev);
    s->h_max = 0.0f;
}

/* ------------------------------------------------------------ the modules */
static uint8_t gone(rcg_t *g, uint8_t link, uint8_t stale, uint8_t a, uint32_t ms)
{
    const rcg_in_t in = { 1u, link, stale, a, ms, 5.0f };
    return rcg_step(g, &in);
}
static void test_modules(void)
{
    rcg_t g; rcg_reset(&g);
    CHECK(gone(&g, 1, 1, PV2_AUTO_NONE, 250u) == RCG_NONE && gone(&g, 1, 1, PV2_AUTO_NONE, 4u) == RCG_HOLD, "HOLD");
    CHECK(gone(&g, 1, 1, PV2_AUTO_HOLD, 4746u) == RCG_NONE && gone(&g, 1, 1, PV2_AUTO_HOLD, 4u) == RCG_LAND, "LAND after fsHoverTime");
    CHECK(gone(&g, 1, 0, PV2_AUTO_LAND, 4u) == RCG_NONE, "the landing is not given back");
    rcg_reset(&g); (void)gone(&g, 1, 1, PV2_AUTO_NONE, 1100u);
    CHECK(gone(&g, 1, 0, PV2_AUTO_HOLD, 4u) == RCG_BACK, "sticks back during its hover: control back");
    rcg_reset(&g);
    CHECK(gone(&g, 1, 1, PV2_AUTO_HOLD, 60000u) == RCG_NONE && gone(&g, 1, 0, PV2_AUTO_HOLD, 4u) == RCG_NONE, "a HOLD of the pilot: no limit, not ended");
    (void)gone(&g, 1, 1, PV2_AUTO_NONE, 200u); (void)gone(&g, 1, 1, PV2_AUTO_TAKEOFF, 60000u);
    CHECK(gone(&g, 1, 1, PV2_AUTO_NONE, 240u) == RCG_NONE, "the take-off does not count");
    rcg_reset(&g);
    CHECK(gone(&g, 0, 1, PV2_AUTO_NONE, 60000u) == RCG_NONE, "silent app: its own failsafe");
    (void)gone(&g, 1, 1, PV2_AUTO_NONE, 1100u);
    CHECK(gone(&g, 1, 1, PV2_AUTO_NONE, 240u) == RCG_NONE && gone(&g, 1, 1, PV2_AUTO_NONE, 20u) == RCG_HOLD, "ended by a SET_MODE: the time starts again");

    tofw_t t; tofw_reset(&t, 1.0f);
    CHECK(t.floor_h == 1.0f, "the floor of the arming");
    tofw_floor(&t, 1u, 3.0f, 1.5f); tofw_floor(&t, 0u, 9.0f, 0.2f);
    CHECK(t.floor_h == 1.5f, "the floor seen last");
    CHECK(!tofw_lost(&t, 1u, 0u, 2000u) && tofw_lost(&t, 1u, 0u, 4u) && !tofw_lost(&t, 1u, 0u, 4u), "lost after 2 s, told once");
    (void)tofw_lost(&t, 1u, 0u, 1990u); (void)tofw_lost(&t, 1u, 1u, 4u);
    CHECK(!tofw_lost(&t, 1u, 0u, 1990u), "one good reading starts the time again");
}

/* ------------------------------------------------------------ cockpit closed: heartbeats, no RC */
static void test_no_sticks(void)
{
    for (int in = 0; in < 2; ++in) for (int up = -1; up < 2; ++up) {
        sim_t s; fly(&s, (uint8_t)in, BARO | TOF, 130);
        s.thr = 0; run(&s, 80); mode(&s, PV2_MODE_ANGLE);
        s.thr = (int16_t)(150 * up); run(&s, 120);           /* a climb, the hover, a descent */
        s.thr = NO_RC; run(&s, 440);
        CHECK(autom() == PV2_AUTO_NONE, "0.44 s: not yet");
        run(&s, 160);
        CHECK(autom() == PV2_AUTO_HOLD && s_nev[PV2_E_NO_STICKS] == 1 && s_arg[PV2_E_NO_STICKS] == PV2_AUTO_HOLD, "indoor %d, stick %+d: hover (auto %d)", in, up, autom());
        CHECK(!s_nev[PV2_E_FAILSAFE_APP_LINK] && !(state().failsafe & PV2_FS_APP_LINK), "the link is not lost");
        run(&s, 25000);
        CHECK(!state().in_air && s.contact && s.v_contact < 0.8f && s.h_max < 3.0f, "indoor %d, stick %+d: landed softly (%.2f m/s), never above %.1f m", in, up, s.v_contact, s.h_max);
        CHECK(s_arg[PV2_E_NO_STICKS] == PV2_AUTO_LAND && s_nev[PV2_E_NO_STICKS] == 2, "told twice");
        run(&s, 12000); CHECK(!state().armed && ((s_record >> 24) & 0xFu) == FR_NO_STICKS, "reason in the record");
    }
    sim_t s; fly(&s, 0u, BARO | TOF, 130);
    s.thr = 0; run(&s, 80); s.thr = NO_RC; run(&s, 2000); CHECK(autom() == PV2_AUTO_HOLD, "hover");
    s.thr = 0; run(&s, 100); CHECK(autom() == PV2_AUTO_NONE, "sticks back: the pilot flies");
    order(&s, PV2_OP_HOLD); s.thr = NO_RC; run(&s, 20000);
    CHECK(autom() == PV2_AUTO_HOLD && s_nev[PV2_E_NO_STICKS] == 1, "HOLD ordered before leaving: no limit, as before");
}

/* ------------------------------------------------------------ ToF lost */
static void test_tof_lost(void)
{
    sim_t s; fly(&s, 1u, BARO | TOF, 130);
    s.src = BARO; s.thr = 1000; run(&s, 1500);
    CHECK(s.h_max < 2.7f, "stick up: gfCeiling holds without the ToF (%.2f m; 2.38 with it)", s.h_max);
    run(&s, 2000);
    CHECK(autom() == PV2_AUTO_LAND && s_nev[PV2_E_TOF_LOST] == 1, "lands (auto %d)", autom());
    run(&s, 20000);
    CHECK(!state().in_air && s.h_max < 2.7f && s.v_contact < 0.8f, "landed (%.2f m/s, max %.2f m)", s.v_contact, s.h_max);
    run(&s, 12000); CHECK(((s_record >> 24) & 0xFu) == FR_TOF, "reason in the record");

    fly(&s, 1u, BARO | TOF, 130); s.src = BARO; run(&s, 1500); s.src = BARO | TOF; run(&s, 3000);
    CHECK(autom() == PV2_AUTO_NONE && !s_nev[PV2_E_TOF_LOST], "1.5 s without it: flying on");
    fly(&s, 0u, BARO | TOF, 130); s.src = BARO; run(&s, 5000);
    CHECK(autom() == PV2_AUTO_NONE && !s_nev[PV2_E_TOF_LOST], "outdoors the barometer is enough");
}

/* ------------------------------------------------------------ a floor that is not the one of the take-off */
static void higher_floor(uint8_t fitted, uint8_t m, float floor, float jump)
{
    sim_t s; fly(&s, 0u, fitted, 200);
    s.thr = 0; run(&s, 80); mode(&s, m); run(&s, 200);
    s.floor = floor;
    order(&s, PV2_OP_LAND);
    for (uint32_t k = 0; k < 40000u && state().in_air; ++k) step_1ms(&s);
    CHECK(!state().in_air && s_nev[PV2_E_LANDED] == 1, "sensors %u, mode %u, floor %+.1f m: landed", fitted, m, floor);
    s.baro_off = jump;                                   /* the propellers stop blowing on the floor */
    int up = 0;
    for (uint32_t k = 0; k < 8000u; ++k) { step_1ms(&s); up += state().in_air || s.thrust > 0.01f; }
    CHECK(!up && s.pl.p[2] <= floor + 0.01f, "sensors %u, mode %u, floor %+.1f m, baro %+.1f m: stays down (%d ms, %.2f m)", fitted, m, floor, jump, up, s.pl.p[2]);
    run(&s, 6000); CHECK(!state().armed && s.cause == PV2_DISARM_LANDED, "then disarmed");
}
static void test_higher_floor(void)
{
    static const float fl[] = { -0.5f, 0.0f, 0.5f, 1.0f }, jump[] = { -0.3f, 0.0f, 0.3f };
    for (int f = 0; f < 4; ++f) for (int j = 0; j < 3; ++j) for (int tof = 0; tof < 2; ++tof) {
        higher_floor(tof ? (BARO | TOF) : BARO, PV2_MODE_ANGLE, fl[f], jump[j]);
        higher_floor(tof ? (BARO | TOF) : BARO, PV2_MODE_ALT_HOLD, fl[f], jump[j]);
    }
}

/* ------------------------------------------------------------ SBUS receiver without its transmitter: presets */
static void sbus(const uint16_t us[16], uint8_t flags, uint8_t f[25])
{
    memset(f, 0, 25); f[0] = 0x0F; f[23] = flags;
    for (int c = 0, bit = 0; c < 16; ++c) {
        const uint16_t v = (uint16_t)(((uint32_t)(us[c] - 880u) * 8u + 4u) / 5u);
        for (int k = 0; k < 11; ++k, ++bit) if (v & (1u << k)) f[1 + bit / 8] |= (uint8_t)(1u << (bit % 8));
    }
}
static void radio_run(sim_t *s, uint32_t ms, uint16_t thr_us, uint8_t flags)
{
    uint16_t us[16]; for (int c = 0; c < 16; ++c) us[c] = 1500u;
    us[2] = thr_us; us[4] = 2000u;
    while (ms--) { if (s->t % 9u == 0u) { uint8_t f[25]; sbus(us, flags, f); rc_input_feed(f, 25u, s->t); } rc_input_service(s->t); step_1ms(s); }
}
static void test_radio_presets(void)
{
    static const uint16_t preset[] = { 1000u, 1500u, 2000u };
    for (int i = 0; i < 3; ++i) {
        sim_t s; fly(&s, 0u, BARO | TOF, 200);
        rc_input_init(); (void)rc_input_configure(RC_PROTO_SBUS, RC_MAP_AETR);
        radio_run(&s, 100, 1500u, 0u); mode(&s, PV2_MODE_ANGLE); radio_run(&s, 300, 1500u, 0u);
        CHECK(state().input == 2u && autom() == PV2_AUTO_NONE, "the radio flies (input %u)", state().input);
        const float h0 = s.pl.p[2]; float lo = h0; s.h_max = 0.0f;
        for (int k = 0; k < 90; ++k) { radio_run(&s, 10, preset[i], 0x08u); if (s.pl.p[2] < lo) lo = s.pl.p[2]; }
        CHECK(s.h_max < h0 + 0.3f && lo > h0 - 0.3f, "preset %u us: not flown (%.2f, %.2f .. %.2f m)", preset[i], h0, lo, s.h_max);
        radio_run(&s, 300, preset[i], 0x08u);
        CHECK((state().failsafe & PV2_FS_RADIO) && autom() != PV2_AUTO_NONE, "then the radio failsafe (auto %d)", autom());
        rc_input_init();
    }
}

int main(void)
{
    s_on_event = on_event;
    test_modules();
    test_no_sticks();
    test_tof_lost();
    test_higher_floor();
    test_radio_presets();
    printf("failsafe: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
