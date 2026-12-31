/* Corner cases of the flight core on the 6-DOF plant: take-off from a slope, flips of a powerful drone */
#include "multi_sim.h"
#include "flip.h"

static int s_events[80];
static void on_event(const fc_event_t *e) { if (e->code < 80u) s_events[e->code]++; }

static float roll_deg(void)
{
    const float *q = S.pl.q;
    return atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])) / DEG;
}

/* the feet hold the drone at the angle of the slope until it leaves it. Asked to be level meanwhile, it leaned by 28 deg to the
 * other side. The lean that is left there is wanted: POS_HOLD brakes the drift down the slope */
static void test_slope(float deg, float tw)
{
    init(ML_QUAD_X, NULL, tw); s_slope = deg * DEG; arm();
    const uint16_t cm = 150; cmd(PV2_OP_TAKEOFF, &cm, 2);
    float lo = 0.0f, hi = 0.0f;
    for (int k = 0; k < 5000; ++k) { step(); if (S.pl.p[2] > 0.0f) { lo = fminf(lo, roll_deg()); hi = fmaxf(hi, roll_deg()); } }
    s_slope = 0.0f;
    CHECK(state().armed && state().in_air && S.pl.p[2] > 1.2f, "slope of %.0f deg: takes off (%.2f m)", (double)deg, (double)S.pl.p[2]);
    CHECK(hi < deg + 2.0f && lo > -deg - 2.0f, "slope of %.0f deg, T/W %.1f: tilt from %.1f to %.1f deg", (double)deg, (double)tw, (double)lo, (double)hi);
}

/* `mode_at`: tilt at which a mode change arrives, 0 = none */
static void test_flip(float tw, float mode_at)
{
    init(ML_QUAD_X, NULL, tw); fly(300); sticks(0, 0, 0, 0); run(500);
    mode(PV2_MODE_ALT_HOLD); run(200);
    sticks(400, 0, 0, 0); run(3000); sticks(0, 0, 0, 0); run(2000);
    const float h0 = S.pl.p[2]; const uint8_t axis = 0u;
    cmd(PV2_OP_FLIP, &axis, 1); run(20);
    CHECK(state().autom == PV2_AUTO_FLIP, "FLIP starts");
    float top = h0, low = h0, tmax = 0.0f;
    uint8_t sent = 0u;
    for (int k = 0; k < 4000; ++k) {
        step(); top = fmaxf(top, S.pl.p[2]); low = fminf(low, S.pl.p[2]); tmax = fmaxf(tmax, tilt());
        if (mode_at > 0.0f && !sent && tilt() > mode_at) { mode(PV2_MODE_ANGLE); sent = 1u; }
    }
    CHECK(tmax > 170.0f && tilt() < 10.0f, "T/W %.0f: turned over and level again (%.0f deg)", (double)tw, (double)tmax);
    CHECK(top < h0 + FL_CEILING_ROOM_M && low > h0 - 1.0f, "T/W %.0f, mode change at %.0f deg: height %+.2f..%+.2f m", (double)tw, (double)mode_at, (double)(low - h0), (double)(top - h0));
    CHECK(state().mode == PV2_MODE_ALT_HOLD, "the mode of before");
}

/* on the optical flow, outdoors: the flow sees nothing while the drone turns over, and that is not a lost flow */
static void test_flip_flow(float action)
{
    init(ML_QUAD_X, NULL, 5.0f); set(14, action); fly(220); run(3000);
    memset(s_events, 0, sizeof s_events);
    const uint8_t axis = 0u; cmd(PV2_OP_FLIP, &axis, 1); run(6000);
    CHECK(s_events[PV2_E_FLIP_DONE] && !s_events[PV2_E_FLOW_LOST], "fsFlowLost %.0f: flip done %d, flow lost %d", (double)action, s_events[PV2_E_FLIP_DONE], s_events[PV2_E_FLOW_LOST]);
    CHECK(state().in_air && state().mode == PV2_MODE_POS_HOLD && state().autom == PV2_AUTO_NONE, "holds the position again (mode %u, auto %u)", state().mode, state().autom);
}

int main(void)
{
    s_on_event = on_event;
    test_slope(0.0f, 5.0f); test_slope(5.0f, 5.0f); test_slope(10.0f, 5.0f); test_slope(10.0f, 2.5f);
    test_flip(5.0f, 0.0f); test_flip(5.0f, 90.0f); test_flip(5.0f, 160.0f); test_flip(2.0f, 0.0f);
    test_flip_flow(0.0f); test_flip_flow(1.0f);
    printf("corner6: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
