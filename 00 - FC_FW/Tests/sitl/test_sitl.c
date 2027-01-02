/**
 * @file  test_sitl.c
 * @brief Whole flights of the real firmware on the simulated Mech B1: what a pilot would see, and what happens when something fails.
 *
 * Each flight is a process of its own (the firmware starts once): commands at their time, a watch every ms, a verdict at the end.
 * The limits are wide: the numbers of the drone are calculated or assumed. They show a loop that does not close, not its tuning.
 */
#include "sitl.h"
#include "fc_core.h"
#include "proto_v2.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <process.h>
#endif

#define HOLD_FROM_MS 11000u                          /* the take-off to 1.5 m is over */

typedef struct { uint32_t at_ms; const char *line; } step_t;
typedef struct {
    const char *name;
    uint32_t    end_ms;
    step_t      step[12];
    void      (*verdict)(void);
} flight_t;

static const flight_t *s_flight;
static int             s_fail;
static struct { float drift, tilt, h_min, h_max; uint32_t down_ms; } s_seen;      /* from HOLD_FROM_MS on */

#define CHECK(c, ...) do { if (!(c)) { ++s_fail; printf("FAIL %s, line %d: ", s_flight->name, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static fc_state_t state(void) { fc_state_t f; fc_snapshot(&f); return f; }
static unsigned   seen(uint16_t event) { return g_phone.events[event]; }

/* ------------------------------------------------------------ verdicts */
static void landed(float limit)
{
    CHECK(!state().armed && g_world.ground, "still armed or in the air");
    CHECK(seen(PV2_E_LANDED) == 1u, "landed %u times", seen(PV2_E_LANDED));
    CHECK(g_world.hit < limit, "touched the floor at %.2f m/s", (double)g_world.hit);
    CHECK(sw_tilt_deg() < 1.0f, "on its side");
}
static void landed_softly(void) { landed(0.6f); }
static void still_flying(float h)
{
    CHECK(state().armed && !g_world.ground, "not flying any more");
    CHECK(fabsf(g_world.p.p[2] - h) < 0.1f, "height %.2f m", (double)g_world.p.p[2]);
}
static void v_hold(void)
{
    landed_softly();
    CHECK(s_seen.drift < 0.15f && s_seen.tilt < 3.0f, "moved by %.2f m, tilted by %.1f deg", (double)s_seen.drift, (double)s_seen.tilt);
}
static void v_sticks(void)
{
    still_flying(1.5f);
    CHECK(g_world.p.p[0] > 0.8f && fabsf(g_world.p.p[1]) < 0.3f, "forward: north %.2f, west %.2f m", (double)g_world.p.p[0], (double)g_world.p.p[1]);
    CHECK(hypotf(g_world.p.v[0], g_world.p.v[1]) < 0.1f, "not at rest again");
}
static void v_wind(void)
{
    still_flying(1.5f);
    CHECK(s_seen.drift < 1.0f, "blown away by %.2f m", (double)s_seen.drift);
    CHECK(hypotf(g_world.p.p[0], g_world.p.p[1]) < 0.15f, "not back on its point");
}
static void v_short_gap(void) { still_flying(1.5f); CHECK(!seen(PV2_E_FAILSAFE_APP_LINK), "failsafe for 0.4 s"); }
static void v_phone(void)     { landed_softly(); CHECK(seen(PV2_E_FAILSAFE_APP_LINK), "not told"); CHECK(s_seen.drift < 0.3f, "drift %.2f m", (double)s_seen.drift); }
static void v_tof(void)       { landed(0.8f); /* on the barometer: faster */ CHECK(seen(PV2_E_TOF_LOST), "not told"); }
static void v_flow(void)      { still_flying(1.5f); CHECK(seen(PV2_E_FLOW_LOST), "not told"); CHECK(s_seen.tilt < 3.0f, "tilt %.1f deg", (double)s_seen.tilt); }
static void v_battery(void)   { landed_softly(); CHECK(seen(PV2_E_BATTERY_CRITICAL), "not told"); }
static void v_motor(void)     /* four motors: nothing can keep it up. They must all stop, and soon */
{
    CHECK(seen(PV2_E_MOTOR_STOPPED) && !state().armed, "motors still on");
    CHECK(g_world.ground && s_seen.down_ms < 15000u, "on the floor at %u ms", s_seen.down_ms);
}
static void v_kill(void)      { CHECK(!state().armed && g_world.ground && s_seen.down_ms < 12700u, "down at %u ms", s_seen.down_ms); }
static void v_square(void)
{
    still_flying(1.8f);
    CHECK(seen(PV2_E_GUIDED_DONE) == 6u && !seen(PV2_E_GUIDED_ENDED) && state().autom == PV2_AUTO_GUIDED, "%u orders done", seen(PV2_E_GUIDED_DONE));
    CHECK(hypotf(g_world.p.p[0], g_world.p.p[1]) < 0.15f, "the square does not close");
    CHECK(s_seen.drift > 1.3f && s_seen.drift < 1.6f, "farthest corner at %.2f m", (double)s_seen.drift);
}
static void v_taken_back(void)
{
    still_flying(1.5f);
    CHECK(seen(PV2_E_GUIDED_ENDED) == 1u && state().autom == PV2_AUTO_NONE && g_phone.ack_op == PV2_OP_MOVE && g_phone.ack_result, "the program still flies");
    CHECK(g_world.p.p[0] < 2.0f, "%.2f m ahead", (double)g_world.p.p[0]);
}
static void v_guided_wind(void)
{
    still_flying(1.5f);
    CHECK(seen(PV2_E_GUIDED_DONE) == 1u && fabsf(g_world.p.p[0] - 2.0f) < 0.15f && fabsf(g_world.p.p[1]) < 0.15f, "north %.2f, west %.2f m", (double)g_world.p.p[0], (double)g_world.p.p[1]);
}
static void v_speed(void)          /* 0.5 m/s for 4 s, then the program is silent */
{
    still_flying(1.5f);
    CHECK(state().autom == PV2_AUTO_GUIDED && !seen(PV2_E_GUIDED_ENDED), "the mode is over");
    CHECK(g_world.p.p[0] > 1.7f && g_world.p.p[0] < 2.4f && fabsf(g_world.p.p[1]) < 0.15f, "north %.2f, west %.2f m", (double)g_world.p.p[0], (double)g_world.p.p[1]);
    CHECK(s_seen.drift < hypotf(g_world.p.p[0], g_world.p.p[1]) + 0.1f, "went to %.2f m and came back", (double)s_seen.drift);
}
static void v_circle(void)         /* 0.5 m/s and 30 deg/s: 1.9 m wide, 12 s */
{
    still_flying(1.8f);
    CHECK(hypotf(g_world.p.p[0], g_world.p.p[1]) < 0.35f && s_seen.drift > 1.6f && s_seen.drift < 2.2f, "%.2f m wide, closes at %.2f %.2f", (double)s_seen.drift, (double)g_world.p.p[0], (double)g_world.p.p[1]);
}
static void v_guided_ended(void) { landed_softly(); CHECK(seen(PV2_E_GUIDED_ENDED) == 1u && !seen(PV2_E_GUIDED_DONE), "not told"); }
static void v_no_tof(void)    { CHECK(!state().armed && g_phone.ack_op == PV2_OP_ARM && g_phone.ack_result, "armed indoors without the ToF"); }

/* ------------------------------------------------------------ flights. Without other words: 1.5 m, position hold, indoors */
#define TAKE_OFF { 5000u, "arm" }, { 6000u, "takeoff 1.5" }
static const flight_t k_flight[] = {
    { "position hold, landing",     45000u, { TAKE_OFF, { 30000u, "land" } },                                 v_hold },
    { "forward, then stop",         25000u, { TAKE_OFF, { 12000u, "sticks 0 0 0.4 0" }, { 15000u, "sticks" } }, v_sticks },
    { "wind of 4.5 m/s",            25000u, { TAKE_OFF, { 12000u, "wind 4 2" } },                             v_wind },
    { "phone silent for 0.4 s",     20000u, { TAKE_OFF, { 12000u, "phone 0" }, { 12400u, "phone 1" } },       v_short_gap },
    { "phone lost",                 25000u, { TAKE_OFF, { 12000u, "phone 0" } },                              v_phone },
    { "ToF lost",                   30000u, { TAKE_OFF, { 12000u, "tof 0" } },                                v_tof },
    { "optical flow lost",          25000u, { TAKE_OFF, { 12000u, "flow 0" } },                               v_flow },
    { "battery critical",           30000u, { TAKE_OFF, { 12000u, "battery 3.45" } },                         v_battery },
    { "one motor stopped",          20000u, { TAKE_OFF, { 12000u, "motor 1 0" } },                            v_motor },
    { "KILL",                       15000u, { TAKE_OFF, { 12000u, "kill" } },                                 v_kill },
#define GUIDED { 12000u, "guided 1" }
    { "program: a square",          45000u, { TAKE_OFF, GUIDED, { 13000u, "move 1 0 0 90" }, { 18000u, "move 1 0 0 90" }, { 23000u, "move 1 0 0 90" },
                                              { 28000u, "move 1 0 0 90" }, { 33000u, "move 0 0 0.3 0" }, { 37000u, "move 0 0 0 -360" } }, v_square },
    { "program: in the wind",       25000u, { TAKE_OFF, GUIDED, { 12500u, "wind 3 1" }, { 15000u, "move 2 0 0 0" } }, v_guided_wind },
    { "program: the pilot moves",   25000u, { TAKE_OFF, GUIDED, { 13000u, "move 4 0 0 0" }, { 15000u, "sticks 0 0 -0.5 0" }, { 15500u, "sticks" }, { 20000u, "move 1" } }, v_taken_back },
    { "program: phone lost",        25000u, { TAKE_OFF, GUIDED, { 13000u, "move 4 0 0 0" }, { 14000u, "phone 0" } }, v_guided_ended },
    { "program: flow lost",         30000u, { TAKE_OFF, GUIDED, { 13000u, "move 4 0 0 0" }, { 14000u, "flow 0" }, { 20000u, "land" } }, v_guided_ended },
    { "program: battery critical",  30000u, { TAKE_OFF, GUIDED, { 13000u, "move 4 0 0 0" }, { 14000u, "battery 3.45" } }, v_guided_ended },
    { "program: a speed, then silent", 25000u, { TAKE_OFF, GUIDED, { 13000u, "velocity 0.5" }, { 17000u, "velocity" } }, v_speed },
    { "program: a circle",          30000u, { TAKE_OFF, GUIDED, { 13000u, "velocity 0.5 0 0.025 30" }, { 25000u, "velocity" } }, v_circle },
    { "program: a speed, flow lost", 30000u, { TAKE_OFF, GUIDED, { 13000u, "velocity 0.3" }, { 14000u, "flow 0" }, { 20000u, "land" } }, v_guided_ended },
    { "no ToF before the take-off",  7000u, { { 1000u, "tof 0" }, { 5000u, "arm" } },                         v_no_tof },
};
#define FLIGHTS (sizeof k_flight / sizeof k_flight[0])

/* ------------------------------------------------------------ one flight */
void sitl_frame(const uint8_t *f, size_t n) { (void)f; (void)n; }

static void watch(uint32_t ms)
{
    const plant_t *p = &g_world.p;
    if (ms < HOLD_FROM_MS) { g_world.hit = 0.0f; return; }
    s_seen.drift = fmaxf(s_seen.drift, hypotf(p->p[0], p->p[1]));
    s_seen.tilt = fmaxf(s_seen.tilt, sw_tilt_deg());
    if (g_world.ground && !s_seen.down_ms) s_seen.down_ms = ms;
}
void sitl_every_ms(uint32_t ms)
{
    for (const step_t *s = s_flight->step; s->line; ++s)
        if (s->at_ms == ms) CHECK(phone_command(s->line) == 0, "command not understood: %s", s->line);
    watch(ms);
    if (ms < s_flight->end_ms) return;
    s_flight->verdict();
    printf("%-4s %-28s north %+.2f west %+.2f up %.2f m, tilt at most %.1f deg\n", s_fail ? "FAIL" : "ok", s_flight->name,
           (double)g_world.p.p[0], (double)g_world.p.p[1], (double)g_world.p.p[2], (double)s_seen.tilt);
    exit(s_fail ? 1 : 0);
}

/* flight i in a process of its own. Without the shell of Windows, which does not take ./test_sitl */
static int again(const char *self, unsigned i)
{
#ifdef _WIN32
    char n[12];
    (void)snprintf(n, sizeof n, "%u", i);
    return (int)_spawnl(_P_WAIT, self, "test_sitl", n, (char *)NULL);
#else
    char line[512];
    (void)snprintf(line, sizeof line, "\"%s\" %u", self, i);
    return system(line);
#endif
}

/* test_sitl: all of them. test_sitl 3: that one, in this process */
int main(int argc, char **argv)
{
    int failed = 0;
    if (argc > 1) { s_flight = &k_flight[(unsigned)atoi(argv[1]) % FLIGHTS]; sitl_run(); }
    for (size_t i = 0; i < FLIGHTS; ++i) {
        fflush(stdout);
        if (again(argv[0], (unsigned)i) != 0) ++failed;
    }
    printf("sitl: %u flights, %d failed\n", (unsigned)FLIGHTS, failed);
    return failed ? 1 : 0;
}
