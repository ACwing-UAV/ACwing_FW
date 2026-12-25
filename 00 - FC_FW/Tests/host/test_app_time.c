/**
 * Time of the app in RC and HEARTBEAT: app_time.c alone, then through app_link.c (silence, sticks).
 * A phone clock runs apart from the board's: other start, drift, jumps. The link delays the frames, in order.
 */
#include <stdio.h>
#include <string.h>
#include "app_link.h"
#include "app_time.h"
#include "proto_v2.h"

static int s_checks, s_failed;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_failed++; printf("  FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ------------------------------------------------------------------ phone */
static double   s_ppm;
static uint32_t s_origin;
static uint32_t phone_ms(uint32_t t) { return s_origin + (uint32_t)((double)t * (1.0 + s_ppm * 1e-6)); }
static uint8_t  code_of(uint32_t t) { return (uint8_t)(phone_ms(t) / APT_STEP_MS % APT_STEPS + 1u); }

static apt_t A;
/* frame made at 'made' (true time) and arrived 'delay' later */
static uint32_t late(uint32_t made, uint32_t delay, uint8_t relearn) { return apt_late(&A, code_of(made), made + delay, relearn); }
static uint32_t s_t;
static void set_up(void) { apt_reset(&A); s_ppm = 0; s_origin = 123456u; s_t = 10000u; }
/* a clean stream at 25 Hz; the largest delay seen */
static uint32_t stream(uint32_t ms, uint32_t delay)
{
    uint32_t top = 0;
    for (const uint32_t end = s_t + ms; s_t < end; s_t += 40u) { const uint32_t l = late(s_t, delay, 0u); if (l > top) top = l; }
    return top;
}

static void test_clean(void)
{
    set_up();
    CHECK(stream(60000u, 20u) <= APT_STEP_MS, "a steady link has no delay");
    CHECK(apt_late(&A, 0u, s_t + 5000u, 0u) == 0u && stream(1000u, 20u) <= APT_STEP_MS, "a frame without time: 0, nothing changed");
}

static void test_delays(void)
{
    for (uint32_t d = 30u; d < APT_WRAP_MS - APT_EDGE_MS - 20u; d += 10u) {
        set_up(); stream(2000u, 20u);
        const uint32_t l = late(s_t, 20u + d, 0u);
        CHECK(l + 1u + APT_STEP_MS >= d && l <= d + APT_STEP_MS, "delay %u seen as %u", (unsigned)d, (unsigned)l);
    }
    /* a burst: made at 25 Hz, all released together */
    set_up(); stream(2000u, 20u);
    const uint32_t out = s_t + 1000u;
    uint32_t wrong = 0;
    for (; s_t < out; s_t += 40u) { const uint32_t l = late(s_t, out - s_t, 0u); if (l + 40u < out - s_t || l > out - s_t) wrong++; }
    CHECK(wrong == 0u, "every frame of the burst has its own delay: %u wrong", (unsigned)wrong);
    CHECK(stream(2000u, 20u) <= APT_STEP_MS, "and then the link is as before");
    /* the first frame of the connection was the late one */
    set_up(); (void)late(s_t, 1500u, 0u); s_t += 1520u;
    CHECK(stream(2000u, 20u) <= APT_STEP_MS, "the next ones are the reference");
}

static void test_silence(void)
{
    /* after any silence a fresh frame is fresh */
    uint32_t wrong = 0;
    for (uint32_t gap = 100u; gap < 60000u; gap += 37u) {
        set_up(); s_ppm = (gap & 1u) ? 100.0 : -100.0; stream(400u, 20u);
        s_t += gap;
        if (late(s_t, 20u, 0u) > 30u) wrong++;
    }
    CHECK(wrong == 0u, "fresh after a silence: %u wrong", (unsigned)wrong);
    /* and a held one is seen, but for the edge of the full turn */
    uint32_t seen = 0, n = 0;
    for (uint32_t gap = 3000u; gap < 30000u; gap += 37u) {
        set_up(); stream(400u, 20u);
        const uint32_t made = s_t; s_t += gap; n++;
        if (late(made, gap, 0u) > APT_OLD_MS) seen++;
    }
    printf("  held for 3 to 30 s: %u of %u seen\n", (unsigned)seen, (unsigned)n);
    CHECK(seen * 100u > n * 80u, "%u of %u", (unsigned)seen, (unsigned)n);
}

static void test_drift(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        set_up(); s_ppm = sign * 100.0;
        const uint32_t l = stream(3600000u, 20u);
        CHECK(l <= 30u, "one hour at %d ppm: %u ms", (int)s_ppm, (unsigned)l);
    }
}

static void test_jumps(void)
{
    /* forward: seen as fast, never late */
    uint32_t wrong = 0;
    for (uint32_t j = 10u; j < 6000u; j += 10u) { set_up(); stream(400u, 20u); s_origin += j; if (stream(400u, 20u) > 60u) wrong++; }
    CHECK(wrong == 0u, "clock moved forward: %u wrong", (unsigned)wrong);
    /* the clock stood still for 1 s of silence: not told from frames 1 s late. Never forgiven in flight ... */
    set_up(); stream(400u, 20u); s_t += 1000u; s_origin -= 1000u;
    CHECK(stream(20000u, 20u) > 900u && late(s_t, 20u, 0u) > APT_OLD_MS, "in flight: late to the end");
    /* ... and on the ground after 3 s */
    set_up(); stream(400u, 20u); s_t += 1000u; s_origin -= 1000u;
    const uint32_t t0 = s_t;
    while (late(s_t, 20u, 1u) > APT_OLD_MS && s_t - t0 < 10000u) s_t += 40u;
    CHECK(s_t - t0 >= APT_RELEARN_MS && s_t - t0 <= APT_RELEARN_MS + 40u, "disarmed: learned again after %u ms", (unsigned)(s_t - t0));
    s_t += 40u;
    CHECK(stream(2000u, 20u) <= APT_STEP_MS, "then on time");
}

/* ------------------------------------------------------------------ through app_link */
static void rc(uint32_t made, uint32_t arrives, int16_t thr)
{
    const uint8_t c[11] = { PV2_OP_RC, code_of(made), (uint8_t)thr, (uint8_t)((uint16_t)thr >> 8) };
    appl_on_cmd_write(c, sizeof c, arrives);
}
static void hb(uint32_t made, uint32_t arrives) { const uint8_t c[2] = { PV2_OP_HEARTBEAT, code_of(made) }; appl_on_cmd_write(c, 2u, arrives); }
static int16_t thr_now(uint32_t *t) { appl_rc_t r; memset(&r, 0, sizeof r); (void)appl_rc_read(&r, t); return r.thr; }
static void fly(uint32_t ms, uint32_t delay) { for (const uint32_t end = s_t + ms; s_t < end; s_t += 40u) rc(s_t, s_t + delay, 100); }
static void link_up(void) { set_up(); appl_reset(); appl_on_connect(); appl_armed(1u); fly(1000u, 20u); }

static void test_held_rc(void)
{
    uint32_t t = 0;
    link_up();
    const uint32_t last = s_t - 40u, out = s_t + 1000u;
    /* 1 s of frames, released together (acceptance test 10) */
    uint32_t shortest = UINT32_MAX;
    for (; s_t < out - APT_OLD_MS; s_t += 40u) { rc(s_t, out, 800); if (appl_silence_ms(out, 0u) < shortest) shortest = appl_silence_ms(out, 0u); }
    CHECK(thr_now(&t) == 100 && appl_old() >= 17u, "old sticks not used: %d, %u dropped", thr_now(&t), (unsigned)appl_old());
    CHECK(shortest >= out - last - 40u, "silence not restarted: %u", (unsigned)shortest);
    for (; s_t < out; s_t += 40u) rc(s_t, out, 700);
    CHECK(thr_now(&t) == 700 && appl_silence_ms(out, 0u) <= 60u, "the last ones are fresh enough: %d, %u", thr_now(&t), (unsigned)appl_silence_ms(out, 0u));
}

static void test_held_heartbeat(void)
{
    link_up();
    const uint32_t made = s_t; s_t += 900u;
    hb(made, s_t);
    CHECK(appl_silence_ms(s_t, 0u) >= 900u, "a held HEARTBEAT does not hide the silence: %u", (unsigned)appl_silence_ms(s_t, 0u));
    hb(s_t, s_t + 20u);
    CHECK(appl_silence_ms(s_t + 20u, 0u) <= 30u, "a fresh one ends it");
}

/* a tired link: the sticks work, and their age is the true one */
static void test_moderate(void)
{
    uint32_t t = 0;
    link_up();
    fly(2000u, 170u);
    const uint32_t now = s_t - 40u + 170u, age = appl_silence_ms(now, 0u);
    CHECK(age >= 139u && age <= 160u && appl_old() == 0u, "150 ms late: silence %u, %u dropped", (unsigned)age, (unsigned)appl_old());
    CHECK(thr_now(&t) == 100 && now - t == age, "the sticks have the same age");
    /* a command after it must not be undone by a late frame */
    const uint8_t hold[2] = { PV2_OP_HOLD, 9u };
    appl_on_cmd_write(hold, 2u, now + 10u);
    rc(s_t - 30u, now + 10u, 100);
    CHECK(appl_silence_ms(now + 10u, 0u) == 0u, "the silence never grows with a frame");
}

static void test_commands(void)
{
    link_up();
    const uint32_t made = s_t; s_t += 2000u;
    const uint8_t kill[6] = { PV2_OP_KILL, code_of(made), 'K', 'I', 'L', 'L' };
    appl_cmd_t c;
    appl_on_cmd_write(kill, sizeof kill, s_t);
    CHECK(appl_pop(&c) && c.b[0] == PV2_OP_KILL && c.b[1] == code_of(made), "the seq of a command is not a time: a held KILL goes on");
}

static void test_connections(void)
{
    link_up();
    s_t += 1000u; s_origin -= 900u;                                /* the clock of the app is another one */
    fly(1000u, 20u);
    CHECK(appl_old() > 0u, "without a new connection: old");
    const uint32_t n = appl_old();
    appl_on_disconnect(); appl_on_connect();
    fly(1000u, 20u);
    CHECK(appl_old() == n && appl_silence_ms(s_t, 0u) <= 40u, "a new connection starts again");
    /* disarmed: 3 s */
    s_t += 1000u; s_origin -= 900u; appl_armed(0u);
    fly(APT_RELEARN_MS + 400u, 20u);
    CHECK(appl_silence_ms(s_t, 0u) <= 40u, "disarmed: learned again");
}

static void test_old_app(void)
{
    uint32_t t;
    link_up(); appl_on_connect();
    const uint8_t c[11] = { PV2_OP_RC, 0u, 50u };
    for (int i = 0; i < 100; ++i, s_t += 40u) appl_on_cmd_write(c, sizeof c, s_t);
    CHECK(appl_silence_ms(s_t, 0u) == 40u && thr_now(&t) == 50 && appl_old() == 0u, "an app without time: arrival only, as before");
}

int main(void)
{
    test_clean(); test_delays(); test_silence(); test_drift(); test_jumps();
    test_held_rc(); test_held_heartbeat(); test_moderate(); test_commands(); test_connections(); test_old_app();
    printf("app_time_test: %d checks, %d failed\n", s_checks, s_failed);
    return s_failed ? 1 : 0;
}
