/**
 * Host tests of the DShot outputs: frames against published values, timer ticks, burst layout read back as an ESC does
 * (pulse widths), and the rules of dshot_out.c against a model of an ESC (arms after 1 s of stops, stops after 0.5 s
 * without frames, as AM32 does).
 */
#include "dshot_out.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define CLK 200000000u                 /* TIM3 / TIM5 of the STM32H743 at 400 MHz */
static dso_t O;
static dso_mem_t M;
static uint32_t T;                     /* ms */

/* ------------------------------------------------------------------ what an ESC reads */
/* value of the frame on one channel, from the pulse widths only; -1: wrong checksum or shape */
static int esc_read(const uint32_t *w, unsigned ch, uint32_t period, uint8_t *telem)
{
    unsigned f = 0;
    for (unsigned b = 0; b < 16u; ++b) {
        const uint32_t high = w[b * 4u + ch];
        if (high == 0u || high >= period) return -1;
        f = (f << 1) | (high > period / 2u ? 1u : 0u);
    }
    if (w[16u * 4u + ch] || w[17u * 4u + ch]) return -1;           /* the line must end low */
    unsigned x = 0;                                                /* xor of the four nibbles = 0 */
    for (unsigned k = 0; k < 4u; ++k) x ^= (f >> (4u * k)) & 0xFu;
    if (x) return -1;
    if (telem) *telem = (uint8_t)((f >> 4) & 1u);
    return (int)(f >> 5);
}

/* model of the ESCs behind the 8 outputs */
typedef struct { uint8_t armed; uint32_t zero_ms, last_ms; int value, cmd, cmd_n, executed; } esc_t;
static esc_t E[8];
static void esc_reset(void) { memset(E, 0, sizeof E); for (int i = 0; i < 8; ++i) E[i].last_ms = E[i].zero_ms = T; }
static void esc_frame(esc_t *e, int v)
{
    if (v < 0) return;
    e->last_ms = T;
    if (v != 0) e->zero_ms = T;
    if (!e->armed) { e->armed = (T - e->zero_ms) > 1000u; e->value = 0; return; }
    e->value = v >= 48 ? v : 0;
    if (v == 0 || v >= 48) { e->cmd_n = 0; return; }
    e->cmd_n = (v == e->cmd) ? e->cmd_n + 1 : 1;
    e->cmd = v;
    if (e->cmd_n == 6) e->executed = v;
}
static int s_bad_wire;
/* the board: what the DMA would send in this ms */
static void wire(void)
{
    for (uint8_t t = 0; t < 2u; ++t) {
        const uint32_t *w = dso_take(&O, t);
        for (unsigned ch = 0; w && ch < 4u; ++ch) {
            const int v = esc_read(w, ch, O.t.period, NULL);
            s_bad_wire += v < 0;
            esc_frame(&E[t * 4u + ch], v);
        }
    }
    for (int i = 0; i < 8; ++i)
        if (T - E[i].last_ms > 500u) { E[i].armed = 0u; E[i].value = 0; E[i].zero_ms = T; }
    T++;
}
static int turning(void) { int n = 0; for (int i = 0; i < 8; ++i) n += E[i].value != 0; return n; }
static void idle(uint32_t ms) { while (ms--) { dso_idle(&O, T); wire(); } }
static void start(uint8_t n, uint32_t t0)
{
    T = t0;
    CHECK(dso_init(&O, &M, n, CLK, DSHOT_RATE_DEFAULT) == 0, "init");
    esc_reset();
}
static const float HALF[8] = { .5f, .5f, .5f, .5f, .5f, .5f, .5f, .5f };

/* ------------------------------------------------------------------ frames */
static void test_frames(void)
{
    CHECK(dshot_frame(1046u, 0u) == 0x82C6u, "1046 -> %04X (published example 1000001011000110)", dshot_frame(1046u, 0u));
    CHECK(dshot_frame(0u, 0u) == 0x0000u, "stop");
    CHECK(dshot_frame(48u, 0u) == 0x0606u, "48 -> %04X", dshot_frame(48u, 0u));
    CHECK(dshot_frame(2047u, 0u) == 0xFFEEu, "2047 -> %04X", dshot_frame(2047u, 0u));
    CHECK(dshot_frame(2047u, 1u) == 0xFFFFu, "2047 + telemetry -> %04X", dshot_frame(2047u, 1u));
    CHECK(dshot_frame(1u, 1u) == 0x0033u, "beep + telemetry -> %04X", dshot_frame(1u, 1u));
    CHECK(dshot_frame(2048u, 0u) == 0u && dshot_frame(65535u, 0u) == 0u, "too large a value is a stop");

    CHECK(dshot_throttle(0.0f) == 0u && dshot_throttle(-1.0f) == 0u && dshot_throttle(NAN) == 0u, "0, negative, NaN = stop");
    CHECK(dshot_throttle(-INFINITY) == 0u && dshot_throttle(INFINITY) == 2047u, "infinite");
    CHECK(dshot_throttle(1e-9f) == 48u && dshot_throttle(1.0f) == 2047u && dshot_throttle(2.0f) == 2047u, "ends");
    CHECK(dshot_throttle(0.5f) == 1048u, "half: %u", dshot_throttle(0.5f));
    unsigned last = 48u, bad = 0u;
    for (int i = 1; i <= 100000; ++i) {
        const unsigned v = dshot_throttle((float)i / 100000.0f);
        bad += v < last || v > last + 1u;
        last = v;
    }
    CHECK(bad == 0u && last == 2047u, "monotonic, every step used, never a command (1..47)");

    unsigned ok = 0u;
    for (unsigned c = 0; c < 256u; ++c) ok += dshot_cmd_allowed((uint8_t)c);
    CHECK(ok == 11u && !dshot_cmd_allowed(10u) && !dshot_cmd_allowed(36u) && !dshot_cmd_allowed(0u) && !dshot_cmd_allowed(48u),
          "%u commands allowed; not 3D, not programming", ok);
}

static void test_timing(void)
{
    dshot_timing_t t;
    CHECK(dshot_timing(CLK, 300u, &t) == 0 && t.period == 667u && t.t0h == 250u && t.t1h == 500u, "DShot300: %u %u %u", t.period, t.t0h, t.t1h);
    CHECK(dshot_timing(CLK, 600u, &t) == 0 && t.period == 333u && t.t0h == 125u && t.t1h == 250u, "DShot600: %u %u %u", t.period, t.t0h, t.t1h);
    CHECK(dshot_timing(CLK, 150u, &t) == 0 && t.period == 1333u && t.t0h == 500u && t.t1h == 1000u, "DShot150: %u %u %u", t.period, t.t0h, t.t1h);
    CHECK(dshot_timing(CLK, 1200u, &t) == -1 && t.period == 0u && dshot_timing(CLK, 0u, &t) == -1, "other rates refused");
    CHECK(dshot_timing(0u, 300u, &t) == -1 && dshot_timing(1000000u, 300u, &t) == -1, "clock too slow");
    CHECK(dshot_timing(8000000u, 600u, &t) == -1, "8 MHz gives 600 kbit/s with 2.5 %% of error: refused");
    unsigned n = 0u;
    for (uint32_t clk = 16000000u; clk <= 280000000u; clk += 1000000u)
        for (uint32_t r = 150u; r <= 600u; r *= 2u) {
            if (dshot_timing(clk, r, &t) != 0) continue;
            const double k = 1e6 / clk, bit = 1000.0 / r;           /* published, DShot600: 0 = 0.625, 1 = 1.25 of 1.67 us */
            if (fabs(t.t0h * k / bit - 0.375) > 0.03 || fabs(t.t1h * k / bit - 0.75) > 0.03) n++;
        }
    CHECK(n == 0u, "%u clocks with wrong pulse widths", n);
}

static void test_burst(void)
{
    dshot_timing_t t;
    uint32_t w[DSHOT_BURST_WORDS + 2u];
    (void)dshot_timing(CLK, 300u, &t);
    unsigned bad = 0u;
    for (unsigned v = 0; v < 2048u; ++v)
        for (uint8_t tl = 0; tl < 2u; ++tl) {
            const uint16_t f[4] = { dshot_frame((uint16_t)v, tl), 0u, dshot_frame((uint16_t)(2047u - v), 0u), dshot_frame(1046u, 1u) };
            w[DSHOT_BURST_WORDS] = 0xDEADBEEFu;
            dshot_burst(w, f, &t);
            uint8_t got;
            bad += esc_read(w, 0u, t.period, &got) != (int)v || got != tl || esc_read(w, 1u, t.period, NULL) != 0 ||
                   esc_read(w, 2u, t.period, NULL) != (int)(2047u - v) || esc_read(w, 3u, t.period, &got) != 1046 || got != 1u ||
                   w[DSHOT_BURST_WORDS] != 0xDEADBEEFu;
        }
    CHECK(bad == 0u, "%u of 4096 frames read back wrong", bad);
    CHECK(DSHOT_BURST_WORDS == 72u, "18 slots of 4 words");
    memset(w, 0xFF, sizeof w);
    dshot_burst_stop(w, &t);
    for (unsigned ch = 0; ch < 4u; ++ch) CHECK(esc_read(w, ch, t.period, NULL) == 0, "fault stop, channel %u", ch);
}

/* ------------------------------------------------------------------ rules */
static void test_arming(void)
{
    for (int k = 0; k < 2; ++k) {                                  /* the second time over the wrap of the ms clock */
        start(4u, k ? 0xFFFFFFFFu - 700u : 1000u);
        CHECK(!dso_ready(&O) && !dso_arm(&O, 1u), "no ARM before the first frame");
        idle(4000u);
        CHECK(!dso_arm(&O, 1u), "3999 ms of stops are not enough");
        dso_throttle(&O, HALF, 0u, T); wire();
        CHECK(turning() == 0, "disarmed: throttle ignored");
        CHECK(dso_arm(&O, 1u) == 1u, "4000 ms: ARM");
        dso_throttle(&O, HALF, 0u, T); wire();
        CHECK(turning() == 4 && E[0].value == 1048 && E[3].value == 1048, "armed: 4 motors, value %d", E[0].value);
        CHECK(dso_take(&O, 1u) == NULL, "quad: nothing for the second timer");
        CHECK(dso_arm(&O, 1u) == 1u, "ARM again while armed: nothing changes");
        (void)dso_arm(&O, 0u);
        dso_throttle(&O, HALF, 0u, T); wire();
        CHECK(turning() == 0, "DISARM: the next frame is a stop");
        CHECK(!dso_arm(&O, 1u), "and ARM needs 1.5 s of stops again");
        idle(1499u);
        CHECK(!dso_arm(&O, 1u), "not one ms less");
        idle(1u);
        CHECK(dso_arm(&O, 1u), "after them it is accepted");
        /* a frame lost on the wire: an ESC may be reading across two frames, until it restarts by itself after 2 s */
        (void)dso_arm(&O, 0u);
        dso_lost(&O);
        idle(3900u);
        CHECK(!dso_ready(&O) && !dso_arm(&O, 1u), "4 s after a lost frame");
        idle(101u);
        CHECK(dso_arm(&O, 1u), "then it is accepted");
        dso_lost(&O);
        dso_throttle(&O, HALF, 0u, T); wire();
        CHECK(turning() == 4, "a frame lost in flight does not stop the motors here");
    }
    /* a pause during the stops: they start again */
    start(4u, 0u);
    idle(3900u);
    T += 101u;
    idle(200u);
    CHECK(!dso_ready(&O) && O.gaps == 1u, "pause of more than 100 ms");
    idle(3801u);
    CHECK(dso_ready(&O), "4 s after the pause");
}

static void test_octo(void)
{
    start(8u, 0u);
    idle(4001u);
    (void)dso_arm(&O, 1u);
    const float d[8] = { .1f, .2f, .3f, .4f, .5f, .6f, .7f, .8f };
    dso_throttle(&O, d, 0u, T); wire();
    int bad = 0;
    for (int i = 0; i < 8; ++i) bad += E[i].value != dshot_throttle(d[i]);
    CHECK(bad == 0, "motor i on timer (i-1)/4, channel (i-1)%%4: %d wrong", bad);
    const float n[8] = { NAN, .2f, -1.f, 5.f, 0.f, .6f, .7f, .8f };
    dso_throttle(&O, n, 0u, T); wire();
    CHECK(E[0].value == 0 && E[2].value == 0 && E[3].value == 2047 && E[4].value == 0 && E[5].value != 0, "bad duties");
    CHECK(dso_init(&O, &M, 6u, CLK, 300u) == -1 && dso_init(&O, &M, 0u, CLK, 300u) == -1 && dso_init(&O, NULL, 4u, CLK, 300u) == -1, "refused");
    CHECK(dso_init(&O, &M, 4u, CLK, 301u) == -1, "rate refused");
    dso_throttle(&O, d, 0u, 0u); dso_idle(&O, 0u); dso_test(&O, 1u, .1f, 0u, 0u);
    CHECK(!dso_arm(&O, 1u) && dso_take(&O, 0u) == NULL && dso_take(&O, 9u) == NULL, "not initialised: nothing");
}

static void test_one_shot(void)
{
    start(4u, 0u);
    idle(4001u);
    (void)dso_arm(&O, 1u);
    for (int i = 0; i < 50; ++i) { dso_throttle(&O, HALF, 0u, T); wire(); }
    dso_throttle(&O, HALF, 0u, T);
    const uint32_t *a = dso_take(&O, 0u);
    CHECK(a && dso_take(&O, 0u) == NULL, "a frame can be taken once");
    dso_throttle(&O, HALF, 0u, T);
    const uint32_t *b = dso_take(&O, 0u);
    CHECK(b && b != a, "the next frame is in the other buffer");
    /* the control loop stops: no frame any more, and the ESC stops */
    uint32_t t0 = T, n = 0u;
    while (turning() && n < 5000u) { wire(); n++; }
    CHECK(T - t0 <= 502u, "loop stopped: motors off after %u ms (time-out of the ESC)", (unsigned)(T - t0));
}

static void test_kill(void)
{
    start(4u, 0u);
    idle(4001u);
    (void)dso_arm(&O, 1u);
    dso_throttle(&O, HALF, 0u, T); wire();
    CHECK(turning() == 4, "flying");
    dso_throttle(&O, HALF, 1u, T); wire();
    CHECK(turning() == 0 && !O.armed, "KILL: this very frame is a stop");
    dso_throttle(&O, HALF, 0u, T); wire();
    CHECK(turning() == 0, "and it stays disarmed when the latch is released");
    idle(1500u);
    dso_test(&O, 1u, .1f, 0u, T); wire();
    CHECK(turning() == 1, "test");
    dso_test(&O, 1u, .1f, 1u, T); wire();
    CHECK(turning() == 0, "KILL during a test");
}

static void test_test_and_commands(void)
{
    start(4u, 0u);
    dso_test(&O, 2u, .1f, 0u, T); wire();
    CHECK(dso_command(&O, 0u, DSHOT_CMD_BEEP1) == 0u, "no command before the ESCs are ready");
    CHECK(O.zeros && turning() == 0, "no test before the ESCs are ready");
    idle(4001u);
    for (int i = 0; i < 100; ++i) { dso_test(&O, 2u, .9f, 0u, T); wire(); }
    CHECK(turning() == 1 && E[1].value == dshot_throttle(.2f), "test: motor 2 only, at most 20 %%: %d", E[1].value);
    CHECK(!dso_arm(&O, 1u), "no ARM with a motor turning");
    dso_test(&O, 5u, .1f, 0u, T); wire();
    CHECK(turning() == 0, "motor 5 of 4");
    dso_test(&O, 1u, .1f, 0u, T); wire();
    dso_test(&O, 0u, .1f, 0u, T); wire();
    CHECK(turning() == 0, "motor 0 = all off");

    CHECK(dso_command(&O, 3u, DSHOT_CMD_SPIN_REVERSED) == 1u, "command accepted");
    CHECK(dso_command(&O, 3u, DSHOT_CMD_SPIN_NORMAL) == 0u, "one at a time");
    idle(5u);
    CHECK(E[2].executed == 0, "not after 5 frames");
    idle(5u);
    CHECK(E[2].executed == 21 && E[0].executed == 0 && E[1].executed == 0 && turning() == 0, "motor 3 only: %d", E[2].executed);
    CHECK(!dso_arm(&O, 1u), "ARM needs 1.5 s of stops after a command");
    CHECK(dso_command(&O, 0u, (dshot_cmd_t)36) == 0u && dso_command(&O, 5u, DSHOT_CMD_BEEP1) == 0u, "refused");
    idle(1501u);
    CHECK(dso_command(&O, 0u, DSHOT_CMD_BEEP2) == 1u, "beep");
    CHECK(dso_arm(&O, 1u) == 1u, "ARM before its first frame");
    idle(20u);
    CHECK(E[0].executed == 0, "ARM cancels the command");
    CHECK(dso_command(&O, 0u, DSHOT_CMD_BEEP2) == 0u, "no command while armed");
    dso_test(&O, 1u, .1f, 0u, T); wire();
    CHECK(turning() == 0, "no test while armed");

    /* DISARM and KILL drop a tone. After the siren, whose ESC is deaf for a while, the 4 s again */
    (void)dso_arm(&O, 0u);
    idle(1501u);
    CHECK(dso_command(&O, 0u, DSHOT_CMD_BEEP2) == 1u && dso_arm(&O, 0u), "beep, then off");
    idle(20u);
    CHECK(E[0].executed == 0 && dso_ready(&O), "dropped");
    CHECK(dso_command(&O, 0u, DSHOT_CMD_BEEP3) == 1u, "siren");
    idle(DSO_CMD_REPEAT);
    CHECK(E[0].executed == 3 && !O.esc_ready, "played: %d", E[0].executed);
    idle(3990u);
    CHECK(!dso_ready(&O) && !dso_command(&O, 0u, DSHOT_CMD_BEEP2), "not before 4 s");
    idle(20u);
    CHECK(dso_ready(&O), "then ready");
    CHECK(dso_command(&O, 0u, DSHOT_CMD_BEEP2) == 1u, "falling tone");
    idle(DSO_CMD_REPEAT + 490u);
    CHECK(!dso_ready(&O), "not before 0.5 s");
    idle(20u);
    CHECK(dso_ready(&O), "ARM 0.5 s after a short tone");
    dso_test(&O, 1u, .1f, 0u, T); wire(); idle(600u);
    CHECK(!dso_ready(&O) && !dso_command(&O, 0u, DSHOT_CMD_BEEP2), "a motor that turned needs 1.5 s, for a tone too");
    idle(1000u);
    (void)dso_arm(&O, 1u); E[0].executed = 0;

    /* a pause with a command waiting: the ESCs may have restarted, the command is dropped */
    (void)dso_arm(&O, 0u);
    idle(1501u);
    CHECK(dso_command(&O, 0u, DSHOT_CMD_BEEP3) == 1u, "beep");
    T += 600u;
    idle(2000u);
    CHECK(E[0].executed == 0, "command dropped by the pause");
}

/* the request bit: in one frame only, on the motors asked, whatever the frame says */
static uint8_t bits(void)
{
    uint8_t m = 0u, b;
    for (uint8_t t = 0; t < 2u; ++t) {
        const uint32_t *w = dso_take(&O, t);
        for (unsigned ch = 0; w && ch < 4u; ++ch) { s_bad_wire += esc_read(w, ch, O.t.period, &b) < 0; m |= (uint8_t)(b << (4u * t + ch)); }
    }
    T++;
    return m;
}

static void test_request(void)
{
    s_bad_wire = 0;
    start(8u, 1000u);
    dso_idle(&O, T);
    CHECK(bits() == 0u, "nobody asked");
    CHECK(dso_request(&O, 0x21u) == 1u, "asked");
    dso_idle(&O, T);
    CHECK(bits() == 0x21u, "with a stop too: also a motor that does not turn answers");
    dso_idle(&O, T);
    CHECK(bits() == 0u, "one frame only");
    idle(5000u);
    CHECK(dso_ready(&O), "a stop with the bit is still a stop");
    CHECK(dso_command(&O, 3u, DSHOT_CMD_SPIN_REVERSED) == 1u && dso_request(&O, 0x01u) == 0u, "not during a command");
    dso_idle(&O, T);
    CHECK(bits() == 0x04u, "the command carries its own bit");
    idle(2000u);
    CHECK(dso_command(&O, 0u, DSHOT_CMD_BEEP2) == 1u, "a tone for all");
    dso_idle(&O, T);
    CHECK(bits() == 0u, "without the bit: four ESCs on one wire would answer together");
    idle(2000u);
    (void)dso_request(&O, 0x10u);
    dso_test(&O, 1u, 0.1f, 0u, T);
    CHECK(bits() == 0x10u, "during a motor test");
    idle(2000u);
    CHECK(dso_arm(&O, 1u) == 1u, "arm");
    (void)dso_request(&O, 0x80u);
    dso_throttle(&O, HALF, 0u, T);
    CHECK(bits() == 0x80u, "in flight");
    (void)dso_request(&O, 0x08u);
    dso_throttle(&O, HALF, 1u, T);
    CHECK(bits() == 0x08u && !s_bad_wire, "with a KILL");
}

int main(void)
{
    test_frames();
    test_timing();
    test_burst();
    test_arming();
    test_octo();
    test_one_shot();
    test_kill();
    test_test_and_commands();
    CHECK(s_bad_wire == 0, "%d frames of the rules tests damaged", s_bad_wire);
    test_request();
    printf("dshot: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
