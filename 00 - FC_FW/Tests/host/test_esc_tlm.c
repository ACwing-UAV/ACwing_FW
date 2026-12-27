/**
 * Telemetry of the ESCs: the ten bytes (App/control/esc_tlm.c), whose turn it is on the shared wire, against a model of
 * four ESCs that answer late, not at all, or together; a motor that does not turn (App/control/spin_watch.c).
 */
#include "esc_tlm.h"
#include "spin_watch.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ================================================================ one answer */
/* CRC-8 written again, by bits of the message: not the code under test */
static uint8_t crc_ref(const uint8_t *b, unsigned n)
{
    unsigned r = 0u;
    for (unsigned i = 0; i < 8u * n + 8u; ++i) {
        const unsigned bit = i < 8u * n ? (b[i / 8u] >> (7u - i % 8u)) & 1u : 0u;
        r = (r << 1) | bit;
        if (r & 0x100u) r ^= 0x107u;
    }
    return (uint8_t)r;
}

static void pack(uint8_t b[10], int temp, unsigned cv, unsigned ca, unsigned mah, unsigned erpm100)
{
    const uint8_t v[9] = { (uint8_t)temp, (uint8_t)(cv >> 8), (uint8_t)cv, (uint8_t)(ca >> 8), (uint8_t)ca,
                           (uint8_t)(mah >> 8), (uint8_t)mah, (uint8_t)(erpm100 >> 8), (uint8_t)erpm100 };
    memcpy(b, v, 9u);
    b[9] = crc_ref(v, 9u);
}

static void test_decode(void)
{
    /* -5 degC, 16.80 V, 12.34 A, 321 mAh, 147500 electrical rpm: bytes from an independent script */
    static const uint8_t EX[10] = { 0xFB, 0x06, 0x90, 0x04, 0xD2, 0x01, 0x41, 0x05, 0xC3, 0x2F };
    esc_tlm_t v;
    memset(&v, 0, sizeof v);
    CHECK(crc_ref((const uint8_t *)"123456789", 9u) == 0xF4u, "published check value of CRC-8, polynomial 07");
    CHECK(etl_decode(EX, &v) && v.temp_c == -5 && fabsf(v.volts - 16.8f) < 1e-4f && fabsf(v.amps - 12.34f) < 1e-4f && v.mah == 321u &&
          v.erpm == 147500u, "example: %d %.2f %.2f %u %u", v.temp_c, (double)v.volts, (double)v.amps, v.mah, (unsigned)v.erpm);
    unsigned pass = 0u;
    for (unsigned i = 0; i < 80u; ++i) {
        uint8_t b[10];
        memcpy(b, EX, 10u);
        b[i / 8u] ^= (uint8_t)(1u << (i % 8u));
        pass += etl_decode(b, &v);
    }
    CHECK(pass == 0u, "%u answers with a wrong bit pass", pass);
    static const uint8_t low[10];
    CHECK(!etl_decode(low, &v), "a wire held low is not an answer: 0 rpm would be a stopped motor");
    CHECK(etl_rpm(147500u, 14u) == 21071u && etl_rpm(147500u, 12u) == 24583u && etl_rpm(100u, 0u) == 100u, "14 and 12 magnets");
}

/* ================================================================ the wire, by the millisecond / 10 */
typedef struct { int late; uint8_t dead, wrong; unsigned erpm100; int due; } esc_t;    /* late: 0.1 ms from the frame to the first byte */
static esc_t E[4];
static etl_t L;
static uint32_t T;                              /* 0.1 ms */
static uint8_t  s_talk[4][10];
static int      s_byte[4];                      /* next byte of ESC i, -1 = silent */
static uint8_t  s_rx[64];
static uint32_t s_nrx, s_asked, s_two, s_last_ask;
static unsigned s_wrong, s_collisions;

static void reset(uint8_t used)
{
    memset(E, 0, sizeof E);
    for (int i = 0; i < 4; ++i) { E[i].late = 3; E[i].erpm100 = 100u * (unsigned)(i + 1); E[i].due = -1; s_byte[i] = -1; }
    s_nrx = s_asked = s_two = s_wrong = s_collisions = 0u;
    s_last_ask = 0u;
    etl_init(&L, used);
}

/* one byte takes 0.9 of these steps: here 1, a little slower than the truth */
static void wire(void)
{
    int n = 0;
    uint8_t b = 0xFFu;
    for (int i = 0; i < 4; ++i) {
        if (E[i].due >= 0 && E[i].due-- == 0) {
            pack(s_talk[i], 30 + i, 1600u, 500u, 10u, E[i].erpm100);
            if (E[i].wrong) s_talk[i][4] ^= 0x10u;
            s_byte[i] = 0;
        }
        if (s_byte[i] < 0) continue;
        b &= s_talk[i][s_byte[i]++];            /* open drain: a 0 wins */
        if (s_byte[i] == 10) s_byte[i] = -1;
        n++;
    }
    if (n > 1) s_collisions++;
    if (n && s_nrx < sizeof s_rx) s_rx[s_nrx++] = b;
}

/* a turn of the flight loop every `period`, 21 = 2.1 ms */
static void run(uint32_t steps, uint32_t period)
{
    while (steps--) {
        wire();
        if (T % period == 0u) {
            const uint32_t now = T / 10u;
            etl_feed(&L, s_rx, s_nrx, now);
            s_nrx = 0u;
            const uint8_t m = etl_ask(&L, now);
            if (m) {
                s_asked++;
                s_two += (m & (m - 1u)) != 0u || now - s_last_ask < ETL_SLOT_MS;
                s_last_ask = now;
                for (int i = 0; i < 4; ++i) if ((m & (1u << i)) && !E[i].dead) E[i].due = E[i].late;
            }
            for (uint8_t i = 0; i < 4u; ++i) {
                esc_tlm_t v;
                if (etl_read(&L, i, now, &v)) s_wrong += v.erpm != 100u * E[i].erpm100 || v.temp_c != 30 + i;
            }
        }
        T++;
    }
}
static unsigned known(void) { unsigned n = 0; esc_tlm_t v; for (uint8_t i = 0; i < 4u; ++i) n += etl_read(&L, i, T / 10u, &v); return n; }

static void test_wire(void)
{
    T = 12345u;
    reset(0x0Fu);
    run(20000u, 21u);
    CHECK(known() == 4u && !s_wrong && !s_two && !s_collisions && !L.bad && !L.missed, "four ESCs: %u known, %u wrong, %u missed", known(), s_wrong, (unsigned)L.missed);
    CHECK(L.good >= 300u && L.good <= 400u, "%u answers in 2 s", (unsigned)L.good);

    reset(0x05u);
    run(20000u, 21u);
    CHECK(known() == 2u && L.missed == 0u && !s_wrong, "only the motors of the layout are asked");
    reset(0u);
    run(5000u, 21u);
    CHECK(s_asked == 0u && known() == 0u, "nobody to ask");

    reset(0x0Fu);
    E[2].dead = 1u;
    run(20000u, 21u);
    CHECK(known() == 3u && !s_wrong && L.missed > 50u && L.good > 150u, "one silent: %u known, %u answers", known(), (unsigned)L.good);
    E[2].dead = 0u;
    run(2000u, 21u);
    CHECK(known() == 4u && !s_wrong, "it is back");

    reset(0x0Fu);
    E[1].wrong = 1u;
    run(20000u, 21u);
    CHECK(known() == 3u && !s_wrong && L.bad > 50u, "one with wrong checksums");

    /* late answers: never given to another motor */
    for (int late = 0; late <= 145; ++late) {
        reset(0x0Fu);
        E[1].late = late;
        run(10000u, 21u);
        CHECK(!s_wrong && known() >= 3u, "motor 2 answers after %.1f ms: %u values of another motor, %u known", 0.1 * late, s_wrong, known());
    }
    /* the loop runs at 50 Hz while the IMU restarts */
    reset(0x0Fu);
    run(30000u, 200u);
    CHECK(known() == 4u && !s_wrong && !L.bad, "a slow loop: %u known", known());
    /* the loop stops for a while with a question open */
    run(1u, 1u);
    s_nrx = 0u;
    T += 30000u;
    CHECK(known() == 0u, "old values are no values");
    run(5000u, 21u);
    CHECK(known() == 4u && !s_wrong, "and then again");

    /* noise between the answers is thrown away */
    reset(0x0Fu);
    for (unsigned k = 0; k < 2000u; ++k) { if (!L.asked && s_nrx < 60u) s_rx[s_nrx++] = (uint8_t)(k * 37u); run(10u, 21u); }
    CHECK(known() == 4u && !s_wrong, "noise: %u known", known());
}

static void test_time(void)
{
    uint8_t b[10];
    esc_tlm_t v;
    etl_init(&L, 0x01u);
    uint32_t now = 0xFFFFFFF0u;
    unsigned good = 0u;
    for (unsigned k = 0; k < 100u; ++k, ++now) {
        if (!etl_ask(&L, now)) continue;
        pack(b, 40, 1500u, 0u, 0u, k);
        etl_feed(&L, b, 10u, now + 1u);
        good += etl_read(&L, 0u, now + 1u, &v) && v.erpm == 100u * k;
    }
    CHECK(good >= 19u, "the clock goes through 2^32: %u answers", good);
    CHECK(etl_read(&L, 0u, v.ms + ETL_OLD_MS, &v) && !etl_read(&L, 0u, v.ms + ETL_OLD_MS + 1u, &v), "until 200 ms");
    CHECK(!etl_read(&L, 1u, v.ms, &v) && !etl_read(&L, 4u, v.ms, &v), "never asked, no such channel");
}

/* ================================================================ a motor that does not turn */
static spw_t W;
static spw_in_t I;
static unsigned s_stop, s_hot, s_events;
static void spin_reset(uint8_t n)
{
    spw_reset(&W);
    memset(&I, 0, sizeof I);
    I.n = n;
    I.on = I.known = (uint8_t)((1u << n) - 1u);
    for (uint8_t i = 0; i < n; ++i) { I.v[i].erpm = 60000u; I.v[i].temp_c = 40; }
    s_stop = s_hot = s_events = 0u;
}
/* new values every 20 ms, a step every 2 */
static uint32_t spin(uint32_t ms)
{
    uint32_t first = 0u;
    for (uint32_t t = 2u; t <= ms; t += 2u) {
        if (t % 20u == 0u) for (uint8_t i = 0; i < I.n; ++i) if (I.known & (1u << i)) I.v[i].ms += 20u;
        const spw_news_t r = spw_step(&W, &I, 2u);
        s_stop |= r.stopped; s_hot |= r.hot;
        s_events += (r.stopped != 0u) + (r.hot != 0u);
        if (r.stopped && !first) first = t;
    }
    return first;
}

static void test_spin(void)
{
    spin_reset(4u);
    spin(3000u);
    CHECK(!s_events, "all turn");
    I.v[2].erpm = 0u;
    const uint32_t t = spin(1000u);
    CHECK(s_stop == 0x04u && s_events == 1u && t > 0u && t <= 120u, "motor 3 stops: %x after %u ms, once", s_stop, (unsigned)t);
    I.v[2].erpm = 60000u; spin(500u);
    I.v[2].erpm = 0u; spin(500u);
    CHECK(s_events == 1u, "not again before the next arming");
    spw_reset(&W); spin(1500u);
    CHECK(s_events == 2u, "after it, again");

    spin_reset(4u);
    I.v[0].erpm = 0u;
    CHECK(spin(900u) == 0u && spin(400u) > 0u && s_stop == 0x01u, "it never starts: known a second after the arming");

    spin_reset(4u); spin(1500u);
    for (unsigned k = 0; k < 20u; ++k) { I.v[1].erpm = 0u; spin(60u); I.v[1].erpm = 60000u; spin(20u); }
    CHECK(!s_events, "0 for 60 ms only: not a stop");
    I.v[1].erpm = 4000u; spin(200u);
    CHECK(s_stop == 0x02u, "an ESC that tries to restart a blocked motor");

    spin_reset(4u); spin(1500u);
    for (uint8_t i = 0; i < 4u; ++i) I.v[i].erpm = 200000u;
    I.v[3].erpm = 44700u; spin(1000u);
    CHECK(!s_events, "idle thrust of 5 %% beside full throttle");

    spin_reset(4u); spin(1500u);
    I.known = 0u; spin(2000u);
    CHECK(!s_events, "no telemetry from the whole wire is not a stop");
    I.known = 0x0Fu; spin(100u);
    I.known = 0x0Bu; spin(280u);
    CHECK(!s_events, "one silent, for a moment");
    I.known = 0x0Fu; spin(100u);
    I.known = 0x0Bu; spin(290u);
    CHECK(!s_events, "the time starts again");
    spin(20u);
    CHECK(s_stop == 0x04u && s_events == 1u, "one silent while the others answer: its ESC has stopped (%x)", s_stop);
    spin(1000u);
    CHECK(s_events == 1u, "once");
    spin_reset(4u); I.known = 0x0Bu; spin(4000u);
    CHECK(!s_events, "one that has never answered: it has no telemetry");
    spin_reset(8u);
    for (uint8_t i = 4u; i < 8u; ++i) I.v[i].wire = 1u;
    spin(1500u);
    I.known = 0x0Fu; spin(2000u);
    CHECK(!s_events, "the wire of ESC B breaks, the one of ESC A works");
    I.known = 0x3Fu; spin(2000u);
    CHECK(s_stop == 0xC0u && s_events == 1u, "then two of its motors are back, the others not: %x", s_stop);
    spin_reset(8u);
    for (uint8_t i = 4u; i < 8u; ++i) I.v[i].wire = 1u;
    spin(1500u); I.on = 0x0Fu; I.known = 0x1Fu; spin(2000u);
    CHECK(!s_events, "silent and no thrust asked");
    spin_reset(4u); spin(1500u); I.v[2].erpm = 0u; I.v[2].ms++;
    for (uint32_t k = 0; k < 500u; ++k) (void)spw_step(&W, &I, 2u);     /* the same answer again and again counts once */
    const spw_news_t r = spw_step(&W, &I, 2u);
    CHECK(!r.stopped && W.low[2] == 1u, "an old answer counts once: %u", W.low[2]);

    spin_reset(8u); I.on = 0x0Fu;
    for (uint8_t i = 4u; i < 8u; ++i) I.v[i].erpm = 0u;
    spin(3000u);
    CHECK(!s_events, "no thrust asked, no motor to look for (after the loss of an ESC)");
    I.on = 0xFFu; I.v[4].erpm = I.v[5].erpm = I.v[6].erpm = 60000u; spin(3000u);
    CHECK(s_stop == 0x80u, "motor 8 of 8: %x", s_stop);
    spin_reset(4u);
    for (uint8_t i = 0; i < 4u; ++i) I.v[i].erpm = 0u;
    spin(2000u);
    CHECK(s_stop == 0x0Fu, "none turns: %x", s_stop);

    spin_reset(4u);
    I.v[1].temp_c = 79; spin(500u);
    CHECK(!s_events, "79 degC");
    I.v[1].temp_c = 80; spin(500u);
    I.v[1].temp_c = 75; spin(500u); I.v[1].temp_c = 85; spin(500u);
    CHECK(s_hot == 0x02u && s_events == 1u, "80 degC, told once");
    I.v[1].temp_c = 69; spin(100u); I.v[1].temp_c = 81; spin(100u);
    CHECK(s_events == 2u, "after it has cooled down, again");
}

int main(void)
{
    test_decode();
    test_wire();
    test_time();
    test_spin();
    printf("esc telemetry: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
