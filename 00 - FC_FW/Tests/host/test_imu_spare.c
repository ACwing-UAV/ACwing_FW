/**
 * @file  test_imu_spare.c
 * @brief Second IMU (imu_spare.c): takeover, comparison, learnt difference. The whole loop with two sensors is tested in
 *        04 - FC_H7_FW/Tests/test_motors.c.
 */
#include "imu_spare.h"
#include "proto_v2.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int n_check, n_fail;
#define CHECK(c, ...) do { n_check++; if (!(c)) { n_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static isp_t s;
static uint32_t t, k;
static uint8_t armed;
static float G[2][3], A[2][3];               /* what the two measure */
static uint8_t off[2], stuck[2];
static unsigned n_news[5];

/* 1 kHz, one sample of each kind per ms, with 1 LSB of noise unless stuck */
static void ms(uint32_t n)
{
    while (n--) {
        t++; k++;
        for (uint8_t i = 0; i < 2u; ++i) {
            if (off[i]) continue;
            const float e = stuck[i] ? 0.0f : (float)(k % 3u) - 1.0f;
            const float g[3] = { G[i][0] + 0.0024f * e, G[i][1], G[i][2] }, a[3] = { A[i][0], A[i][1], A[i][2] + 0.0005f * e };
            isp_sample(&s, i, 0u, g, t);
            isp_sample(&s, i, 1u, a, t);
        }
        const uint8_t r = isp_step(&s, t, armed);
        if (r < 5u) n_news[r]++; else CHECK(0, "news %u", r);
    }
}
static void begin(uint32_t t0, uint8_t have, uint8_t up)
{
    memset(G, 0, sizeof G); memset(A, 0, sizeof A); memset(n_news, 0, sizeof n_news);
    memset(off, 0, sizeof off); memset(stuck, 0, sizeof stuck);
    A[0][2] = A[1][2] = 1.0f;
    off[1] = !up;
    armed = 0u; t = t0;
    isp_init(&s, have, up, t);
}

static void test_takeover(void)
{
    static const uint32_t start[] = { 0u, 1000u, 0xFFFFFF80u };           /* also across the wrap of the clock */
    for (unsigned i = 0; i < 3u; ++i) {
        begin(start[i], 1u, 1u); ms(300u);
        CHECK(!isp_wanted(&s, t, 1u), "both good");
        off[0] = 1u; ms(ISP_SILENT_MS - 1u);
        CHECK(!isp_wanted(&s, t, 1u), "9 ms: not yet");
        ms(1u);
        CHECK(isp_wanted(&s, t, 1u) && !isp_wanted(&s, t, 0u), "10 ms: only armed");
        isp_take(&s);
        CHECK(isp_note(&s) == ISP_NOTE_USED && !isp_wanted(&s, t, 1u), "once");
        off[0] = 0u; ms(2000u);
        CHECK(s.flying && isp_note(&s) == ISP_NOTE_USED, "no way back");
        isp_leave(&s); off[0] = 1u; ms(100u);
        CHECK(!s.flying && isp_note(&s) == ISP_NOTE_USED && !isp_wanted(&s, t, 1u), "never again in this run");
    }
    begin(0u, 1u, 1u); ms(300u);
    stuck[0] = 1u; ms(ISP_FROZEN);
    CHECK(!isp_wanted(&s, t, 1u), "24 equal samples are 23 repetitions");
    ms(1u); CHECK(isp_wanted(&s, t, 1u), "frozen");
    stuck[1] = 1u; ms(30u); CHECK(!isp_wanted(&s, t, 1u), "both frozen: the spare is not better");
    begin(0u, 0u, 1u); off[0] = 1u; ms(500u);
    CHECK(!isp_wanted(&s, t, 1u) && isp_note(&s) == 0u && !n_news[2], "a board with one IMU");
}

static void test_up(void)
{
    begin(0u, 1u, 0u); ms(500u);
    CHECK(isp_note(&s) == ISP_NOTE_NO_SPARE && n_news[0] == 500u, "missing from the start: the check says it, no event");
    off[1] = 0u; ms(200u);
    CHECK(isp_note(&s) == 0u && n_news[PV2_IMU2_GOOD] == 1u, "came");
    off[1] = 1u; ms(ISP_DOWN_MS + ISP_WINDOW_MS);
    CHECK(isp_note(&s) == ISP_NOTE_NO_SPARE && n_news[PV2_IMU2_STOPPED] == 1u, "stopped");
}

static void test_compare(void)
{
    /* { gyro, accelerometer, armed, differs } */
    const struct { float g, a; uint8_t armed, bad; } c[] = {
        { 0.08f, 0.0f, 0u, 0u }, { 0.095f, 0.0f, 0u, 1u }, { 0.0f, 0.14f, 0u, 0u }, { 0.0f, 0.16f, 0u, 1u },
        { 0.16f, 0.0f, 1u, 0u }, { 0.19f, 0.0f, 1u, 1u },  { 0.0f, 0.39f, 1u, 0u }, { 0.0f, 0.41f, 1u, 1u },
        { NAN, 0.0f, 0u, 1u },   { 0.0f, NAN, 1u, 1u } };
    for (unsigned i = 0; i < sizeof c / sizeof c[0]; ++i) {
        begin(0u, 1u, 1u); armed = c[i].armed;
        G[1][1] = c[i].g; A[1][0] = c[i].a; ms(1000u);
        CHECK(s.differ == c[i].bad && n_news[PV2_IMU2_DIFFER] == c[i].bad, "case %u: %u", i, s.differ);
        CHECK(isfinite(s.add[0][1]) && isfinite(s.add[1][0]), "case %u: nothing wrong learnt", i);
    }
    begin(0u, 1u, 1u); ms(1000u); G[1][1] = 1.0f; ms(400u);
    CHECK(!s.differ, "four windows are not enough");
    G[1][1] = 0.0f; ms(100u); G[1][1] = 1.0f; ms(400u); CHECK(!s.differ, "not in a row");
    ms(300u); CHECK(s.differ, "in a row");
    G[1][1] = 0.0f; ms(400u); CHECK(s.differ, "nor to agree again"); ms(300u);
    CHECK(!s.differ && n_news[PV2_IMU2_GOOD] == 1u, "agree again");
    /* fast turn: the scale errors are not a fault; one that turns alone is */
    begin(0u, 1u, 1u); G[0][2] = 10.0f; G[1][2] = 10.3f; ms(1500u); CHECK(!s.differ, "3 %% at 573 deg/s");
    G[0][2] = 0.0f; ms(1000u); CHECK(s.differ, "only one turns");
}

static void test_learn(void)
{
    begin(0u, 1u, 1u);
    G[1][0] = 0.03f; A[1][2] = 1.05f; ms(3000u);
    float g[3] = { 0.5f, 0.0f, 0.0f }, a[3] = { 0.0f, 0.0f, 1.05f };
    isp_correct(&s, 0u, g); isp_correct(&s, 1u, a);
    CHECK(fabsf(g[0] - 0.47f) < 2e-4f && fabsf(a[2] - 1.0f) < 2e-4f, "as the first: %.4f %.4f", (double)g[0], (double)a[2]);
    A[1][2] = 1.5f; ms(3000u);
    CHECK(s.differ && fabsf(s.add[1][2] + 0.05f) < 0.05f, "a wrong sensor is not learnt: %.3f", (double)s.add[1][2]);
    A[1][2] = 1.05f; ms(1000u);
    isp_forget(&s); G[1][0] = -0.03f; ms(200u);
    CHECK(s.learnt <= 2u && fabsf(s.add[0][0] - 0.03f) < 1e-3f, "from the start after a new calibration: %.4f", (double)s.add[0][0]);
}

int main(void)
{
    test_takeover();
    test_up();
    test_compare();
    test_learn();
    printf("imu_spare: %d checks, %d failed\n", n_check, n_fail);
    return n_fail != 0;
}
