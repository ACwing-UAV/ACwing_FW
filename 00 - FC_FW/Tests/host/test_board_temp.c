/*
 * Temperatures of the board and drift of the barometer (app/board_temp.c), with the real altitude filter behind it.
 */
#include "board_temp.h"
#include "alt_est.h"
#include <math.h>
#include <stdio.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* still drone without ToF, five minutes: the board warms up by 20 degC and the part drifts by `real` Pa/degC. co: the value
 * set, from `from_s` on. Returns the error of the height; jump: largest step of the pressure between two samples */
static float warm_up(float real, float co, float from_s, float *jump)
{
    btemp_t t;
    alt_est_t a;
    alt_est_cfg_t c;
    btemp_init(&t);
    alt_est_default_cfg(&c);
    alt_est_init(&a, &c);
    float last = 0.0f;
    *jump = 0.0f;
    for (int k = 0; k < 300 * 50; ++k) {
        const float s = (float)k / 50.0f, degc = 25.0f + 20.0f * (1.0f - expf(-s / 60.0f));
        const float pa = btemp_baro(&t, 100000.0f + real * (degc - 25.0f), degc, s >= from_s ? co : 0.0f);
        if (k && fabsf(pa - last) > *jump) *jump = fabsf(pa - last);
        last = pa;
        alt_est_predict(&a, 0.0f, 0.02f);
        alt_est_baro(&a, pa);
    }
    return alt_est_h(&a);
}

static void test_drift(void)
{
    float jump;
    const float bare = warm_up(0.45f, 0.0f, 0.0f, &jump);
    CHECK(bare < -0.6f && bare > -0.9f, "without the correction the height drifts by %.2f m", (double)bare);
    CHECK(fabsf(warm_up(0.45f, 0.45f, 0.0f, &jump)) < 0.03f, "with the value of this part it stays");
    CHECK(fabsf(warm_up(-0.45f, -0.45f, 0.0f, &jump)) < 0.03f, "and for a part that drifts the other way");
    CHECK(warm_up(-0.45f, 0.45f, 0.0f, &jump) > 1.2f, "the sign of another part doubles the error: no fixed value");
    (void)warm_up(0.45f, 1.0f, 60.0f, &jump);
    CHECK(jump < 0.02f, "a value set on a warm board makes no step (%.3f Pa)", (double)jump);
}

static void test_values(void)
{
    btemp_t t;
    btemp_init(&t);
    CHECK(isnan(t.imu[0]) && isnan(t.imu[1]) && isnan(t.baro) && btemp_shown(&t) == 0.0f, "nothing known at the start");
    CHECK(btemp_baro(&t, 100000.0f, NAN, 0.45f) == 100000.0f, "no temperature, no correction");
    CHECK(btemp_baro(&t, 100000.0f, 25.0f, 0.45f) == 100000.0f && btemp_shown(&t) == 25.0f, "the first one is the reference");
    CHECK(btemp_baro(&t, 100000.0f, 200.0f, 0.45f) == 100000.0f && t.baro == 25.0f, "out of range: left out");
    CHECK(fabsf(btemp_baro(&t, 100000.0f, 35.0f, 0.45f) - 99995.5f) < 0.01f && t.raw_pa == 100000.0f, "10 degC, 4.5 Pa");
    btemp_imu(&t, 0u, 1u, 41.0f);
    btemp_imu(&t, 1u, 1u, 43.0f);
    CHECK(btemp_shown(&t) == 41.0f && t.imu[1] == 43.0f, "the IMU is the one shown");
    btemp_imu(&t, 0u, 0u, 41.0f);
    CHECK(isnan(t.imu[0]) && btemp_shown(&t) == 35.0f, "a failed read is not an old value");
}

int main(void)
{
    test_values();
    test_drift();
    printf("board temperature: %d checks, %d failed\n", s_pass + s_fail, s_fail);
    return s_fail != 0;
}
