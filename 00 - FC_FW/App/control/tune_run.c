/**
 * @file  tune_run.c
 * @brief see tune_run.h
 */
#include "tune_run.h"
#include "spsc.h"
#include <string.h>

/* IDLE and RUN and NEWS: the ImuTask. SUMS: the AppTask */
enum { IDLE = 0, RUN, SUMS, NEWS };

static volatile uint8_t s_state;
static tune_sig_t  s_sig;
static uint32_t    s_steps, s_limit;
static float       s_time;                   /* s, of all the steps */
static tune_news_t s_news;

static void hand_over(uint8_t state) { SPSC_BARRIER(); s_state = state; }

uint8_t tune_run_on(void)   { return (uint8_t)(s_state == RUN); }
uint8_t tune_run_free(void) { return (uint8_t)(s_state == IDLE); }

uint8_t tune_run_start(uint8_t axis, float amp)
{
    if (!tune_run_free() || axis > 2u) return 0u;
    float a[3] = { 0.0f, 0.0f, 0.0f };
    a[axis] = amp;
    tune_sig_start(&s_sig, a, TUNE_MAX_PER);
    memset(&s_news, 0, sizeof s_news);
    s_news.axis = axis;
    s_steps = s_limit = 0u;
    s_time = 0.0f;
    s_state = RUN;
    return 1u;
}

void tune_run_stop(void) { if (s_state == RUN) s_state = IDLE; }

void tune_run_step(float torque[3], const float gyro[3], float dt)
{
    if (s_state != RUN) return;
    float add[3];
    tune_sig_next(&s_sig, add);
    for (int i = 0; i < 3; ++i) torque[i] += add[i];
    s_steps++;
    s_time += dt;
    if (tune_sig_take(&s_sig, torque, gyro)) hand_over(SUMS);
}

void tune_run_limit(uint8_t at_limit) { if (s_state == RUN && at_limit) s_limit++; }

void tune_run_calculate(void)
{
    if (s_state != SUMS) return;
    SPSC_BARRIER();
    const float rate = s_time > 0.0f ? (float)s_steps / s_time : 0.0f;      /* the sensor has its own clock */
    s_news.result = tune_axis(&s_sig, s_news.axis, rate, (float)s_limit / (float)s_steps, &s_news.model, &s_news.err);
    hand_over(NEWS);
}

uint8_t tune_run_news(tune_news_t *n)
{
    if (s_state != NEWS) return 0u;
    SPSC_BARRIER();
    *n = s_news;
    s_state = IDLE;
    return 1u;
}
