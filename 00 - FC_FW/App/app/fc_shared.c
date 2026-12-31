/**
 * @file  fc_shared.c
 */
#include "fc_shared.h"
#include "latest.h"

volatile uint8_t g_fsh_cal_want;

LATEST_DEFINE(s_est, fsh_est_t);

SPSC_DEFINE(s_calq, cal_sample_t, 32u);
SPSC_DEFINE(s_appq, fsh_apply_t, 4u);

void fsh_reset(void)
{
    latest_reset(&s_est);
    g_fsh_cal_want = 0u;
    spsc_reset(&s_calq);
    spsc_reset(&s_appq);
}

void fsh_est_write(const fsh_est_t *s) { latest_put(&s_est, s); }

void fsh_est_read(fsh_est_t *out)      { (void)latest_get(&s_est, out); }

int fsh_cal_push(const cal_sample_t *s) { return spsc_push(&s_calq, s); }
int fsh_cal_pop(cal_sample_t *s)        { return spsc_pop(&s_calq, s); }

int fsh_apply_post(uint8_t type, const cal_set_t *set)
{
    fsh_apply_t a;
    a.type = type;
    a.set  = *set;
    return spsc_push(&s_appq, &a);
}

int fsh_apply_take(fsh_apply_t *a) { return spsc_pop(&s_appq, a); }
