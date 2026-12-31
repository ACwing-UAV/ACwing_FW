/**
 * @file  board_temp.c
 * @brief See board_temp.h.
 */
#include "board_temp.h"
#include <math.h>
#include <string.h>

static uint8_t good(float degc) { return (uint8_t)(degc >= BTEMP_MIN_C && degc <= BTEMP_MAX_C); }      /* NAN: no */

void btemp_init(btemp_t *t)
{
    memset(t, 0, sizeof *t);
    t->imu[0] = t->imu[1] = t->baro = NAN;
}

float btemp_baro(btemp_t *t, float pa, float degc, float co)
{
    t->raw_pa = pa;
    if (good(degc)) {
        if (good(t->baro)) t->corr_pa += co * (degc - t->baro);
        t->baro = degc;
    }
    return pa - t->corr_pa;
}

void btemp_imu(btemp_t *t, uint8_t which, uint8_t ok, float degc)
{
    t->imu[which & 1u] = ok && good(degc) ? degc : NAN;
}

float btemp_shown(const btemp_t *t)
{
    return good(t->imu[0]) ? t->imu[0] : good(t->baro) ? t->baro : 0.0f;
}
