/**
 * @file  declination.c
 */
#include "declination.h"
#include "declination_table.h"
#include <math.h>

#define DEG2RAD 0.017453292519943295f

/* two neighbours may be on the two sides of +-180 deg */
static float between(float a, float b, float t)
{
    float d = b - a;
    if (d > 1800.0f) d -= 3600.0f; else if (d < -1800.0f) d += 3600.0f;
    return a + t * d;
}

float declination(float lat, float lon)
{
    const float top = (float)DECL_LAT;
    lat = lat < -top ? -top : (lat > top ? top : lat);
    const float y = (lat + top) / (float)DECL_STEP;
    float x = (lon + 180.0f) / (float)DECL_STEP;
    x -= (float)DECL_COLS * floorf(x / (float)DECL_COLS);
    int r = (int)y, c = (int)x;
    if (r > DECL_ROWS - 2) r = DECL_ROWS - 2;
    if (c > DECL_COLS - 1) c = DECL_COLS - 1;
    const float ty = y - (float)r, tx = x - (float)c;
    const int c1 = (c + 1) % DECL_COLS;
    const float lo = between((float)k_decl[r][c],     (float)k_decl[r][c1],     tx);
    const float hi = between((float)k_decl[r + 1][c], (float)k_decl[r + 1][c1], tx);
    return 0.1f * DEG2RAD * between(lo, hi, ty);
}
