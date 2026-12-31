/**
 * @file  clampf.h
 * @brief v between lo and hi. A NaN stays a NaN: who can receive one checks it before.
 */
#ifndef CLAMPF_H
#define CLAMPF_H

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

#endif /* CLAMPF_H */
