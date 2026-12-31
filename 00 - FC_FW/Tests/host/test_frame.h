/* The frame of the simulations. A drone without a profile does not arm (control/frame.h). */
#ifndef TEST_FRAME_H
#define TEST_FRAME_H
#include "frame.h"
#include "params.h"
static inline void test_frame_b1(void)
{
    uint8_t why, n;
    (void)params_set(110, (float)FRAME_B1, &why);
    const frame_param_t *v = frame_values(FRAME_B1, &n);
    for (unsigned i = 0; i < n; ++i) (void)params_set(g_param_def[v[i].param].id, v[i].value, &why);
}
/* the light 1S vehicle that most simulations are tuned on (theory/vehicle-model.md): a custom frame */
static inline void test_frame(void)
{
    static const struct { uint8_t param; float value; } k[] = {
        { P_FRAME, (float)FRAME_CUSTOM }, { P_HOVER_THR, 0.51f }, { P_THR_CURVE, 1.0f }, { P_MOTOR_MAX, 1.0f }, { P_BATT_CELLS, 1.0f } };
    uint8_t why;
    for (unsigned i = 0; i < sizeof k / sizeof *k; ++i) (void)params_set(g_param_def[k[i].param].id, k[i].value, &why);
}
#endif
