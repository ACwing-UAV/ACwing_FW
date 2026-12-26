/* The frame of the simulations: brushed bench profile (control/frame.h). A drone without a profile does not arm. */
#ifndef TEST_FRAME_H
#define TEST_FRAME_H
#include "frame.h"
#include "params.h"
#include <stddef.h>
static inline void test_frame(uint8_t frame)
{
    uint8_t why;
    (void)params_set(110, (float)frame, &why);
    const frame_param_t *v = frame_values(frame);
    for (unsigned i = 0; v != NULL && i < FRAME_N_PARAMS; ++i) (void)params_set(g_param_def[v[i].param].id, v[i].value, &why);
}
#endif
