/**
 * @file  flow_image.c
 */
#include "flow_image.h"

/* FLOW_BIN: path of the file, from the Makefile */
__asm__(".section .rodata.flow_bin,\"a\"\n"
        ".balign 4\n"
        "flow_bin: .incbin \"" FLOW_BIN "\"\n"
        "flow_bin_end:\n"
        ".balign 4\n"
        "flow_bin_len: .word flow_bin_end - flow_bin\n"
        ".previous\n");
extern const uint8_t  flow_bin[];
extern const uint32_t flow_bin_len;

const flow_image_t *flow_image(void)
{
    static flow_image_t i;
    i = (flow_image_t){ flow_bin, flow_bin_len };
    return &i;
}
