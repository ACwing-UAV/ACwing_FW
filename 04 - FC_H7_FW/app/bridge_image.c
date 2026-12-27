/**
 * @file  bridge_image.c
 */
#include "bridge_image.h"
#include "bridge_version.h"         /* of 05 - BRIDGE_FW */

/* BRIDGE_BIN: path of the file, from the Makefile */
__asm__(".section .rodata.bridge_bin,\"a\"\n"
        ".balign 4\n"
        "bridge_bin: .incbin \"" BRIDGE_BIN "\"\n"
        "bridge_bin_end:\n"
        ".balign 4\n"
        "bridge_bin_len: .word bridge_bin_end - bridge_bin\n"
        ".previous\n");
extern const uint8_t  bridge_bin[];
extern const uint32_t bridge_bin_len;

const brl_image_t *bridge_image(void)
{
    static brl_image_t i;
    i = (brl_image_t){ bridge_bin, bridge_bin_len, { BR_FW_MAJOR, BR_FW_MINOR, BR_FW_PATCH } };
    return &i;
}
