/**
 * @file  boot_board.c
 * @brief Which images this bootloader accepts: signed with the key, and made for this board.
 *
 * The flight board and the NUCLEO have the same chip and different pins: the image of one, on the other, drives the wrong
 * ones. The Makefile signs each image with the name of its board (imgtool --cid) and gives the same number here.
 */
#include "bootutil/fault_injection_hardening.h"
#include "bootutil/mcuboot_uuid.h"
#include "bootutil_priv.h"
#include "key_table.h"

static const struct image_uuid s_board = { { BOARD_CID } };

fih_ret boot_uuid_init(void) { return FIH_SUCCESS; }

fih_ret boot_uuid_cid_match(uint32_t image_id, const struct image_uuid *cid)
{
    (void)image_id;
    FIH_DECLARE(rc, FIH_FAILURE);
    FIH_CALL(boot_fih_memequal, rc, cid, &s_board, sizeof s_board);
    FIH_RET(rc);
}
