/**
 * @file  boot_slot.c
 * @brief The slots of MCUboot from the application (see boot_slot.h). Format and checks are MCUboot's own code.
 */
#if MCUBOOT
#include "boot_slot.h"
#include "bootutil/bootutil_public.h"
#include "bootutil/fault_injection_hardening.h"
#include "bootutil/image.h"
#include "flash_map.h"
#include "flash_map_backend/flash_map_backend.h"
#include "slot_flash.h"
#include "sysflash/sysflash.h"
#include <string.h>

/* MCUboot computes it from the state of its loader, which is not here. Tests/check_flash_map.py: the same number */
struct boot_loader_state;
int app_max_size(struct boot_loader_state *state);
int app_max_size(struct boot_loader_state *state) { (void)state; return (int)MAP_IMAGE_MAX; }

static const uint8_t k_board[16] = { BOARD_CID };

void boot_slot_init(void) { acw_flash_set_ops(&g_slot_flash); }

int boot_slot_confirm(void) { return boot_set_confirmed(); }
int boot_slot_request(void) { return boot_set_pending(0); }

uint8_t boot_slot_trial(void)
{
    const struct flash_area *fa;
    struct boot_swap_state st;
    if (flash_area_open(FLASH_AREA_IMAGE_0_PRIMARY, &fa) != 0 || boot_read_swap_state(fa, &st) != 0) return 0u;
    return (uint8_t)(st.magic == BOOT_MAGIC_GOOD && st.image_ok == BOOT_FLAG_UNSET);
}

static const struct flash_area *slot(uint8_t area, struct image_header *h)
{
    const struct flash_area *fa;
    if (flash_area_open(area, &fa) != 0 || flash_area_read(fa, 0u, h, sizeof *h) != 0) return NULL;
    return (h->ih_magic == IMAGE_MAGIC && h->ih_hdr_size == MAP_IMAGE_HEADER) ? fa : NULL;
}

int boot_slot_check(void)
{
    static uint8_t tmp[256];
    struct image_header h;
    const struct flash_area *fa = slot(FLASH_AREA_IMAGE_0_SECONDARY, &h);
    if (!fa) return -1;
    FIH_DECLARE(rc, FIH_FAILURE);
    FIH_CALL(bootutil_img_validate, rc, NULL, &h, fa, tmp, sizeof tmp, NULL, 0, NULL);
    return FIH_EQ(rc, FIH_SUCCESS) ? 0 : -1;
}

void boot_slot_id(uint8_t id[8])
{
    struct image_header h;
    struct image_tlv_iter it;
    uint32_t off;
    uint16_t len;
    memset(id, 0, 8u);
    const struct flash_area *fa = slot(FLASH_AREA_IMAGE_0_PRIMARY, &h);
    if (!fa || bootutil_tlv_iter_begin(&it, &h, fa, IMAGE_TLV_SHA256, false) != 0) return;
    if (bootutil_tlv_iter_next(&it, &off, &len, NULL) == 0 && len == 32u) (void)flash_area_read(fa, off, id, 8u);
}

uint32_t boot_slot_board(void)
{
    uint32_t b;
    memcpy(&b, k_board, sizeof b);
    return b;
}
#endif
