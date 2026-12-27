/**
 * @file  boot_slot.c
 * @brief Confirmation of an update (see boot_slot.h). The format is MCUboot's: its own bootutil_public.c writes it.
 */
#if MCUBOOT
#include "boot_slot.h"
#include "bootutil/bootutil_public.h"
#include "slot_flash.h"

int boot_slot_confirm(void)
{
    acw_flash_set_ops(&g_slot_flash);
    return boot_set_confirmed();
}
#endif
