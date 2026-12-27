/**
 * @file  mcuboot_config.h
 * @brief MCUboot on the STM32H743 (ADR 0021). The one of the STM32WB55 is in ../00 - FC_FW/Boot/port.
 */
#ifndef __MCUBOOT_CONFIG_H__
#define __MCUBOOT_CONFIG_H__

#define MCUBOOT_SIGN_EC256                  /* ECDSA P-256, imgtool -k <key.pem> */
#define MCUBOOT_USE_TINYCRYPT
#define MCUBOOT_SWAP_USING_MOVE 1           /* test boot, confirm, revert; no scratch area */
#define MCUBOOT_VALIDATE_PRIMARY_SLOT       /* the running image is checked at every start */
#define MCUBOOT_USE_FLASH_AREA_GET_SECTORS
#define MCUBOOT_MAX_IMG_SECTORS 8           /* slot 0 has 7 */
#define MCUBOOT_BOOT_MAX_ALIGN  32          /* a flash word: every flag of the swap state has its own */
#define MCUBOOT_IMAGE_NUMBER    1
#define MCUBOOT_UUID_CID                    /* only images made for this board (boot_board.c) */

/* no logging; assert stops in a loop (mcuboot_assert.h) */
#define MCUBOOT_HAVE_ASSERT_H
#ifdef BOOT_FEED
void BOOT_FEED(void);                       /* main.c: watchdog and LED */
#define MCUBOOT_WATCHDOG_FEED() BOOT_FEED()
#else
#define MCUBOOT_WATCHDOG_FEED() do { } while (0)
#endif
#define MCUBOOT_CPU_IDLE()      do { } while (0)

#endif /* __MCUBOOT_CONFIG_H__ */
