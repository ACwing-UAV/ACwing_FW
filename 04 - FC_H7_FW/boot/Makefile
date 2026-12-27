# Bootloader of the STM32H743: MCUboot, shared with the STM32WB55 (../../00 - FC_FW/Boot), on the flash of this chip (ADR 0021)
#   make BOARD=fc_b                 build/fc_b/ACwing_boot_H7.elf .bin with the development key
#   make BOARD=... RELEASE=1        build/<board>_release/ with the release keys (ADR 0025)
#   make BOARD=... KEY=path/pub.c   another file of public keys (absolute path)
BOARD  ?= fc_b
PREFIX ?= arm-none-eabi-
CC      = $(PREFIX)gcc
RELEASE ?= 0
BUILD   = build/$(BOARD)$(if $(filter 1,$(RELEASE)),_release)
ELF     = $(BUILD)/ACwing_boot_H7.elf
FC      = build/fc
$(shell mkdir -p build && ln -sfn "../../../00 - FC_FW" $(FC))
MCB     = $(FC)/Boot/third_party/mcuboot
KEY    ?= $(abspath $(FC))/Boot/keys/$(if $(filter 1,$(RELEASE)),release_pubkeys.c,dev_pubkey.c)
CID    := $(shell python3 board_id.py $(BOARD))
empty  :=
space  := $(empty) $(empty)
LIMIT   = 65536          # of its 128 KB: a warning long before the end

ifeq ($(wildcard ../board/$(BOARD)/board_pins.h),)
$(error BOARD=$(BOARD): no such folder in board/)
endif

BOOTUTIL = boot_record.c bootutil_area.c bootutil_find_key.c bootutil_img_hash.c bootutil_img_security_cnt.c \
           bootutil_loader.c bootutil_misc.c bootutil_public.c caps.c fault_injection_hardening.c \
           image_ecdsa.c image_validate.c loader.c swap_misc.c swap_move.c tlv.c
MCB_SRC  = $(addprefix $(MCB)/boot/bootutil/src/,$(BOOTUTIL)) \
           $(addprefix $(MCB)/ext/tinycrypt/lib/source/,ecc.c ecc_dsa.c sha256.c utils.c ecc_platform_specific.c) \
           $(MCB)/ext/mbedtls-asn1/src/asn1parse.c $(MCB)/ext/mbedtls-asn1/src/platform_util.c $(FC)/Boot/port/flash_map.c
OWN_SRC  = main.c boot_board.c port/slot_flash.c ../bsp/flash_h7.c ../bsp/iwdg.c ../bsp/pins.c
OBJ      = $(patsubst $(FC)/%.c,$(BUILD)/fc/%.o,$(MCB_SRC)) $(patsubst %.c,$(BUILD)/own/%.o,$(notdir $(OWN_SRC))) \
           $(BUILD)/system.o $(BUILD)/startup.o

INC   = -Iport -I../app -I../bsp -I../board/$(BOARD) -I$(FC)/Boot/port -I$(MCB)/boot/bootutil/include -I$(MCB)/boot/bootutil/src \
        -I$(MCB)/ext/tinycrypt/lib/include -I$(MCB)/ext/mbedtls-asn1/include -I../vendor/cmsis_device_h7/Include -I$(FC)/Drivers/CMSIS/Include
MCU   = -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
CFLAGS = $(MCU) -std=gnu11 -Os -g3 -Wall -ffunction-sections -fdata-sections -MMD -MP -DSTM32H743xx \
         -DKEY_C='"$(KEY)"' -DBOARD_CID='$(CID)' -DACW_LAYOUT_FILE='"boot_layout.h"' -DBOOT_FEED=boot_feed \
         -DMBEDTLS_CONFIG_FILE='"mbedtls/mbedtls_config.h"' $(INC)
LDFLAGS = $(MCU) -T../STM32H743xI.ld -Wl,--defsym=_flash_start=0x08000000,--defsym=_flash_size=128K,--defsym=_main_stack=16K \
          --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=$(ELF:.elf=.map) -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments

ifeq ($(wildcard $(subst $(space),\ ,$(KEY))),)
$(error no file $(KEY). The release keys are made once: 04 - FC_H7_FW/release/keys.py)
endif

all: $(ELF:.elf=.bin)
# another key file: built again, the object of the other one must not stay
$(BUILD)/key.txt: FORCE
	@mkdir -p $(@D); echo '$(KEY)' | cmp -s - $@ || echo '$(KEY)' > $@
FORCE:
$(BUILD)/own/boot_board.o: $(BUILD)/key.txt
$(BUILD)/fc/%.o: $(FC)/%.c Makefile
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) -Wno-unused-function -c $< -o $@
vpath %.c . port ../bsp
$(BUILD)/own/%.o: %.c Makefile board_id.py
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) -Wextra -Wno-unused-parameter -Werror -c $< -o $@
$(BUILD)/system.o: ../vendor/cmsis_device_h7/Source/system_stm32h7xx.c Makefile
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) -c $< -o $@
$(BUILD)/startup.o: ../vendor/cmsis_device_h7/Source/startup_stm32h743xx.s Makefile
	@mkdir -p $(@D)
	@$(CC) $(MCU) -c $< -o $@
$(ELF): $(OBJ) ../STM32H743xI.ld
	@echo "== bootloader, $(BOARD)"
	@$(CC) $(OBJ) $(LDFLAGS) -o $@
$(ELF:.elf=.bin): $(ELF)
	@$(PREFIX)objcopy -O binary $< $@
	@s=$$(stat -c %s $@); echo "bootloader $$s B (limit $(LIMIT))"; test $$s -le $(LIMIT) || { rm $@; exit 1; }
clean:
	rm -rf build
-include $(OBJ:.o=.d)
.PHONY: all clean
