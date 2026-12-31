# ACwing FC firmware for the STM32H743 (it does not fly yet)
#   make BOARD=nucleo_h743      build/nucleo_h743/ACwing_FC_H7.elf .bin, with the FLASH and RAM report
#   make BOARD=fc_a             the flight board (default)
#   make IMU_ODR=960 ...        IMU samples at 960 or 1920 Hz (app/imu_app.h). Flight board 1920, NUCLEO 960; the other one has its own folder in build/
#   make BOARD=... REPLAY=1     every call of the attitude filter to the PC over USB, for the comparison with MATLAB; REPLAY=2: without
#                               our extensions of the filter (03 - Docs/tools/validation.md)
#   make BOARD=... FLASH_TEST=1 the same with the test of the configuration flash at every start: IT ERASES THE CONFIGURATION
#   make check                  pin table against the hardware pin map, flash map, both boards, shared code, host tests
#   make BOARD=... MOTORS_ENABLE=1  DShot outputs on, it can arm: BENCH ONLY, PROPELLERS OFF (app/with_motors.h)
#   make BOARD=nucleo_h743 BATT_ENABLE=1  battery monitor on the NUCLEO: only with the divider wired (README.md)
#   make BOARD=... MCUBOOT=1    the image for the bootloader, signed (needs imgtool): ACwing_FC_H7.signed.bin
#   make boot BOARD=...         the bootloader (boot/, ADR 0021)
#   make release                the files of a release for the flight board, with the release keys, still to be signed (release/, ADR 0025)
#   make flash BOARD=...        STM32CubeProgrammer CLI over SWD. With MCUBOOT=1: bootloader and signed image
BOARD  ?= fc_a
PREFIX ?= arm-none-eabi-
CC      = $(PREFIX)gcc
# 1920 on the flight board: the two samples of a step average the vibration near 960 Hz, which would fold onto 0-90 Hz
ODR_OF_BOARD = $(if $(filter fc_a,$(BOARD)),1920,960)
IMU_ODR ?= $(ODR_OF_BOARD)
FLASH_TEST ?= 0
REPLAY ?= 0
MOTORS_ENABLE ?= 0
MCUBOOT ?= 0
RELEASE ?= 0
# battery monitor: always on the flight board; on the NUCLEO only with a divider wired, or it reads open pins
BATT_ENABLE ?= $(if $(filter fc_a,$(BOARD)),1,0)
comma = ,
BUILD   = build/$(BOARD)$(if $(filter-out $(ODR_OF_BOARD),$(IMU_ODR)),_$(IMU_ODR))$(if $(filter 1,$(FLASH_TEST)),_flashtest)$(if $(filter-out 0,$(REPLAY)),_replay$(REPLAY))$(if $(filter 1,$(MOTORS_ENABLE)),_motors)$(if $(filter nucleo_h7431,$(BOARD)$(BATT_ENABLE)),_batt)$(if $(filter 1,$(MCUBOOT)),_boot)$(if $(filter 1,$(RELEASE)),_release)
ELF     = $(BUILD)/ACwing_FC_H7.elf

# The shared code. The folder names have spaces, which make cannot handle: a link without spaces inside build/
FC      = build/fc
FCDIR   = ../../00 - FC_FW
APP     = $(FC)/App
RTOS    = $(FC)/Middlewares/Third_Party/FreeRTOS/Source
$(shell mkdir -p build && ln -sfn "$(FCDIR)" $(FC))

ifeq ($(wildcard board/$(BOARD)/board_pins.h),)
$(error BOARD=$(BOARD): no such folder in board/)
endif
ifeq ($(filter 0 1,$(MOTORS_ENABLE)),)
$(error MOTORS_ENABLE: 0 or 1)
endif
ifeq ($(filter 00 01 10 20,$(REPLAY)$(MOTORS_ENABLE)),)
$(error REPLAY: 0, 1 or 2, and only without motors)
endif
ifeq ($(filter 0 1,$(MCUBOOT)),)
$(error MCUBOOT: 0 or 1)
endif
ifeq ($(filter fc_a1 nucleo_h7430 nucleo_h7431,$(BOARD)$(BATT_ENABLE)),)
$(error BATT_ENABLE: 0 or 1, and always 1 on the flight board)
endif

# App/ without: the USB files (USB_SRC below) and the empty (weak) control functions: the linker would take them from the library and leave out the real ones of ctrl_loop.c. With the motors on,
# app/motor_out.c takes the place of the empty motors.c
APP_DIRS := $(shell find -L $(APP) -type d -not -path '*/bsp*' -not -path '*/st_usb*')
APP_SRC  := $(filter-out %/control_hooks.c $(if $(filter 1,$(MOTORS_ENABLE)),%/motors.c),$(sort $(foreach d,$(APP_DIRS),$(wildcard $(d)/*.c))))
# USB: the device of App/bsp, ST's library, ST's driver for this chip
USB_SRC   = $(addprefix $(APP)/,bsp/usb_cdc.c bsp/usb/usbd_desc.c bsp/usb/usbd_glue.c third_party/st_usb/Core/Src/usbd_core.c \
              third_party/st_usb/Core/Src/usbd_ctlreq.c third_party/st_usb/Core/Src/usbd_ioreq.c third_party/st_usb/Class/CDC/Src/usbd_cdc.c) \
            $(addprefix vendor/st_hal_pcd/Src/,stm32h7xx_hal_pcd.c stm32h7xx_hal_pcd_ex.c stm32h7xx_ll_usb.c)
OWN_SRC   = $(filter-out $(if $(filter 1,$(MOTORS_ENABLE)),app/no_arm.c,app/motor_out.c app/with_motors.c) $(if $(filter 1,$(MCUBOOT)),,bsp/boot_slot.c app/fw_board.c),$(wildcard app/*.c bsp/*.c)) \
            $(if $(filter 1,$(MCUBOOT)),boot/port/slot_flash.c boot/boot_board.c)
# the image for the bootloader: linked after it and after the header of MCUboot, which writes the confirmation (boot_slot.c)
BOOTDIR   = $(FC)/Boot
BOOT_FLAGS = -DUSER_VECT_TAB_ADDRESS -DVECT_TAB_OFFSET=0x20400 -DACW_LAYOUT_FILE='"boot_layout.h"' -Iboot/port -I$(BOOTDIR)/port \
            -I$(MCB)/boot/bootutil/include -I$(MCB)/boot/bootutil/src -I$(MCB)/ext/tinycrypt/lib/include -I$(MCB)/ext/mbedtls-asn1/include \
            -DMBEDTLS_CONFIG_FILE='"mbedtls/mbedtls_config.h"' -DKEY_C='"$(KEY)"' -DBOARD_CID='$(shell python3 boot/board_id.py $(BOARD))'
# what checks the signature of a received image: the files of the bootloader
MCB       = $(BOOTDIR)/third_party/mcuboot
BOOT_CHECK = $(addprefix $(MCB)/boot/bootutil/src/,bootutil_public.c bootutil_misc.c bootutil_area.c image_validate.c image_ecdsa.c bootutil_find_key.c bootutil_img_hash.c tlv.c fault_injection_hardening.c) \
            $(addprefix $(MCB)/ext/tinycrypt/lib/source/,ecc.c ecc_dsa.c sha256.c utils.c ecc_platform_specific.c) \
            $(addprefix $(MCB)/ext/mbedtls-asn1/src/,asn1parse.c platform_util.c)
# the public key, the same one of the bootloader: make KEY=/path/pub.c for both
KEY      ?= $(abspath $(BOOTDIR))/keys/$(if $(filter 1,$(RELEASE)),release_pubkeys.c,dev_pubkey.c)
KEY_RELEASE ?= $(abspath $(BOOTDIR))/keys/release_pubkeys.c
BOOT_KEY ?= $(BOOTDIR)/keys/dev-ecdsa-p256.pem
SYS_SRC   = vendor/cmsis_device_h7/Source/system_stm32h7xx.c vendor/freertos_cm7/port.c \
            vendor/fatfs/ff.c $(USB_SRC) $(if $(filter 1,$(MCUBOOT)),$(BOOTDIR)/port/flash_map.c $(BOOT_CHECK)) \
            $(addprefix $(RTOS)/,tasks.c queue.c list.c timers.c event_groups.c stream_buffer.c \
              CMSIS_RTOS_V2/cmsis_os2.c portable/MemMang/heap_4.c)
# the firmware of the flow board goes inside this one (app/flow_image.c)
FLOW      = build/flow
$(shell ln -sfn "../../01 - FLOW_FW" $(FLOW))
FLOW_BIN  = $(FLOW)/build/ACwing_Flow_FW.bin
FLOW_SRC  = $(wildcard $(FLOW)/Core/*/* $(FLOW)/*.ld $(FLOW)/Makefile)
# the firmware of the BLE bridge goes inside this one (app/bridge_image.c)
BRIDGE     = build/bridge
$(shell ln -sfn "../../05 - BRIDGE_FW" $(BRIDGE))
BRIDGE_BIN = $(BRIDGE)/build/module/ACwing_BRIDGE.bin
ASM       = vendor/cmsis_device_h7/Source/startup_stm32h743xx.s

# App/bsp last: the interfaces (headers) that the tasks of App/ call
INC  = -Irtos -Iapp -Ibsp -Iboard/$(BOARD) -Ivendor/cmsis_device_h7/Include -Ivendor/freertos_cm7 -Ivendor/fatfs \
       -I$(FC)/Drivers/CMSIS/Include -I$(FC)/Drivers/CMSIS/RTOS2/Include -I$(RTOS)/include -I$(RTOS)/CMSIS_RTOS_V2 $(addprefix -I,$(APP_DIRS)) -I$(APP)/bsp \
       -Ibsp/usb -Ivendor/st_hal_pcd/Inc -I$(APP)/bsp/usb -I$(APP)/third_party/st_usb/Core/Inc -I$(APP)/third_party/st_usb/Class/CDC/Inc
MCU  = -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
CFLAGS  = $(MCU) -std=gnu11 -O2 -g3 -Wall -ffunction-sections -fdata-sections -MMD -MP \
          -DSTM32H743xx -DMOTORS_ENABLE=$(MOTORS_ENABLE) -DMOTORS_N=8 -DBATT_ENABLE=$(BATT_ENABLE) -DIMU_ODR=$(IMU_ODR) -DFLASH_TEST=$(FLASH_TEST) $(if $(filter-out 0,$(REPLAY)),-DAPP_TLM_REPLAY=1 -DAPP_COMPARE_ORIGINAL=$(if $(filter 2,$(REPLAY)),1,0)) -DMCUBOOT=$(MCUBOOT) -DAPP_RC_UART=1 -DUSBL_RX_SIZE=8192u -DUSBL_RX_WHERE='__attribute__((section(".dma_axi")))' $(INC) $(if $(filter 1,$(MCUBOOT)),$(BOOT_FLAGS))
OWN_FLAGS = -Wextra -Wno-unused-parameter -Werror
LDFLAGS = $(MCU) -TSTM32H743xI.ld $(if $(filter 1,$(MCUBOOT)),-Wl$(comma)--defsym=_flash_start=0x08020400) --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=$(ELF:.elf=.map) \
          -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments

APP_OBJ = $(APP_SRC:$(FC)/%.c=$(BUILD)/fc/%.o)
OWN_OBJ = $(OWN_SRC:%.c=$(BUILD)/%.o)
SYS_OBJ = $(patsubst %.c,$(BUILD)/%.o,$(SYS_SRC:$(FC)/%=fc/%)) $(BUILD)/startup.o

# Not in the image, or the build fails: motor outputs. The refusal to arm is in app/no_arm.h, with its test. With
# MOTORS_ENABLE=1 the other way round, and the fault handler must be able to stop the ESCs
FORBIDDEN = $(if $(filter 1,$(MOTORS_ENABLE)),no_arm|HAL_TIM,dshot|mout_|HAL_TIM)
REQUIRED  = $(if $(filter 1,$(MOTORS_ENABLE)),dshot_tim_cut esc_uart_read mout_step mout_refusal,no_arm_ok) sens_take ext_step i2c_bus_read log_file_open sdmmc_write restart_why $(if $(filter 1,$(FLASH_TEST)),,rc_uart_read) usb_cdc_pump bridge_image brl_step flow_image flow_load_step $(if $(filter 1,$(BATT_ENABLE)),adc_meas_read) $(if $(filter 1,$(MCUBOOT)),boot_slot_confirm boot_slot_check fwu_work)

# interrupts of the link and of the USB: a wrong name leaves the empty default handler, and nothing else would say so
HANDLERS = DMA1_Stream1_IRQHandler DMA1_Stream2_IRQHandler OTG_FS_IRQHandler $(if $(filter fc_a,$(BOARD)),USART3_IRQHandler,USART2_IRQHandler)

all: $(ELF:.elf=.bin) $(if $(filter 1,$(MCUBOOT)),$(ELF:.elf=.signed.bin)) $(BUILD)/unbound.txt $(BUILD)/no_motors.txt

# a warning in the shared code is an error, in the libraries of others it is not
$(BUILD)/fc/%.o: $(FC)/%.c Makefile
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) $(if $(findstring third_party,$<)$(findstring Middlewares,$<),,-Werror) -c $< -o $@
$(FLOW_BIN): $(FLOW_SRC)
	@$(MAKE) -C $(FLOW) PREFIX=$(PREFIX)
$(BUILD)/app/flow_image.o: CFLAGS += -DFLOW_BIN='"$(FLOW_BIN)"'
$(BUILD)/app/flow_image.o: $(FLOW_BIN)
# always asked: the other Makefile knows its sources. The file changes only when they do
$(BRIDGE_BIN): FORCE
	@$(MAKE) --no-print-directory -s -C $(BRIDGE) PREFIX=$(PREFIX)
FORCE:
$(BUILD)/app/bridge_image.o: CFLAGS += -DBRIDGE_BIN='"$(BRIDGE_BIN)"' -I$(BRIDGE)/app
$(BUILD)/app/bridge_image.o: $(BRIDGE_BIN)
$(OWN_OBJ): $(BUILD)/%.o: %.c Makefile
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) $(OWN_FLAGS) -c $< -o $@
$(BUILD)/vendor/%.o: vendor/%.c Makefile
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) -c $< -o $@
# another key file: built again, the object of the other one must not stay
$(BUILD)/key.txt: FORCE
	@mkdir -p $(@D); echo '$(KEY)' | cmp -s - $@ || echo '$(KEY)' > $@
$(BUILD)/boot/boot_board.o: $(BUILD)/key.txt
$(BUILD)/startup.o: $(ASM) Makefile
	@mkdir -p $(@D)
	@$(CC) $(MCU) -c $< -o $@

$(BUILD)/libapp.a: $(APP_OBJ)
	@rm -f $@; $(PREFIX)ar rcs $@ $^
$(ELF): $(OWN_OBJ) $(SYS_OBJ) $(BUILD)/libapp.a STM32H743xI.ld
	@echo "== $(BOARD)"
	$(CC) $(OWN_OBJ) $(SYS_OBJ) $(BUILD)/libapp.a -lm $(LDFLAGS) -o $@
	$(PREFIX)size $@
%.bin: %.elf
	$(PREFIX)objcopy -O binary $< $@

# signed with the name of the board: the bootloader of another one refuses it (boot/boot_board.c)
VERSION = $(shell sed -n 's/^\#define *APP_FW_M[AI][JN]OR *\([0-9]*\)u.*/\1./p; s/^\#define *APP_FW_PATCH *\([0-9]*\)u.*/\1/p' $(APP)/app/app_task.h | tr -d '\n')
%.signed.bin: %.bin
	python3 release/sign.py --key $(BOOT_KEY) --board $(BOARD) --version $(VERSION) $< $@
	@s=$$(stat -c %s $@); echo "signed image $(VERSION): $$s B of 655360"; test $$s -le 655360 || { rm $@; exit 1; }

# The shared code as a whole: size, and the functions that still miss an STM32H7 binding (list in unbound.txt)
$(BUILD)/unbound.txt: $(APP_OBJ) $(ELF) unbound.txt Tests/check_unbound.py
	$(CC) $(MCU) -r -nostdlib -o $(BUILD)/app_all.o $(APP_OBJ)
	python3 Tests/check_unbound.py --prefix $(PREFIX) --app $(BUILD)/app_all.o --expected unbound.txt --out $@ \
	  --defs $(OWN_OBJ) $(SYS_OBJ)

$(BUILD)/no_motors.txt: $(ELF)
	@$(PREFIX)nm $< > $@.nm
	@grep -qE ' T fc_service$$' $@.nm && grep -qE ' T ctrl_rate_step$$' $@.nm || \
	  { echo "FAIL the flight core or the control loop is not in the image"; exit 1; }
	@for h in $(HANDLERS); do grep -qE " T $${h}$$" $@.nm || { echo "FAIL no $$h: the interrupt stops the board"; exit 1; }; done
	@for f in $(REQUIRED); do grep -qE " T $${f}$$" $@.nm || { echo "FAIL no $$f in the image"; exit 1; }; done
	@! grep -E ' ($(FORBIDDEN))' $@.nm || { echo "FAIL this image must not contain them (app/no_arm.h)"; exit 1; }
	@echo "$(if $(filter 1,$(MOTORS_ENABLE)),MOTOR OUTPUTS ON: bench only$(comma) propellers off,no motor output in the image)" | tee $@

pins:
	python3 Tests/check_pins.py
	python3 Tests/check_flash_map.py
host:
	$(MAKE) -C Tests run
check: pins host
	$(MAKE) BOARD=nucleo_h743
	$(MAKE) BOARD=fc_a
	$(MAKE) BOARD=nucleo_h743 IMU_ODR=1920
	$(MAKE) BOARD=fc_a IMU_ODR=960
	$(MAKE) BOARD=nucleo_h743 FLASH_TEST=1
	$(MAKE) BOARD=nucleo_h743 REPLAY=2
	$(MAKE) BOARD=nucleo_h743 MOTORS_ENABLE=1
	$(MAKE) BOARD=nucleo_h743 MOTORS_ENABLE=1 BATT_ENABLE=1
	$(MAKE) BOARD=fc_a MOTORS_ENABLE=1
	$(MAKE) boot BOARD=nucleo_h743
	$(MAKE) boot BOARD=fc_a
	$(MAKE) BOARD=nucleo_h743 MCUBOOT=1
	$(MAKE) BOARD=fc_a MCUBOOT=1
	python3 Tests/check_boot_images.py
	python3 Tests/check_release.py
	python3 Tests/check_release_list.py

# unsigned: the key is not here. release/sign_release.py signs it and refuses a build with the wrong keys
release:
	$(MAKE) boot BOARD=$(BOARD) RELEASE=1 KEY="$(KEY_RELEASE)"
	$(MAKE) BOARD=$(BOARD) MCUBOOT=1 RELEASE=1 KEY="$(KEY_RELEASE)" build/$(BOARD)_boot_release/ACwing_FC_H7.bin build/$(BOARD)_boot_release/unbound.txt build/$(BOARD)_boot_release/no_motors.txt
	mkdir -p build/release
	cp boot/build/$(BOARD)_release/ACwing_boot_H7.bin build/release/ACwing_boot_H7.bin
	cp build/$(BOARD)_boot_release/ACwing_FC_H7.bin build/release/ACwing_FC_H7.bin
	printf 'board=%s\nversion=%s\nmotors=%s\n' $(BOARD) $(VERSION) $(MOTORS_ENABLE) > build/release/release.txt

boot:
	$(MAKE) -C boot BOARD=$(BOARD) RELEASE=$(RELEASE) KEY="$(KEY)"
ifeq ($(MCUBOOT),1)
flash: $(ELF:.elf=.signed.bin) boot
	STM32_Programmer_CLI -c port=SWD mode=UR -w boot/build/$(BOARD)/ACwing_boot_H7.bin 0x08000000 -v -w $< 0x08020000 -v -rst
else
flash: $(ELF)
	STM32_Programmer_CLI -c port=SWD mode=UR -w $< -v -rst
endif
clean:
	rm -rf build
	$(MAKE) -C boot clean
	$(MAKE) -C Tests clean

-include $(OWN_OBJ:.o=.d) $(APP_OBJ:.o=.d) $(SYS_OBJ:.o=.d)
.PHONY: all boot release pins host check flash clean
