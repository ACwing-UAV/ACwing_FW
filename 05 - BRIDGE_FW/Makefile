# ACwing BLE bridge firmware for the STM32WB5MMG (ADR 0016)
#   make            build/module/ACwing_BRIDGE.elf .bin, with the FLASH and RAM report
#   make check      host tests, build, checks on the image
#   make flash      STM32CubeProgrammer CLI over SWD (the BLE stack of the radio core is installed apart: README.md)
PREFIX ?= arm-none-eabi-
CC      = $(PREFIX)gcc
BUILD   = build/module
ELF     = $(BUILD)/ACwing_BRIDGE.elf

# The code shared with the flight controller. The folder names have spaces: a link without spaces inside build/
FC      = $(BUILD)/fc
$(shell mkdir -p $(BUILD) && ln -sfn "../../../00 - FC_FW" $(FC))
RTOS    = $(FC)/Middlewares/Third_Party/FreeRTOS/Source
WPAN    = vendor/Middlewares/ST/STM32_WPAN

OWN_SRC = $(wildcard app/*.c bsp/*.c)
# the link, as on the flight controller
APP_SRC = $(addprefix $(FC)/App/,telemetry/bridge_link.c telemetry/bridge_wb.c telemetry/bridge_sup.c telemetry/bridge_tx.c telemetry/telemetry.c)
# ST: start of the radio core, HAL, BLE stack (vendor/README.md); ble/: our GATT service, called by vendor/STM32_WPAN/App/app_ble.c
ST_SRC  = $(wildcard vendor/Core/Src/*.c vendor/Drivers/STM32WBxx_HAL_Driver/Src/*.c) $(shell find $(WPAN) vendor/STM32_WPAN vendor/Utilities -name '*.c') \
          ble/ble_tlm_svc.c
RTOS_SRC = $(addprefix $(RTOS)/,tasks.c queue.c list.c timers.c event_groups.c stream_buffer.c \
            CMSIS_RTOS_V2/cmsis_os2.c portable/MemMang/heap_4.c portable/GCC/ARM_CM4F/port.c)
ASM     = vendor/startup_stm32wb55xx.s

INC  = -Iapp -Ibsp -Ible $(addprefix -Ivendor/,Core/Inc STM32_WPAN/App Utilities/lpm/tiny_lpm Drivers/STM32WBxx_HAL_Driver/Inc \
         Drivers/CMSIS/Device/ST/STM32WBxx/Include) $(addprefix -I$(FC)/,App/telemetry App/app Drivers/CMSIS/Include Drivers/CMSIS/RTOS2/Include) \
       -I$(RTOS)/include -I$(RTOS)/CMSIS_RTOS_V2 -I$(RTOS)/portable/GCC/ARM_CM4F \
       $(addprefix -I$(WPAN),/ /interface/patterns/ble_thread /interface/patterns/ble_thread/tl /interface/patterns/ble_thread/shci \
         /utilities /ble /ble/core /ble/core/auto /ble/core/template /ble/svc/Inc /ble/svc/Src)
MCU  = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
# STM32WB55xx: the chip inside the module, for the device header. STM32WB5Mxx: the module, so that app_conf.h tells the
# radio core which low-speed crystal it has (without it the connections may drop)
CFLAGS  = $(MCU) -std=gnu11 -Os -g3 -Wall -ffunction-sections -fdata-sections -MMD -MP --specs=nano.specs \
          -DUSE_HAL_DRIVER -DCMD_CHAR_MAX_LEN=244 -DSTM32WB55xx -DSTM32WB5Mxx $(INC)
OWN_FLAGS = -Wextra -Wno-unused-parameter -Werror
# functions of the ST stack that app/bridge.c puts itself in front of
WRAP    = hci_notify_asynch_evt hci_user_evt_proc SVCCTL_UserEvtRx
LDSCRIPT = vendor/STM32WB55xG_FLASH.ld
LDFLAGS = $(MCU) -T$(LDSCRIPT) --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=$(ELF:.elf=.map) \
          -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments $(addprefix -Wl$(comma)--wrap=,$(WRAP))
comma  := ,

FC_OBJ  = $(patsubst $(FC)/%.c,$(BUILD)/obj/%.o,$(APP_SRC) $(RTOS_SRC))
VND_OBJ = $(ST_SRC:%.c=$(BUILD)/obj/%.o)
OWN_OBJ = $(OWN_SRC:%.c=$(BUILD)/obj/%.o)

all: $(ELF:.elf=.bin) $(BUILD)/image.txt

$(BUILD)/obj/%.o: $(FC)/%.c Makefile
	@mkdir -p "$(@D)"
	@$(CC) $(CFLAGS) -w -c $< -o $@
$(VND_OBJ): $(BUILD)/obj/%.o: %.c Makefile
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) -w -c $< -o $@
$(OWN_OBJ): $(BUILD)/obj/%.o: %.c Makefile
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) $(OWN_FLAGS) -c $< -o $@
$(BUILD)/obj/startup.o: $(ASM) Makefile
	@mkdir -p $(@D)
	@$(CC) $(MCU) -x assembler-with-cpp -c $< -o $@
$(ELF): $(OWN_OBJ) $(FC_OBJ) $(VND_OBJ) $(BUILD)/obj/startup.o $(LDSCRIPT)
	$(CC) $(filter %.o,$^) $(LDFLAGS) -o $@
	$(PREFIX)size $@
%.bin: %.elf
	$(PREFIX)objcopy -O binary $< $@
$(BUILD)/image.txt: $(ELF) Tests/check_image.py
	python3 Tests/check_image.py --prefix $(PREFIX) $< | tee $@.tmp
	@mv $@.tmp $@

host:
	$(MAKE) -C Tests run
check: host
	$(MAKE) all
flash: $(ELF)
	STM32_Programmer_CLI -c port=SWD mode=UR -w $< -v -rst
clean:
	rm -rf build
	$(MAKE) -C Tests clean

-include $(OWN_OBJ:.o=.d) $(FC_OBJ:.o=.d) $(VND_OBJ:.o=.d)
.PHONY: all host check flash clean
