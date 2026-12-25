# ACwing FC firmware for the STM32H743 (start-up only: it does not fly)
#   make BOARD=nucleo_h743      build/nucleo_h743/ACwing_FC_H7.elf .bin, with the FLASH and RAM report
#   make BOARD=fc_b             the flight board (default)
#   make BOARD=... FLASH_TEST=1 the same with the test of the configuration flash at every start: IT ERASES THE CONFIGURATION
#   make check                  pin table against the hardware pin map, flash map, both boards, shared code, host tests
#   make flash BOARD=...        STM32CubeProgrammer CLI over SWD
BOARD  ?= fc_b
PREFIX ?= arm-none-eabi-
CC      = $(PREFIX)gcc
FLASH_TEST ?= 0
BUILD   = build/$(BOARD)$(if $(filter 1,$(FLASH_TEST)),_flashtest)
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

# App/ without: bsp/ and the ST libraries (STM32WB55), and two files that include the HAL
APP_DIRS := $(shell find -L $(APP) -type d -not -path '*/bsp*' -not -path '*/st_usb*' -not -path '*/st_hal*' -not -path '*/cmsis_dsp/Lib*')
APP_SRC  := $(filter-out %/app_main.c %/tlm_uart.c,$(sort $(foreach d,$(APP_DIRS),$(wildcard $(d)/*.c))))
OWN_SRC   = $(wildcard app/*.c bsp/*.c)
SYS_SRC   = vendor/cmsis_device_h7/Source/system_stm32h7xx.c vendor/freertos_cm7/port.c \
            $(addprefix $(RTOS)/,tasks.c queue.c list.c timers.c event_groups.c stream_buffer.c \
              CMSIS_RTOS_V2/cmsis_os2.c portable/MemMang/heap_4.c)
ASM       = vendor/cmsis_device_h7/Source/startup_stm32h743xx.s

# rtos/ first: this FreeRTOSConfig.h and not the one of the STM32WB55. App/bsp last: only the interfaces (headers) that
# the tasks of App/ call; their code for the STM32H743 is still to be written
INC  = -Irtos -Iapp -Ibsp -Iboard/$(BOARD) -Ivendor/cmsis_device_h7/Include -Ivendor/freertos_cm7 \
       -I$(FC)/Drivers/CMSIS/Include -I$(FC)/Drivers/CMSIS/RTOS2/Include -I$(RTOS)/include -I$(RTOS)/CMSIS_RTOS_V2 $(addprefix -I,$(APP_DIRS)) -I$(APP)/bsp
MCU  = -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
CFLAGS  = $(MCU) -std=gnu11 -Og -g3 -Wall -ffunction-sections -fdata-sections -MMD -MP \
          -DSTM32H743xx -DARM_MATH_CM7 -DMOTORS_ENABLE=0 -DFLASH_TEST=$(FLASH_TEST) $(INC)
OWN_FLAGS = -Wextra -Wno-unused-parameter -Werror
LDFLAGS = $(MCU) -TSTM32H743xI.ld --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=$(ELF:.elf=.map) \
          -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments
# CMSIS-DSP of the Cortex-M4F: the same instruction set with the single-precision FPU, valid on the M7 (not the fastest)
DSP     = $(APP)/third_party/cmsis_dsp/Lib/libarm_cortexM4lf_math.a

APP_OBJ = $(APP_SRC:$(FC)/%.c=$(BUILD)/fc/%.o)
OWN_OBJ = $(OWN_SRC:%.c=$(BUILD)/%.o)
SYS_OBJ = $(patsubst %.c,$(BUILD)/%.o,$(SYS_SRC:$(FC)/%=fc/%)) $(BUILD)/startup.o

all: $(ELF:.elf=.bin) $(BUILD)/unbound.txt

$(BUILD)/fc/%.o: $(FC)/%.c Makefile
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) -c $< -o $@
$(OWN_OBJ): $(BUILD)/%.o: %.c Makefile
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) $(OWN_FLAGS) -c $< -o $@
$(BUILD)/vendor/%.o: vendor/%.c Makefile
	@mkdir -p $(@D)
	@$(CC) $(CFLAGS) -c $< -o $@
$(BUILD)/startup.o: $(ASM) Makefile
	@mkdir -p $(@D)
	@$(CC) $(MCU) -c $< -o $@

$(BUILD)/libapp.a: $(APP_OBJ)
	@rm -f $@; $(PREFIX)ar rcs $@ $^
$(ELF): $(OWN_OBJ) $(SYS_OBJ) $(BUILD)/libapp.a STM32H743xI.ld
	@echo "== $(BOARD)"
	$(CC) $(OWN_OBJ) $(SYS_OBJ) $(BUILD)/libapp.a $(DSP) -lm $(LDFLAGS) -o $@
	$(PREFIX)size $@
%.bin: %.elf
	$(PREFIX)objcopy -O binary $< $@

# The shared code as a whole: size, and the functions that still miss an STM32H7 binding (list in unbound.txt)
$(BUILD)/unbound.txt: $(APP_OBJ) $(ELF) unbound.txt Tests/check_unbound.py
	$(CC) $(MCU) -r -nostdlib -o $(BUILD)/app_all.o $(APP_OBJ)
	python3 Tests/check_unbound.py --prefix $(PREFIX) --app $(BUILD)/app_all.o --expected unbound.txt --out $@ \
	  --defs $(OWN_OBJ) $(SYS_OBJ) $(DSP)

pins:
	python3 Tests/check_pins.py
	python3 Tests/check_flash_map.py
host:
	$(MAKE) -C Tests run
check: pins host
	$(MAKE) BOARD=nucleo_h743
	$(MAKE) BOARD=fc_b
	$(MAKE) BOARD=nucleo_h743 FLASH_TEST=1

flash: $(ELF)
	STM32_Programmer_CLI -c port=SWD mode=UR -w $< -v -rst
clean:
	rm -rf build
	$(MAKE) -C Tests clean

-include $(OWN_OBJ:.o=.d) $(APP_OBJ:.o=.d) $(SYS_OBJ:.o=.d)
.PHONY: all pins host check flash clean
