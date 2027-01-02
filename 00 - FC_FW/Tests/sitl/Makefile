# The flight code in closed loop with a simulated drone, on the PC (Linux). Objects in build/.
#   make -j     builds and runs the tests, with AddressSanitizer and UBSan
#   make sitl   the simulator to fly by hand, for the PC tools and for ROS 2: ./sitl
# The modules of the firmware are those of the flight loop test: ../host/Makefile, target flight_loop_lists.
HOST  := ../host
list   = $(shell $(MAKE) -s --no-print-directory -C $(HOST) flight_loop_lists | sed -n 's/^$(1) //p')
SRC   := $(filter-out test_flight_loop.c,$(call list,SRC))
FW    := $(filter ../../App/%,$(SRC))
INC   := -I. -I$(HOST) $(addprefix -I,$(call list,INC))
comma := ,
WRAP  := $(addprefix -Wl$(comma)--wrap=,imu_init imu_fifo_level imu_temperature)

CFLAGS = -std=gnu11 -g -Wall -Wextra -Wno-unused-parameter -DHOST_TEST -DMOTORS_ENABLE=1 -DAPP_BLE_STATE_DECIM_DEFAULT=4 -MMD $(INC)
SIM    = sitl_world sitl_board sitl_phone sitl_gateway
OBJ    = $(FW:../../App/%.c=%.o) $(addprefix host/,$(filter-out ../../App/%,$(SRC:.c=.o))) $(addsuffix .o,$(SIM))

run: test_sitl
	./test_sitl
test_sitl: $(addprefix build/check/,$(OBJ) test_sitl.o)
	$(CC) -fsanitize=address,undefined $^ $(WRAP) -lm -o $@
sitl: $(addprefix build/fast/,$(OBJ) sitl_pilot.o sitl_main.o)
	$(CC) $^ $(WRAP) -lm -lutil -o $@

build/check/%.o: CFLAGS += -O1 -fsanitize=address,undefined
build/fast/%.o:  CFLAGS += -O2
define rules
build/$(1)/%.o: ../../App/%.c ; @mkdir -p $$(@D); $$(CC) $$(CFLAGS) -c $$< -o $$@
build/$(1)/host/%.o: $(HOST)/%.c ; @mkdir -p $$(@D); $$(CC) $$(CFLAGS) -c $$< -o $$@
build/$(1)/%.o: %.c ; @mkdir -p $$(@D); $$(CC) $$(CFLAGS) -c $$< -o $$@
endef
$(eval $(call rules,check))
$(eval $(call rules,fast))
-include $(wildcard build/*/*.d build/*/*/*.d build/*/*/*/*.d)

.PHONY: run
