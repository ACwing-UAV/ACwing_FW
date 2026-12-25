# Host tests of the parts without hardware:  make
CFLAGS = -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined
# the shared code, through a link: make cannot handle the spaces of the folder name
FC     = build/fc
APP    = $(FC)/App
$(shell mkdir -p build && ln -sfn "../../../00 - FC_FW" $(FC))
JRN    = test_journal.c flash_model.c ../app/journal.c ../app/cfg_flash.c \
         $(addprefix $(APP)/,app/cfg_store.c app/params.c control/calib_mgr.c control/cal_sticks.c control/cal_motors.c telemetry/proto_v2.c telemetry/telemetry.c)

run: watch_test journal_test
	./watch_test
	./journal_test
watch_test: test_watch.c ../app/watch.c ../app/watch.h
	$(CC) $(CFLAGS) -I../app test_watch.c ../app/watch.c -o $@
journal_test: $(JRN) flash_model.h $(wildcard ../app/*.h $(APP)/*/*.h)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -I. -I../app $(patsubst %,-I$(APP)/%,app control telemetry filters drivers drivers/rc) $(JRN) -lm -o $@
clean:
	rm -rf build
	rm -f watch_test journal_test
.PHONY: run clean
