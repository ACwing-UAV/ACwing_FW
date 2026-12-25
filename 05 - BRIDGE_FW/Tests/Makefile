# Host tests of app/ (the files without HAL and RTOS), joined to the flight end of the link
CC      ?= gcc
TLM      = ../../00\ -\ FC_FW/App/telemetry
CFLAGS   = -std=gnu11 -O1 -g -Wall -Wextra -Wno-unused-parameter -Werror -fsanitize=address,undefined -fno-sanitize-recover=all
INC      = -I../app -I$(TLM) -I../../00\ -\ FC_FW/App/app
SRC      = test_bridge_app.c ../app/evt_time.c ../app/link_tx.c ../app/ble_pipe.c
SHARED   = $(foreach f,bridge_link bridge_wb bridge_fc bridge_sup telemetry,$(TLM)/$(f).c)

run: bridge_app_test
	./bridge_app_test
bridge_app_test: FORCE
	$(CC) $(CFLAGS) $(INC) $(SRC) $(SHARED) -lm -o $@
clean:
	rm -f bridge_app_test
FORCE:
.PHONY: run clean FORCE
