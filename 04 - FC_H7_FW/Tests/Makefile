# Host tests of the parts without hardware:  make
CFLAGS = -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined
# the shared code, through a link: make cannot handle the spaces of the folder name
FC     = build/fc
APP    = $(FC)/App
$(shell mkdir -p build && ln -sfn "../../../00 - FC_FW" $(FC))

# the flight loop and all that it calls, as in the image, with a simulated IMU
IMU_DIR = app control filters filters/iekf filters/altitude_kf filters/hover_est filters/pos_est filters/declination filters/heading_watch telemetry log bsp drivers/common \
          drivers/imu_lsm6dsv16x drivers/rc drivers/vl53l1x drivers/flow_bridge drivers/ublox drivers/teseo drivers/iis2mdc third_party/st_lsm6dsv16x
IMU_APP = $(addprefix $(APP)/app/,flight_loop.c board_temp.c flow_tof.c compass_sel.c sample_clock.c est_pipeline.c est_config.c imu_watch.c imu_spare.c \
            ctrl_loop.c params.c fc_shared.c batt_task.c gnss_pos.c) \
          $(filter-out %/control_hooks.c %/dshot.c %/dshot_out.c,$(wildcard $(APP)/control/*.c)) \
          $(wildcard $(APP)/filters/*/*.c $(APP)/drivers/rc/*.c) $(APP)/log/log_queue.c $(APP)/log/log_feed.c $(APP)/log/log_nav.c \
          $(APP)/telemetry/telemetry.c $(APP)/telemetry/proto_v2.c $(APP)/telemetry/app_link.c $(APP)/telemetry/app_time.c $(APP)/telemetry/bridge_link.c $(APP)/telemetry/usb_link.c \
          $(APP)/drivers/imu_lsm6dsv16x/imu_lsm6dsv16x.c $(APP)/third_party/st_lsm6dsv16x/lsm6dsv16x_reg.c
IMU     = test_imu.c imu_model.c ../app/imu_spi.c ../app/imu_app.c ../app/no_arm.c ../app/drone_tlm.c $(APP)/app/tlm_build.c $(APP)/telemetry/tlm_ble.c $(IMU_APP)

# the same with the motors on: app/motor_out.c in place of the PWM outputs
MOT     = test_motors.c imu_model.c ../app/imu_spi.c ../app/imu_app.c ../app/motor_out.c $(APP)/control/dshot.c $(APP)/control/dshot_out.c \
          $(filter-out %/motors.c,$(IMU_APP))

JRN    = test_journal.c flash_model.c ../app/journal.c ../app/cfg_flash.c \
         $(addprefix $(APP)/,app/cfg_store.c app/params.c control/calib_mgr.c control/cal_compass.c control/cal_sticks.c control/cal_motors.c telemetry/proto_v2.c telemetry/telemetry.c)

# the link to the BLE bridge, both ends, with the protocol task and the flight core
LINK    = test_link.c rom_model.c ../app/bridge_app.c ../app/bridge_load.c ../app/no_arm.c ../app/fw_update.c \
          $(addprefix $(APP)/telemetry/,bridge_link.c bridge_fc.c bridge_sup.c bridge_tx.c bridge_wb.c tlm_ble.c telemetry.c proto_v2.c \
            app_link.c app_time.c ack_cache.c usb_link.c) \
          $(addprefix $(APP)/app/,app_task.c app_tx.c app_frames.c app_param.c app_image.c app_cal.c app_cmd.c params.c cfg_store.c fc_shared.c batt_task.c ctrl_loop.c imu_watch.c gnss_nav.c boot_confirm.c log_task.c) \
          $(filter-out %/control_hooks.c %/dshot.c %/dshot_out.c,$(wildcard $(APP)/control/*.c)) \
          $(wildcard $(APP)/filters/hover_est/*.c $(APP)/filters/heading_watch/*.c $(APP)/filters/altitude_kf/*.c $(APP)/drivers/rc/*.c $(APP)/log/*.c) $(APP)/drivers/ublox/ubx.c

run: watch_test alarm_test journal_test link_test bridge_load_test imu_test_960 imu_test_1920 replay_test replay_orig_test motors_test_960 motors_test_1920 dshot_tim_test esc_uart_test board_rev_test rc_uart_test restart_test batt_test sens_test qwiic_test log_card_test raw_log_test boot_test fw_update_test
	./watch_test
	./alarm_test
	./journal_test
	./link_test
	./bridge_load_test
	./imu_test_960
	./imu_test_1920
	./replay_test
	./replay_orig_test
	./motors_test_960
	./motors_test_1920
	./dshot_tim_test
	./esc_uart_test
	./board_rev_test
	./rc_uart_test
	./restart_test
	./batt_test
	./sens_test
	./qwiic_test
	./log_card_test
	./raw_log_test
	./boot_test
	./fw_update_test
watch_test: test_watch.c ../app/watch.c ../app/watch.h
	$(CC) $(CFLAGS) -I../app test_watch.c ../app/watch.c -o $@
alarm_test: test_alarm.c ../app/alarm.c ../app/alarm.h
	$(CC) $(CFLAGS) -I../app -I$(APP)/telemetry test_alarm.c ../app/alarm.c -o $@
journal_test: $(JRN) flash_model.h $(wildcard ../app/*.h $(APP)/*/*.h)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -I. -I../app $(patsubst %,-I$(APP)/%,app control telemetry filters drivers drivers/rc) $(JRN) -lm -o $@
bridge_load_test: test_bridge_load.c rom_model.c rom_model.h ../app/bridge_load.c ../app/bridge_load.h
	$(CC) $(CFLAGS) -I../app test_bridge_load.c rom_model.c ../app/bridge_load.c -o $@
link_test: rom_model.h $(LINK) $(wildcard ../app/*.h $(APP)/*/*.h $(APP)/*/*/*.h)
	$(CC) $(CFLAGS) -Wno-unused-parameter -Wno-missing-field-initializers -DHOST_TEST -DUSBL_RX_SIZE=8192u -DBATT_ENABLE=0 -DMOTORS_ENABLE=0 -I../app -I$(FC)/Tests/host/stubs -I$(FC)/Tests/host $(addprefix -I$(APP)/,$(IMU_DIR)) $(LINK) -lm -o $@
imu_test_%: $(IMU) imu_model.h $(wildcard ../app/*.h $(APP)/*/*.h $(APP)/*/*/*.h)
	$(CC) $(CFLAGS) -Wno-unused-parameter -DHOST_TEST -DBATT_ENABLE=0 -DMOTORS_ENABLE=0 -DIMU_ODR=$* -I../board/fc_a -I. -I../app -I$(FC)/Tests/host/stubs -I$(FC)/Tests/host $(addprefix -I$(APP)/,$(IMU_DIR)) $(IMU) -lm -o $@
# the same sources with the REPLAY frames on: only test_replay(). The capture goes to replay_test.bin, for `acwing-tools compare`
REPLAY_CC = $(CC) $(CFLAGS) -Wno-unused-parameter -Wno-unused-function -DHOST_TEST -DBATT_ENABLE=0 -DMOTORS_ENABLE=0 -DIMU_ODR=960 -DAPP_TLM_REPLAY=1 -I../board/fc_a -I. -I../app -I$(FC)/Tests/host/stubs -I$(FC)/Tests/host $(addprefix -I$(APP)/,$(IMU_DIR))
replay_test: $(IMU) imu_model.h $(wildcard ../app/*.h $(APP)/*/*.h $(APP)/*/*/*.h)
	$(REPLAY_CC) $(IMU) -lm -o $@
replay_orig_test: $(IMU) imu_model.h $(wildcard ../app/*.h $(APP)/*/*.h $(APP)/*/*/*.h)
	$(REPLAY_CC) -DAPP_COMPARE_ORIGINAL=1 $(IMU) -lm -o $@
motors_test_%: $(MOT) imu_model.h $(wildcard ../app/*.h $(APP)/*/*.h $(APP)/*/*/*.h)
	$(CC) $(CFLAGS) -Wno-unused-parameter -DHOST_TEST -DBATT_ENABLE=0 -DMOTORS_ENABLE=1 -DMOTORS_N=8 -DIMU_ODR=$* -I. -I../app -I$(FC)/Tests/host/stubs -I$(FC)/Tests/host $(addprefix -I$(APP)/,$(IMU_DIR)) $(MOT) -lm -o $@
# registers at their real addresses, which are 32 bits: no-pie keeps the buffers there too
dshot_tim_test: test_dshot_tim.c ../bsp/dshot_tim.c $(wildcard ../bsp/*.h stubs_core/*.h) ../board/fc_a/board_pins.h
	$(CC) $(CFLAGS) -std=gnu11 -no-pie -Wno-pointer-to-int-cast -DSTM32H743xx -Istubs_core -I../bsp -I../board/fc_a \
	  -I../vendor/cmsis_device_h7/Include -I$(APP)/control test_dshot_tim.c ../bsp/dshot_tim.c $(APP)/control/dshot.c -o $@
esc_uart_test: test_esc_uart.c ../bsp/esc_uart.c ../bsp/dma_ring.c $(wildcard ../bsp/*.h stubs_core/*.h) ../board/fc_a/board_pins.h $(APP)/control/esc_tlm.h
	$(CC) $(CFLAGS) -std=gnu11 -no-pie -Wno-pointer-to-int-cast -DSTM32H743xx -Istubs_core -I../bsp -I../board/fc_a \
	  -I../vendor/cmsis_device_h7/Include -I$(APP)/control test_esc_uart.c ../bsp/esc_uart.c ../bsp/dma_ring.c -o $@
board_rev_test: test_board_rev.c ../bsp/board_rev.c ../bsp/board_rev.h $(wildcard stubs_core/*.h) ../board/fc_a/board_pins.h
	$(CC) $(CFLAGS) -std=gnu11 -no-pie -Wno-pointer-to-int-cast -Wno-int-to-pointer-cast -DSTM32H743xx -Istubs_core -I../bsp -I../board/fc_a \
	  -I../vendor/cmsis_device_h7/Include test_board_rev.c ../bsp/board_rev.c -o $@
rc_uart_test: test_rc_uart.c ../bsp/rc_uart.c ../bsp/dma_ring.c $(wildcard ../bsp/*.h stubs_core/*.h $(APP)/drivers/rc/*) ../board/fc_a/board_pins.h $(wildcard $(APP)/control/rc_input.*) $(APP)/bsp/rc_uart.h
	$(CC) $(CFLAGS) -std=gnu11 -no-pie -Wno-pointer-to-int-cast -DSTM32H743xx -Istubs_core -I../bsp -I../board/fc_a \
	  -I../vendor/cmsis_device_h7/Include $(addprefix -I$(APP)/,control drivers/rc telemetry bsp) test_rc_uart.c ../bsp/rc_uart.c ../bsp/dma_ring.c \
	  $(APP)/control/rc_input.c $(wildcard $(APP)/drivers/rc/*.c) -lm -o $@
restart_test: test_restart.c ../app/restart_why.c ../app/restart_why.h ../bsp/fault.h $(wildcard $(APP)/app/restart.*)
	$(CC) $(CFLAGS) -DSTM32H743xx -Istubs_core -I../app -I../bsp -I../vendor/cmsis_device_h7/Include -I$(APP)/app test_restart.c ../app/restart_why.c $(APP)/app/restart.c -o $@
batt_test: test_batt.c ../bsp/adc_meas.c ../app/cur_sum.c ../app/batt_board.c $(wildcard ../bsp/*.h ../app/*.h stubs_core/*.h) ../board/fc_a/board_pins.h
	$(CC) $(CFLAGS) -std=gnu11 -no-pie -Wno-pointer-to-int-cast -Wno-unused-parameter -DSTM32H743xx -Istubs_core -I$(FC)/Drivers/CMSIS/RTOS2/Include -I../bsp -I../app -I../board/fc_a \
	  -I../vendor/cmsis_device_h7/Include -I$(FC)/Tests/host/stubs $(addprefix -I$(APP)/,$(IMU_DIR)) test_batt.c ../bsp/adc_meas.c ../app/cur_sum.c ../app/batt_board.c \
	  $(addprefix $(APP)/,app/batt_task.c app/params.c control/battery.c control/motor_select.c control/motor_layout.c) -lm -o $@
sens_test: test_sens.c ../app/sens_app.c ../app/sens_app.h $(wildcard $(APP)/drivers/*/*.h)
	$(CC) $(CFLAGS) -I../app $(addprefix -I$(APP)/,telemetry drivers/common drivers/imu_lsm6dsv16x drivers/lps22df drivers/iis2mdc third_party/st_lsm6dsv16x) \
	  test_sens.c ../app/sens_app.c $(APP)/drivers/lps22df/lps22df.c $(APP)/drivers/iis2mdc/iis2mdc.c -lm -o $@
qwiic_test: test_qwiic.c $(wildcard $(FC)/Tests/host/teseo_model.*) ../app/qwiic.c ../app/qwiic.h $(APP)/app/ext_sens.c $(wildcard $(APP)/app/*.h $(APP)/drivers/*/*.h)
	$(CC) $(CFLAGS) -DHOST_TEST -I../app -I$(FC)/Tests/host $(addprefix -I$(APP)/,app control telemetry drivers/common drivers/vl53l1x drivers/flow_bridge drivers/ublox drivers/teseo drivers/iis2mdc) \
	  test_qwiic.c $(FC)/Tests/host/teseo_model.c ../app/qwiic.c $(addprefix $(APP)/,app/ext_sens.c drivers/vl53l1x/vl53l1x.c drivers/flow_bridge/flow_bridge.c drivers/flow_bridge/flow_load.c drivers/ublox/m10.c drivers/ublox/ubx.c drivers/iis2mdc/iis2mdc.c \
	    app/gnss_rx.c drivers/teseo/teseo.c drivers/teseo/teseo_pvt.c drivers/teseo/nmea.c) -lm -o $@
# FatFs is not ours: without our warnings
log_card_test: test_log_card.c ../app/sd_card.c ../app/log_file.c ../app/card_file.c $(wildcard ../app/*.h ../vendor/fatfs/*) $(wildcard $(APP)/log/*) $(APP)/app/log_task.c $(APP)/app/log_task.h
	@mkdir -p build
	$(CC) -std=c11 -O1 -g -fsanitize=address,undefined -DFF_USE_MKFS=1 -Ddisk_ioctl=pc_ioctl -I../app -I../vendor/fatfs -c ../vendor/fatfs/ff.c -o build/ff.o
	$(CC) $(CFLAGS) -O2 -DHOST_TEST -DFF_USE_MKFS=1 -I../app -I../vendor/fatfs -I$(FC)/Tests/host/stubs $(addprefix -I$(APP)/,$(IMU_DIR)) test_log_card.c ../app/sd_card.c ../app/log_file.c ../app/card_file.c build/ff.o \
	  $(addprefix $(APP)/,log/log_store.c log/log_queue.c log/log_feed.c app/log_task.c app/params.c telemetry/usb_link.c telemetry/telemetry.c telemetry/proto_v2.c) -lm -o $@
raw_log_test: test_raw_log.c ../app/raw_log.c ../app/card_file.c $(wildcard ../app/*.h ../vendor/fatfs/*) $(APP)/app/params.c $(APP)/app/params.h
	@mkdir -p build
	$(CC) -std=c11 -O1 -g -fsanitize=address,undefined -DFF_USE_MKFS=1 -Ddisk_ioctl=pc_ioctl -I../app -I../vendor/fatfs -c ../vendor/fatfs/ff.c -o build/ff_raw.o
	$(CC) $(CFLAGS) -O2 -DHOST_TEST -DFF_USE_MKFS=1 -DRAW_FILE_BYTES=2097152u -I../app -I../bsp -I../vendor/fatfs -I$(FC)/Tests/host/stubs $(addprefix -I$(APP)/,$(IMU_DIR)) test_raw_log.c ../app/raw_log.c ../app/card_file.c build/ff_raw.o \
	  $(addprefix $(APP)/,log/log_store.c app/params.c telemetry/telemetry.c telemetry/proto_v2.c) -lm -o $@
# MCUboot is not ours: without our warnings. The signature is checked thousands of times, hence -O2 and no sanitizer there
MCB      = $(FC)/Boot/third_party/mcuboot
BOOT_INC = -I. -I../boot/port -I../app -I../bsp $(addprefix -I$(FC)/Boot/,port) -I$(MCB)/boot/bootutil/include -I$(MCB)/boot/bootutil/src \
           -I$(MCB)/ext/tinycrypt/lib/include -I$(MCB)/ext/mbedtls-asn1/include
BOOT_DEF = -std=gnu11 -DFM_SECTORS=16 -DACW_LAYOUT_FILE='"boot_layout.h"' -DMBEDTLS_CONFIG_FILE='"mbedtls/mbedtls_config.h"' \
           -DKEY_C='"$(CURDIR)/build/boot_img/keys.c"' -DBOARD_CID='$(shell python3 ../boot/board_id.py fc_a)'
BOOT_MCB = $(addprefix $(MCB)/boot/bootutil/src/,boot_record.c bootutil_area.c bootutil_find_key.c bootutil_img_hash.c bootutil_img_security_cnt.c \
             bootutil_loader.c bootutil_misc.c bootutil_public.c caps.c fault_injection_hardening.c image_ecdsa.c image_validate.c loader.c \
             swap_misc.c swap_move.c tlv.c) \
           $(addprefix $(MCB)/ext/tinycrypt/lib/source/,ecc.c ecc_dsa.c sha256.c utils.c ecc_platform_specific.c) \
           $(addprefix $(MCB)/ext/mbedtls-asn1/src/,asn1parse.c platform_util.c)
BOOT_OWN = test_boot.c flash_model.c ../boot/port/slot_flash.c ../boot/boot_board.c $(FC)/Boot/port/flash_map.c
boot_test: $(BOOT_OWN) $(wildcard *.h ../app/flash_map.h ../bsp/flash_h7.h ../boot/port/*.h ../boot/port/*/*.h) make_boot_images.sh ../boot/board_id.py ../release/key_table.py $(FC)/Boot/port/key_table.h
	@mkdir -p build/mcb
	./make_boot_images.sh
	cd build/mcb && $(CC) -O2 -w -ffunction-sections $(BOOT_DEF) $(patsubst -I%,-I../../%,$(BOOT_INC)) -c $(addprefix ../../,$(BOOT_MCB))
	$(CC) -O2 -g -Wall -Wextra -Werror -Wno-clobbered $(BOOT_DEF) $(BOOT_INC) $(BOOT_OWN) build/mcb/*.o -Wl,--gc-sections -o $@
# as in the application: MCUboot without its loader (BOOT_CHECK of ../Makefile), with the slots of bsp/boot_slot.c
FWU_MCB = $(addprefix build/mcb/,$(addsuffix .o,bootutil_public bootutil_misc bootutil_area image_validate image_ecdsa bootutil_find_key bootutil_img_hash tlv \
            fault_injection_hardening ecc ecc_dsa sha256 utils ecc_platform_specific asn1parse platform_util))
FWU_OWN = test_fw_update.c flash_model.c ../app/fw_update.c ../bsp/boot_slot.c ../boot/port/slot_flash.c ../boot/boot_board.c $(FC)/Boot/port/flash_map.c
fw_update_test: boot_test $(FWU_OWN) $(wildcard *.h ../app/*.h ../bsp/*.h)
	$(CC) -O2 -g -Wall -Wextra -Werror -Wno-clobbered -Wno-unused-parameter -DMCUBOOT=1 $(BOOT_DEF) $(BOOT_INC) $(patsubst %,-I$(APP)/%,app control telemetry filters drivers/rc) \
	  $(FWU_OWN) $(FWU_MCB) -Wl,--gc-sections -o $@
clean:
	rm -rf build
	rm -f watch_test journal_test link_test bridge_load_test imu_test_960 imu_test_1920 replay_test replay_orig_test replay_test.bin replay_orig_test.bin motors_test_960 motors_test_1920 dshot_tim_test esc_uart_test rc_uart_test board_rev_test restart_test rc_uart_test restart_test batt_test sens_test qwiic_test log_card_test raw_log_test boot_test fw_update_test
.PHONY: run clean
