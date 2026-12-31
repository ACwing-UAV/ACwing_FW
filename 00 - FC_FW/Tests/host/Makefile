# Host tests of the protocol-v2 firmware modules (no HAL, no RTOS).
#   make        build and run
APP  = ../../App
# the flight core (fc_int.h)
FC   = $(addprefix $(APP)/control/,fc_core.c fc_cmd.c fc_arm.c fc_sticks.c fc_failsafe.c fc_gnss.c fc_home.c rth.c dist_fence.c fc_air.c fc_ref.c fc_manoeuvre.c fc_motors.c spin_watch.c motor_fault.c esc_tlm.c)
SRC  = $(APP)/telemetry/telemetry.c $(APP)/telemetry/proto_v2.c $(APP)/telemetry/ack_cache.c \
       $(APP)/telemetry/app_link.c $(APP)/telemetry/app_time.c $(APP)/telemetry/bridge_link.c $(APP)/app/restart.c $(APP)/telemetry/tlm_ble.c \
       $(APP)/app/params.c $(APP)/app/cfg_store.c $(APP)/app/fc_shared.c $(APP)/app/app_task.c \
       $(FC) $(APP)/control/calib_mgr.c $(APP)/control/cal_compass.c $(APP)/control/cal_motors.c $(APP)/control/checks.c \
       $(APP)/control/battery.c $(APP)/app/batt_task.c $(APP)/log/log_queue.c $(APP)/log/log_feed.c \
       $(APP)/log/log_store.c $(APP)/app/log_task.c $(APP)/telemetry/usb_link.c \
       $(APP)/filters/altitude_kf/alt_est.c $(APP)/control/alt_ctrl.c \
       $(APP)/control/att_ctrl.c $(APP)/control/mixer.c $(APP)/control/mixer_left.c $(APP)/control/motor_layout.c $(APP)/control/motor_select.c $(APP)/control/motors.c $(APP)/app/ctrl_loop.c \
       $(APP)/filters/hover_est/hover_est.c $(APP)/control/hover_track.c $(APP)/app/imu_watch.c \
       $(APP)/control/rc_input.c $(APP)/drivers/rc/rc_crsf.c $(APP)/drivers/rc/rc_sbus.c $(APP)/drivers/rc/rc_ibus.c \
       $(APP)/drivers/rc/rc_dsm.c $(APP)/control/input_arb.c $(APP)/control/radio_fs.c $(APP)/control/rc_gone.c $(APP)/control/tof_watch.c $(APP)/control/esc_watch.c $(APP)/control/cal_sticks.c $(APP)/control/rc_switches.c $(APP)/control/pos_ctrl.c $(APP)/control/launch.c $(APP)/control/flip.c $(APP)/control/indoor_rules.c $(APP)/control/crash_detect.c $(APP)/control/floor_near.c $(APP)/control/land_lock.c $(APP)/control/flight_rec.c $(APP)/control/hover_timeout.c $(APP)/control/frame.c $(APP)/control/ctl_io.c $(APP)/control/ctl_law_cascade.c \
       $(APP)/drivers/vl53l1x/vl53l1x.c $(APP)/drivers/flow_bridge/flow_bridge.c \
       $(APP)/drivers/ublox/ubx.c $(APP)/app/gnss_nav.c $(APP)/app/boot_confirm.c \
       host_stubs.c test_main.c
INC  = -I$(APP)/log -I$(APP)/telemetry -I$(APP)/app -I$(APP)/control -I$(APP)/bsp -I$(APP)/filters/altitude_kf -I$(APP)/filters/hover_est -I$(APP)/filters/pos_est -I$(APP)/filters/declination -I$(APP)/filters/heading_watch -I$(APP)/drivers/rc \
       -I$(APP)/drivers/common -I$(APP)/drivers/vl53l1x -I$(APP)/drivers/flow_bridge \
       -I$(APP)/drivers/ublox -I$(APP)/drivers/teseo -I$(APP)/drivers/iis2mdc
CFLAGS = -std=c11 -O1 -g -Wall -Wextra -Wno-unused-parameter -DHOST_TEST \
         -DAPP_BLE_STATE_DECIM_DEFAULT=4 -fsanitize=address,undefined

# position from the GNSS and the IMU, with its log record
GPOS = $(APP)/app/gnss_pos.c $(APP)/log/log_nav.c $(addprefix $(APP)/filters/,pos_est/pos_est.c declination/declination.c heading_watch/heading_watch.c)
FLOW = ../../../01 - FLOW_FW
# both receivers of the GPS boards
TESEO = $(APP)/app/gnss_rx.c $(APP)/drivers/teseo/teseo.c $(APP)/drivers/teseo/teseo_pvt.c $(APP)/drivers/teseo/nmea.c
GNSS_SRC = $(APP)/app/ext_sens.c $(APP)/drivers/vl53l1x/vl53l1x.c $(APP)/drivers/flow_bridge/flow_bridge.c $(APP)/drivers/flow_bridge/flow_load.c \
           $(APP)/drivers/ublox/ubx.c $(APP)/drivers/ublox/m10.c $(APP)/drivers/iis2mdc/iis2mdc.c $(TESEO) \
           $(APP)/app/gnss_nav.c $(APP)/control/checks.c test_gnss.c
TES_SRC = $(filter-out test_gnss.c $(APP)/control/checks.c,$(GNSS_SRC)) teseo_model.c test_teseo.c
EXT_SRC = $(APP)/app/ext_sens.c $(APP)/drivers/vl53l1x/vl53l1x.c $(APP)/drivers/flow_bridge/flow_bridge.c $(APP)/drivers/flow_bridge/flow_load.c \
          $(APP)/drivers/ublox/ubx.c $(APP)/drivers/ublox/m10.c $(APP)/drivers/iis2mdc/iis2mdc.c $(TESEO) \
          "$(FLOW)/Core/Src/bridge.c" test_ext.c

PWR_SRC = $(filter-out test_main.c,$(SRC)) test_power.c
LOG_SRC = $(filter-out test_main.c,$(SRC)) \
          $(APP)/log/log_flash_ram.c $(APP)/log/log_nav.c \
          $(APP)/filters/heading_watch/heading_watch.c test_log.c
LINK_SRC = $(filter-out test_main.c,$(SRC)) $(APP)/log/log_flash_ram.c test_link.c

CTRL_SRC = $(APP)/control/att_ctrl.c $(APP)/control/mixer.c $(APP)/control/mixer_left.c $(APP)/control/motor_layout.c test_ctrl.c
RC_SRC = $(APP)/drivers/rc/rc_crsf.c $(APP)/drivers/rc/rc_sbus.c $(APP)/drivers/rc/rc_ibus.c $(APP)/drivers/rc/rc_dsm.c \
         $(APP)/control/rc_input.c $(APP)/control/input_arb.c $(APP)/control/radio_fs.c $(APP)/control/cal_sticks.c $(APP)/control/rc_switches.c test_rc.c
HOVER_SRC = $(APP)/filters/hover_est/hover_est.c $(APP)/control/hover_track.c $(APP)/control/alt_ctrl.c test_hover.c

# fc_core with the cascade law, the mixer and the altitude filter on the vertical plants of plant6.h
VERT_SRC = $(APP)/control/control_hooks.c $(APP)/telemetry/telemetry.c $(APP)/telemetry/proto_v2.c $(APP)/telemetry/app_link.c $(APP)/telemetry/app_time.c $(APP)/telemetry/bridge_link.c $(APP)/app/params.c \
           $(FC) $(addprefix $(APP)/control/,alt_ctrl.c att_ctrl.c mixer.c mixer_left.c motor_layout.c motor_select.c hover_track.c rc_input.c input_arb.c radio_fs.c \
             cal_sticks.c rc_switches.c pos_ctrl.c launch.c flip.c indoor_rules.c crash_detect.c floor_near.c land_lock.c flight_rec.c hover_timeout.c rc_gone.c tof_watch.c esc_watch.c frame.c ctl_io.c ctl_law_cascade.c) \
           $(APP)/filters/hover_est/hover_est.c $(APP)/filters/altitude_kf/alt_est.c \
           $(addprefix $(APP)/drivers/rc/,rc_crsf.c rc_sbus.c rc_ibus.c rc_dsm.c) test_vert.c

# the landing that is not given back, same simulation
LAND_SRC = $(filter-out test_vert.c,$(VERT_SRC)) test_land.c

# failsafes that need the drone in the loop: no sticks, ToF lost, higher floor, radio presets
FS_SRC = $(filter-out test_vert.c,$(VERT_SRC)) test_failsafe.c

# the same flight core on the 6-DOF plant: crash detection
CRASH_SRC = $(filter-out test_vert.c $(APP)/filters/altitude_kf/alt_est.c,$(VERT_SRC)) test_crash.c

# every motor layout: mixer, output maps, control loop on a board with 8 outputs
LAYOUT_SRC = $(filter-out test_vert.c,$(VERT_SRC)) $(APP)/app/ctrl_loop.c $(APP)/control/dshot.c $(APP)/control/dshot_out.c test_layout.c

# one ESC of two lost in flight: the whole control on a 6-DOF plant with eight motors
ESC_SRC = $(filter-out test_vert.c $(APP)/filters/altitude_kf/alt_est.c,$(VERT_SRC)) $(APP)/app/ctrl_loop.c test_esc.c

# one motor lost in flight, every layout
OUT_SRC = $(filter-out test_esc.c,$(ESC_SRC)) test_motor_out.c

# position on the GNSS: the same, with a receiver, wind and a compass that can be wrong
GPOS_SRC = $(filter-out test_esc.c,$(ESC_SRC)) $(GPOS) $(APP)/log/log_queue.c test_gnss_pos.c
# the same simulation: return to home, largest distance
RET_SRC = $(filter-out test_gnss_pos.c,$(GPOS_SRC)) test_return.c

BOOT = ../../Boot
MCB  = $(BOOT)/third_party/mcuboot
BOOT_SRC = $(BOOT)/port/flash_map.c $(BOOT)/src/keys.c \
           $(addprefix $(MCB)/boot/bootutil/src/,boot_record.c bootutil_area.c bootutil_find_key.c bootutil_img_hash.c \
             bootutil_img_security_cnt.c bootutil_loader.c bootutil_misc.c bootutil_public.c caps.c \
             fault_injection_hardening.c image_ecdsa.c image_validate.c loader.c swap_misc.c swap_move.c tlv.c) \
           $(addprefix $(MCB)/ext/tinycrypt/lib/source/,ecc.c ecc_dsa.c sha256.c utils.c ecc_platform_specific.c) \
           $(MCB)/ext/mbedtls-asn1/src/asn1parse.c $(MCB)/ext/mbedtls-asn1/src/platform_util.c \
           $(APP)/app/boot_confirm.c test_boot.c
BOOT_INC = -I$(APP)/app -I$(BOOT)/port -I$(MCB)/boot/bootutil/include -I$(MCB)/boot/bootutil/src \
           -I$(MCB)/ext/tinycrypt/lib/include -I$(MCB)/ext/mbedtls-asn1/include
BOOT_CFLAGS = -std=gnu11 -O1 -g -Wall -Wno-unused-function -DHOST_TEST -fsanitize=address,undefined \
              -ffunction-sections -Wl,--gc-sections \
              -DKEY_C='"$(abspath $(BOOT)/keys/dev_pubkey.c)"' -DMBEDTLS_CONFIG_FILE='"mbedtls/mbedtls_config.h"'

IEKF_SRC = $(APP)/filters/iekf/iekf.c $(APP)/filters/iekf/iekf_cov.c $(APP)/filters/iekf/so3.c $(APP)/filters/iekf/calib.c $(APP)/filters/iekf/accwin.c \
           $(APP)/app/est_pipeline.c $(APP)/app/est_config.c $(APP)/control/control_hooks.c test_iekf.c
HEAD_SRC = $(filter-out test_iekf.c,$(IEKF_SRC)) $(APP)/control/pos_ctrl.c test_heading.c
IEKF_INC = -I$(APP)/app -I$(APP)/filters/iekf -I$(APP)/control -I$(APP)/drivers/imu_lsm6dsv16x \
           -I$(APP)/drivers/common -I$(APP)/third_party/st_lsm6dsv16x
IEKF_CFLAGS = -std=c11 -O2 -g -Wall -Wextra -Wno-unused-parameter -DHOST_TEST -fsanitize=address,undefined

all: run
host_test: $(SRC) $(wildcard $(APP)/*/*.h)
	$(CC) $(CFLAGS) $(INC) $(SRC) -lm -o $@
run: host_test return_test ext_test flow_load_test gnss_test teseo_test boot_test power_test log_test link_test iekf_test cov_test i2c_test ctrl_test hover_test rc_test pos_test launch_test flip_test bridge_test app_time_test flight_loop_test vert_test crash_test heading_test compass_test land_test layout_test failsafe_test flow_test dshot_test esc_test motor_out_test esc_tlm_test imu_spare_test gnss_pos_test
	./host_test
	./ext_test
	./flow_load_test
	./gnss_test
	./teseo_test
	./boot_test
	./power_test
	./log_test
	./link_test
	./iekf_test
	./cov_test
	./i2c_test
	./ctrl_test
	./pos_test
	./flow_test
	./launch_test
	./flip_test
	./dshot_test
	./hover_test
	./vert_test
	./crash_test
	./heading_test
	./compass_test
	./land_test
	./layout_test
	./esc_test
	./motor_out_test
	./esc_tlm_test
	./imu_spare_test
	./failsafe_test
	./gnss_pos_test
	./return_test
	./rc_test
	./bridge_test
	./app_time_test
	./flight_loop_test
# The flight loop as the board runs it: app_main.c (built without HOST_TEST) on the board stubs, every module behind it.
# FLOOP_REF: commit whose app_main.c still holds the loop; `make flight_loop_ref` runs that file with the modules of
# this tree, writes flight_loop_ref.txt and checks that both give the same record, bit by bit. Three changes are made in
# it as in flight_loop.c: the loop rate after a restart of the estimator (firmware 0.20.0), the hold of the magnetometer
# indoors (0.21.0), the size of a flow count and the sign of its rotation (0.29.0).
# The battery of the former flight board, which this board never had, is taken out.
FLOOP_REF  = 135510f
FLOOP_SRC  = $(filter-out test_main.c,$(SRC)) $(filter-out $(APP)/control/control_hooks.c test_iekf.c,$(IEKF_SRC)) \
             $(FLOOP_NEW) $(APP)/app/tlm_build.c $(APP)/log/log_flash_ram.c $(APP)/drivers/imu_lsm6dsv16x/imu_lsm6dsv16x.c \
             $(APP)/third_party/st_lsm6dsv16x/lsm6dsv16x_reg.c test_flight_loop.c
FLOOP_INC  = -Istubs_board $(INC) $(IEKF_INC)
FLOOP_WRAP = imu_init imu_fifo_level lsm6dsv16x_xl_data_rate_set lsm6dsv16x_gy_data_rate_set est_init est_process \
             ctrl_attitude_step ctrl_rate_step alt_est_predict alt_est_saturated alt_est_baro alt_est_tof fc_service fc_vector_hold ctrl_service \
             fc_raise_event fc_imu_lost fsh_est_write fsh_cal_push batt_read log_q_put cd_step
FLOOP_CC   = $(CC) $(CFLAGS) -DMOTORS_ENABLE=1 $(FLOOP_INC)
FLOOP_LD   = $(addprefix -Wl$(comma)--wrap=,$(FLOOP_WRAP)) -lm
comma      = ,
FLOOP_NEW  = $(addprefix $(APP)/app/,flight_loop.c flow_tof.c sample_clock.c compass_sel.c imu_spare.c) $(GPOS)
flight_loop_test: $(FLOOP_SRC) $(APP)/app/app_main.c $(wildcard $(APP)/*/*.h stubs_board/*.h)
	$(FLOOP_CC) -UHOST_TEST -c $(APP)/app/app_main.c -o flight_loop_main.o
	$(FLOOP_CC) $(FLOOP_SRC) flight_loop_main.o $(FLOOP_LD) -o $@
flight_loop_lists:                                  # for Tests/target/perf_fw.py
	@printf '%s\n' "SRC $(FLOOP_SRC)" "INC $(patsubst -I%,%,$(FLOOP_INC))" "WRAP $(FLOOP_WRAP)"
flight_loop_ref: flight_loop_test
	git show $(FLOOP_REF):./$(APP)/app/app_main.c > flight_loop_old.c
	sed -i 's/s_est.vector_hold = fc_vector_hold();/& est_mag_hold(\&s_est, fc_mag_hold());/' flight_loop_old.c
	grep -q 'est_mag_hold' flight_loop_old.c
	sed -i 's/(s_est.win_count - winN)/(s_est.win_count < winN ? s_est.win_count : s_est.win_count - winN)/' flight_loop_old.c
	grep -q 'win_count < winN' flight_loop_old.c
	sed -i 's|0.0205f / x.dt_s|0.00205f / x.dt_s|; s|(fx - omega\[1\]) \* h, (fy + omega\[0\]) \* h|(fx + omega[1]) * h, (fy - omega[0]) * h|' flight_loop_old.c
	sed -i -e '/#include "batt_adc.h"/d' -e 's/APP_BATT_ADC && batt_adc_init() == 0/0/' -e 's/batt && APP_BATT_CURRENT ? PV2_S_CURRENT : 0u/0u/' \
	       -e '/^    if (batt) {/,/^    }/d' flight_loop_old.c
	! grep -q 'batt_adc\|APP_BATT' flight_loop_old.c
	grep -q '0.00205f / x.dt_s' flight_loop_old.c && grep -q 'fx + omega' flight_loop_old.c
	$(FLOOP_CC) -UHOST_TEST -DAPP_TLM_UART=1 -c flight_loop_old.c -o flight_loop_main.o
	$(FLOOP_CC) -DFLOOP_OLD $(filter-out $(FLOOP_NEW),$(FLOOP_SRC)) flight_loop_main.o $(FLOOP_LD) -o flight_loop_old
	./flight_loop_old --ref flight_loop_ref.txt
	./flight_loop_old --trace flight_loop_old.trace
	./flight_loop_test --trace flight_loop_new.trace
	cmp flight_loop_old.trace flight_loop_new.trace && wc -l flight_loop_new.trace
	./flight_loop_test
APP_TIME_SRC = $(addprefix $(APP)/telemetry/,app_time.c app_link.c bridge_link.c proto_v2.c telemetry.c) test_app_time.c
app_time_test: $(APP_TIME_SRC) $(wildcard $(APP)/telemetry/*.h)
	$(CC) $(CFLAGS) -I$(APP)/telemetry $(APP_TIME_SRC) -o $@

BRIDGE_SRC = $(addprefix $(APP)/telemetry/,bridge_link.c bridge_wb.c bridge_fc.c bridge_sup.c app_link.c app_time.c proto_v2.c telemetry.c) test_bridge.c
bridge_test: $(BRIDGE_SRC) $(wildcard $(APP)/telemetry/*.h)
	$(CC) $(CFLAGS) -I$(APP)/telemetry $(BRIDGE_SRC) -o $@
failsafe_test: $(FS_SRC) vert_sim.h plant6.h $(wildcard $(APP)/*/*.h $(APP)/filters/*/*.h)
	$(CC) $(CFLAGS) $(INC) $(FS_SRC) -lm -o $@
land_test: $(LAND_SRC) vert_sim.h plant6.h $(wildcard $(APP)/*/*.h $(APP)/filters/*/*.h)
	$(CC) $(CFLAGS) $(INC) $(LAND_SRC) -lm -o $@
vert_test: $(VERT_SRC) vert_sim.h plant6.h $(wildcard $(APP)/*/*.h $(APP)/filters/*/*.h)
	$(CC) $(CFLAGS) $(INC) $(VERT_SRC) -lm -o $@
layout_test: $(LAYOUT_SRC) vert_sim.h plant6.h $(wildcard $(APP)/*/*.h $(APP)/filters/*/*.h)
	$(CC) $(CFLAGS) -DMOTORS_N=8u $(INC) $(LAYOUT_SRC) -lm -o $@
esc_test: $(ESC_SRC) multi_sim.h plant6.h $(wildcard $(APP)/*/*.h $(APP)/filters/*/*.h)
	$(CC) $(CFLAGS) -DMOTORS_N=8u $(INC) $(ESC_SRC) -lm -o $@

motor_out_test: $(OUT_SRC) multi_sim.h plant6.h $(wildcard $(APP)/*/*.h $(APP)/filters/*/*.h)
	$(CC) $(CFLAGS) -DMOTORS_N=8u $(INC) $(OUT_SRC) -lm -o $@
gnss_pos_test: $(GPOS_SRC) gnss_sim.h multi_sim.h plant6.h $(wildcard $(APP)/*/*.h $(APP)/filters/*/*.h)
	$(CC) $(CFLAGS) -O2 -DMOTORS_N=8u $(INC) $(GPOS_SRC) -lm -o $@
return_test: $(RET_SRC) gnss_sim.h multi_sim.h plant6.h $(wildcard $(APP)/*/*.h $(APP)/filters/*/*.h)
	$(CC) $(CFLAGS) -O2 -DMOTORS_N=8u $(INC) $(RET_SRC) -lm -o $@
crash_test: $(CRASH_SRC) plant6.h $(wildcard $(APP)/*/*.h $(APP)/filters/*/*.h)
	$(CC) $(CFLAGS) $(INC) $(CRASH_SRC) -lm -o $@
rc_test: $(RC_SRC) $(wildcard $(APP)/drivers/rc/*.h $(APP)/control/rc_input.h)
	$(CC) $(CFLAGS) -I$(APP)/drivers/rc -I$(APP)/control -I$(APP)/telemetry $(RC_SRC) -lm -o $@
hover_test: $(HOVER_SRC) $(wildcard $(APP)/control/*.h $(APP)/filters/hover_est/*.h)
	$(CC) $(CFLAGS) -I$(APP)/control -I$(APP)/filters/hover_est $(HOVER_SRC) -lm -o $@
FLIP_SRC = $(APP)/control/flip.c $(APP)/control/att_ctrl.c $(APP)/control/mixer.c $(APP)/control/mixer_left.c $(APP)/control/motor_layout.c test_flip.c
flip_test: $(FLIP_SRC) $(APP)/control/flip.h plant6.h
	$(CC) $(CFLAGS) -I$(APP)/control -I$(APP)/telemetry $(FLIP_SRC) -lm -o $@
LAUNCH_SRC = $(APP)/control/launch.c $(APP)/control/att_ctrl.c $(APP)/control/mixer.c $(APP)/control/mixer_left.c $(APP)/control/motor_layout.c test_launch.c
launch_test: $(LAUNCH_SRC) $(APP)/control/launch.h plant6.h
	$(CC) $(CFLAGS) -I$(APP)/control -I$(APP)/filters/hover_est $(LAUNCH_SRC) -lm -o $@
POS_SRC = $(APP)/control/pos_ctrl.c test_pos.c
# optical flow from the raw counts to the position hold
FLOW_SRC = $(APP)/app/flow_tof.c $(APP)/app/params.c $(APP)/filters/altitude_kf/alt_est.c $(APP)/control/pos_ctrl.c test_flow.c
# the two compasses: flight loop, estimator and calibration on a simulated drone, the flight core is a stub
IMU_SPARE_SRC = $(APP)/app/imu_spare.c test_imu_spare.c
imu_spare_test: $(IMU_SPARE_SRC) $(APP)/app/imu_spare.h
	$(CC) $(CFLAGS) $(INC) $(IMU_SPARE_SRC) -lm -o $@

COMPASS_SRC = $(filter-out test_iekf.c,$(IEKF_SRC)) $(addprefix $(APP)/app/,flight_loop.c flow_tof.c sample_clock.c compass_sel.c imu_spare.c imu_watch.c fc_shared.c params.c) \
              $(addprefix $(APP)/control/,calib_mgr.c cal_compass.c cal_motors.c cal_sticks.c) $(APP)/filters/altitude_kf/alt_est.c \
              $(APP)/log/log_queue.c $(APP)/log/log_feed.c $(APP)/telemetry/telemetry.c $(APP)/telemetry/proto_v2.c $(GPOS) test_compass.c
compass_test: $(COMPASS_SRC) $(wildcard $(APP)/*/*.h $(APP)/*/*/*.h)
	$(CC) $(IEKF_CFLAGS) $(INC) $(IEKF_INC) $(COMPASS_SRC) -lm -o $@
flow_test: $(FLOW_SRC) $(wildcard $(APP)/app/*.h $(APP)/control/*.h $(APP)/filters/*/*.h)
	$(CC) $(CFLAGS) $(INC) $(FLOW_SRC) -lm -o $@
pos_test: $(POS_SRC) $(APP)/control/pos_ctrl.h
	$(CC) $(CFLAGS) -I$(APP)/control $(POS_SRC) -lm -o $@
# telemetry of the ESCs: bytes, turns on the wire, a motor that does not turn
ETLM_SRC = $(addprefix $(APP)/control/,esc_tlm.c spin_watch.c) test_esc_tlm.c
esc_tlm_test: $(ETLM_SRC) $(APP)/control/esc_tlm.h $(APP)/control/spin_watch.h
	$(CC) $(CFLAGS) -I$(APP)/control $(ETLM_SRC) -lm -o $@
DSHOT_SRC = $(APP)/control/dshot.c $(APP)/control/dshot_out.c test_dshot.c
dshot_test: $(DSHOT_SRC) $(wildcard $(APP)/control/dshot*.h)
	$(CC) $(CFLAGS) -I$(APP)/control $(DSHOT_SRC) -lm -o $@
ctrl_test: $(CTRL_SRC) $(wildcard $(APP)/control/*.h)
	$(CC) $(CFLAGS) -I$(APP)/control $(CTRL_SRC) -lm -o $@
log_test: $(LOG_SRC) $(wildcard $(APP)/*/*.h)
	$(CC) $(CFLAGS) $(INC) $(LOG_SRC) -lm -o $@
link_test: $(LINK_SRC) $(wildcard $(APP)/*/*.h)
	$(CC) $(CFLAGS) $(INC) $(LINK_SRC) -lm -o $@
power_test: $(PWR_SRC) $(wildcard $(APP)/*/*.h)
	$(CC) $(CFLAGS) $(INC) $(PWR_SRC) -lm -o $@
heading_test: $(HEAD_SRC) $(wildcard $(APP)/app/est_*.h $(APP)/app/app_config.h $(APP)/filters/iekf/*.h $(APP)/control/pos_ctrl.h)
	$(CC) $(IEKF_CFLAGS) $(IEKF_INC) $(HEAD_SRC) -lm -o $@
i2c_test: $(APP)/bsp/imu_i2c.c $(APP)/bsp/imu_i2c.h test_i2c.c $(wildcard stubs_i2c/*.h)
	$(CC) $(CFLAGS) -Istubs_i2c -I$(APP)/bsp -I$(APP)/drivers/common $(APP)/bsp/imu_i2c.c test_i2c.c -o $@
COV_SRC = $(addprefix $(APP)/filters/iekf/,iekf_cov.c so3.c) test_cov.c
cov_test: $(COV_SRC) $(APP)/filters/iekf/iekf_cov.h
	$(CC) $(CFLAGS) -I$(APP)/filters/iekf $(COV_SRC) -lm -o $@
iekf_test: $(sort $(IEKF_SRC)) $(wildcard $(APP)/*/*.h $(APP)/filters/iekf/*.h)
	$(CC) $(IEKF_CFLAGS) $(IEKF_INC) $(sort $(IEKF_SRC)) -lm -o $@
ext_test:
	$(CC) $(CFLAGS) $(INC) -I"$(FLOW)/Core/Inc" $(EXT_SRC) -lm -o $@
flow_load_test: $(APP)/app/ext_sens.c $(APP)/app/ext_sens.h $(wildcard $(APP)/drivers/flow_bridge/*) test_flow_load.c
	$(CC) $(CFLAGS) $(INC) $(APP)/app/ext_sens.c $(APP)/drivers/vl53l1x/vl53l1x.c $(wildcard $(APP)/drivers/flow_bridge/*.c) \
	  $(APP)/drivers/ublox/ubx.c $(APP)/drivers/ublox/m10.c $(APP)/drivers/iis2mdc/iis2mdc.c $(TESEO) test_flow_load.c -lm -o $@
boot_test: $(BOOT_SRC) $(BOOT)/port/acwing_flash_layout.h make_boot_images.sh
	./make_boot_images.sh
	$(CC) $(BOOT_CFLAGS) $(BOOT_INC) $(BOOT_SRC) -o $@
gnss_test: $(GNSS_SRC) $(wildcard $(APP)/drivers/ublox/*.h $(APP)/drivers/teseo/*.h $(APP)/drivers/iis2mdc/*.h $(APP)/app/ext_sens.h $(APP)/app/gnss_nav.h)
	$(CC) $(CFLAGS) $(INC) $(GNSS_SRC) -lm -o $@
teseo_test: $(TES_SRC) teseo_model.h $(wildcard $(APP)/drivers/teseo/*.h $(APP)/drivers/common/*.h $(APP)/app/*.h)
	$(CC) $(CFLAGS) $(INC) $(TES_SRC) -lm -o $@
clean:
	rm -rf boot_img; rm -f host_test return_test gnss_pos_test layout_test ext_test flow_load_test gnss_test teseo_test boot_test power_test log_test link_test iekf_test cov_test i2c_test ctrl_test hover_test rc_test pos_test launch_test flip_test bridge_test app_time_test flight_loop_test flight_loop_old flight_loop_old.c flight_loop_*.trace flight_loop_main.o vert_test crash_test heading_test compass_test land_test failsafe_test flow_test dshot_test esc_test motor_out_test esc_tlm_test frames.bin power_frames.bin log_sample.bin
.PHONY: all run clean ext_test flight_loop_ref
