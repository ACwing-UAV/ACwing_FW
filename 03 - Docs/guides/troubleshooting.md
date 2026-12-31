# Troubleshooting


| Symptom | Cause / action |
|---|---|
| LED1 blinking every 200 ms | `imu_init` failing: jumpers (Mode 3), I²C pins, power |
| No bytes at all | wrong COM port, port held by another program (`clear all`), firmware halted |
| Only `A5 A5 A5 …` | USART1 TX DMA without *Memory increment* |
| Bytes but no valid frame | baud mismatch or SYSCLK ≠ 64 MHz |
| One frame, then nothing | UART TX-complete callback not wired / USART1 IRQ disabled |
| Only STATUS frames | filter never started: `statusDiagnosis` (IMU init, no INT1, no mag from hub, board moving during calibration) |
| HardFault ~2 s after reset | unaligned float write into a packed telemetry struct ([Telemetry protocol](../firmware/telemetry.md)) |
| Attitude "converges slowly" in the viewer | viewer lagging: check the *lag* field; disable REPLAY or use `tlmCapture` |
| Yaw off by 180° | every sign of the compass map is reversed: `mag-check` says it → [Magnetometer calibration](../tools/mag-calibration.md) |
| Yaw moves when tilting | wrong `MAG_AXIS_MAP` / hard-iron → [Magnetometer calibration](../tools/mag-calibration.md) |
| `iekfAttitude` not found | run `initPath.m` (in `02 - Tools/00 - Matlab`) |
| Build errors with paths that no longer exist, after moving or re-cloning the project | stale makefiles in the local `Debug/` folder: delete it (or *Project → Clean*), re-import `00 - FC_FW` and build again |
| Comparison: "INIT of this boot was lost" | UART saturated during the capture; repeat |
| Euler plots jump by 180° | gimbal lock (|pitch| ≈ 90°); use the quaternion figure |
| `acwing-tools info`: IMU interrupts 0/s, gyro far below 960/s, tens of I²C errors/s; viewer below its rate with a growing `lag` and `lost 0` | INT1 stuck high: it is a *level* (FIFO ≥ watermark) and the EXTI is on the *rising edge*. One late read leaves the FIFO above the watermark, so no edge arrives any more and the task lives on its 5 ms timeout, with big reads, DMA timeouts and lost samples. Fixed in `ImuTask`: immediate re-read after a large read or a timeout wake-up, and a 12 ms DMA timeout. `s_drainReads` in *Live Expressions* counts the recoveries |
| `lag` grows slowly (about 1 %/s) with no loss; `acwing-tools info`: filter time behind the uptime | the gyro was integrated with the nominal 1/960 s for part of the samples, while the LSM6DSV16X runs on its own RC oscillator (916 Hz measured). Fixed: the sample period is measured over 2 s windows against the MCU clock and used for every sample. From firmware 0.15.1 the first 2 s use the factory trim of the part (`INTERNAL_FREQ_FINE`, 0.13 % per LSB, `s_imu.odr_fine`) instead of the nominal 960 Hz. `s_odrHz` in *Live Expressions* shows the period in use. Bench NUCLEO (#68): `odr_fine` −35 gives 916.32 Hz, 915.92 Hz measured over 30 s |
| Armed on the bench, then "Disarmed" by itself after about 10 s | by design: armed on the ground with no take-off within 10 s (`FC_NO_TAKEOFF_MS`), or 3 s with the app silent (`FC_GROUND_DISARM_MS`). From firmware 0.16.3 the toast says which (EVENT DISARMED `arg`, `PV2_DISARM_*`) |
| Motor test: "Not done: motor outputs disabled in this firmware" (an older app said "The drone refused the command") | Debug and Release keep the motor outputs off (`MOTORS_ENABLE` 0): build the **Debug-Motors** configuration (launch `ACwing_FC_FW Debug-Motors`) for PWM on the motor pins, props off |
| Motor test wizard: "The drone refused the command" right after "Start motor test", with `MOTORS_ENABLE` 1 | firmware before 0.16.4 had no MOTORS calibration procedure (`CAL_START(7)` → `UNSUPPORTED`, no reason): update the firmware |
| Motor test: "No, reverse it" → "brushed motors turn one way only" | the brushed 8520 motors cannot be reversed in software: swap the two wires of that motor, or fit the motor of the other direction (CW and CCW differ) |
| Motor outputs in the IDE: how to turn them on | use the **Debug-Motors** configuration (`MOTORS_ENABLE=1`) and its launch, not a define added to Debug: `check_cubemx.py` refuses `MOTORS_ENABLE` in any other configuration, so a bench or flight build never drives the motor pins by accident ([Building and flashing](../firmware/build.md)) |
| Arm refused: "IMU & level (not ready)" and "calibration" failing | the accelerometer was never calibrated: Settings › Calibration › Accelerometer (6 positions), then Level trim |
