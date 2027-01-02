# Host tests (protocol v2)

Builds the hardware-independent firmware modules with the host compiler and
runs them against simulated time, a simple vertical plant and RAM flash pages:

```
make          # build with AddressSanitizer/UBSan and run
```

Covered: ACK cache, flight core (arming, TAKEOFF/LAND/HOLD, auto-disarm,
app-link failsafe timings, flow lost, ceiling), vertical estimator, VL53L1X and
flow-bridge drivers, AppTask protocol (subscribe order, rates, parameters,
flash, CHECKS, KILL), BLE HI/LO ring priority.

A binary `gnss_test` checks the GNSS input (ADR 0014): the UBX parser, the M10 driver on a
simulated DDC target, the IIS2MDC, the ExtTask with the GPS board, the NAV fields and the GNSS checks.

A second binary, `ext_test`, checks the ExtTask logic (`app/ext_sens.c`):
probing, a board plugged in late, polling and a lost device found again. It
uses a VL53L1X register model and the real flow-bridge firmware logic
(`01 - FLOW_FW/Core/Src/bridge.c`) behind a simulated I²C bus.

`flow_load_test` loads the firmware of the flow board into a model of its chip (ADR 0022), with the power cut at every step.

Every frame the AppTask sends is written to `frames.bin`. To cross-check it
with the app decoders (`02 - Tools/02 - App/src/protocol`), parse it with the
app's `StreamParser` and `decodeFrame()` and re-encode each frame with the
matching `encode*()`: the bytes must be identical.

`esc_tlm_test` covers the telemetry of the ESCs and the rule of the motor that does not turn.

`imu_spare_test` covers the rules of the second IMU; the loop with two sensors is in `04 - FC_H7_FW/Tests/test_motors.c`.

`dshot_test` covers the DShot outputs: frames, timer ticks, DMA words, and the arming, test, command and KILL rules
against a model of an ESC.

`tones_test` covers the tones of the motors on the ground (`motor_tones.c`, `fc_tones.c`): which one, and when none.

`confirm_test` covers the confirmation of a new firmware after a healthy minute (ADR 0021).

`app_time_test` covers the time of the app in RC and HEARTBEAT: delays, bursts, drift and jumps of the phone clock.

`bridge_test` covers the link between the flight MCU and the BLE bridge (ADR 0016): both ends, with two clocks, on a
simulated wire that loses, corrupts and cuts frames; KILL, age limits, telemetry window, supervision.

`flight_loop_test` runs the loop of the ImuTask on a simulated board (`floop_board.c`), with all the modules behind
it, and compares it with `flight_loop_ref.txt`. After a change that alters the flight on purpose,
`./flight_loop_test --ref flight_loop_ref.txt` writes the reference again: see `03 - Docs/firmware/testing.md`.

`crash_test` flies the flight core on a 6-DOF plant and checks the crash detection both ways: normal and rough flights
must not stop the motors, crashes and grabs must. `./crash_test -v` prints the margins.

`guided_test` flies the orders of a program (ADR 0033): the module alone, then outdoors with the GNSS; whole flights indoors in `../sitl`.

`stand_test` holds the drone on the tuning stand (ADR 0030): the whole test on roll and pitch, refused starts, and everything that ends it at
many moments. Motors off in time, and no result from half a test. `./stand_test -v` prints the runs.

`esc_test` stops one ESC of two in flight on a 6-DOF plant with eight motors (X8, octo X): the drone must land on the other one,
and a broken current wire must change nothing. `./esc_test -v` prints the runs.

`motor_out_test` stops one motor in flight on hexa X, octo X, Y6 and X8, with the telemetry of the ESCs: the drone must fly on with the others,
and a telemetry wire that fails must take no motor away. `./motor_out_test -v` prints the runs. Both use the plant of `multi_sim.h`.

`power_test` covers the battery chain: estimator (`control/battery.c`),
BattTask signals and heartbeat, battery failsafes in the flight core, the
BATTERY calibration, CHECKS item 1, the POWER frame and the
configuration image. Its frames go to `power_frames.bin` for the same
cross-check.

`log_test` covers the flight log: on a simulated NOR memory,
the sector ring (wrap, re-mount, power loss), the record queues, the LogTask
policy, the USB download protocol and the BLE last-flight download through
the AppTask. It writes one downloaded log to
`log_sample.bin`; a copy is the input of the Python decoder test
(`02 - Tools/01 - Python/tests/data/flightlog_sample.bin`).
