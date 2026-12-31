# Firmware architecture

The flight firmware runs FreeRTOS on the **STM32H743** (Cortex-M7, 400 MHz). Bluetooth is on a second MCU, the module
**STM32WB5MMG**, reached over a serial link ([Link to the BLE bridge](bridge-link.md)). The shared flight code is in
`00 - FC_FW/App`, the code of the board in `04 - FC_H7_FW` ([STM32H743 firmware](h7.md)).

**It has never run on hardware.** Priorities, stacks and rates below come from the code, not from a measurement.

This page shows the tasks, the data paths between them and the layering of the
code. The protocol with the app, the flight core and the sensors have their
own pages: [ACwing Pilot protocol v2](protocol-v2.md),
[Flight core](flight-core.md) and [Sensors and expansion boards](sensors.md).

## Tasks and data paths

```mermaid
flowchart TB
  INT1(["LSM6DSV16X INT1<br/>FIFO threshold, 480 Hz"]) -- "interrupt:<br/>time stamp + thread flag" --> IMU

  subgraph CPU["STM32H743 · Cortex-M7 · FreeRTOS"]
    IMU["<b>imu</b> · Realtime<br/>FIFO → IEKF → altitude KF<br/>flight core ~250 Hz"]
    LINK["<b>link</b> · High<br/>serial link, supervision<br/>of the bridge"]
    RC["<b>rc</b> · AboveNormal, 2 ms<br/>radio receiver"]
    BAT["<b>batt</b> · Normal, 20 ms<br/>battery monitor"]
    APPT["<b>app</b> · BelowNormal, 5 ms<br/>commands, params, flash,<br/>calibrations, CHECKS, v2 frames"]
    SENS["<b>sens</b> · BelowNormal, 10 ms<br/>barometer and compass"]
    EXT["<b>ext</b> · BelowNormal, 10 ms<br/>ToF, flow, GPS on Qwiic"]
    LOG["<b>log</b> · Low, 10 ms<br/>flight log, USB"]
  end
  WB[["STM32WB5MMG<br/>BLE bridge"]]

  IMU -- "STATE, INIT, STATUS<br/>(LO ring)" --> LINK
  APPT -- "HI ring" --> LINK
  LINK <-- "USART3" --> WB
  LINK --> AL["app_link<br/>time stamp · RC latest value ·<br/>command SPSC"]
  AL -- "silence, RC" --> IMU
  AL -- commands --> APPT
  RC -- "sticks, switches" --> IMU
  APPT -- "core commands (SPSC)" --> IMU
  IMU -- "results, events,<br/>state snapshot" --> APPT
  IMU -- "estimator snapshot (latest value),<br/>calibration samples (SPSC)" --> APPT
  APPT -- "calibration to apply (SPSC)" --> IMU
  SENS -- "newest baro and compass sample" --> IMU
  EXT -- "ToF / flow samples (SPSC),<br/>GNSS, GPS compass" --> IMU
  BAT -- "level changes (SPSC),<br/>heartbeat" --> IMU
  BAT -- "battery snapshot (latest value)" --> APPT
  IMU -- "log records (SPSC ring)" --> LOG
  BAT -- "log records (SPSC ring)" --> LOG
  IMU -- "telemetry (ring)" --> LOG
  LOG <-- "USB CDC" --> USB(["PC tools"])
```

Every arrow between tasks is either a **lock-free single-producer
single-consumer queue** (`telemetry/spsc.h`) or a **latest value** (`telemetry/latest.h`). No task
ever waits on another, and nothing in the ImuTask waits on BLE.

A latest value has two copies: the writer fills the free one, then points to it. The ImuTask interrupts every other task, also in
the middle of a write, and finds the value before, whole. Until FW 0.50.3 it could find "being written" and no value,
which the flight core took for a lost radio (found by review and simulation, never seen in flight).

| Task | Priority | Stack | Rate | Owns |
|---|---|---|---|---|
| imu | Realtime | 4 KB | IMU interrupt (480 Hz), flight core every 4 ms | IMUs, IEKF and altitude filter state, flight state, motor outputs |
| link | High | 1 KB | frames of the bridge | USART3, reset of the bridge |
| sup | High | 512 B | – | watchdog: fed while the ImuTask reports in time; disarmed, also LED, report and link |
| rc | AboveNormal | 768 B | 2 ms | receiver port, protocol decoder ([RC receiver](rc.md)) |
| batt | Normal | 768 B | 20 ms | battery estimator ([Battery](battery.md)) |
| led | Normal | 512 B | – | LEDs and buzzer ([alarms](h7.md#leds-and-buzzer)) |
| app | BelowNormal | 2 KB | 5 ms | ACK cache, parameters, configuration flash, calibration fits, HI ring producer |
| sens | BelowNormal | 1 KB | 10 ms | I2C2: barometer, compass |
| ext | BelowNormal | 1 KB | 10 ms | the Qwiic devices (probe, poll) |
| log | Low | 2 KB | 10 ms (1 ms while downloading) | microSD card, log store, USB link ([Flight log](logging.md)) |
| fw | Low | – | during an update | received firmware image ([ADR 0024](../decisions/0024-firmware-transfer.md)) |
| report | Low | 1 KB | 1 s | text console of the NUCLEO |

The console prints the stack never used by each task: check it on the first board, and keep about twice the peak.

## One IMU interrupt, step by step

```mermaid
sequenceDiagram
  autonumber
  participant ISR as INT1 interrupt
  participant IMU as ImuTask
  participant EST as est_pipeline
  participant AKF as alt_est
  participant FC as fc_core
  ISR->>IMU: thread flag (+ time stamp)
  IMU->>IMU: FIFO level (2 B), SPI DMA burst N×7 B
  IMU->>IMU: parse tags · apply calibration (gyro bias, acc offset/scale) · baro and compass of the sens task
  IMU->>EST: est_process(events, dt measured against the MCU clock)
  loop every gyro step (960 Hz)
    EST->>EST: IEKF propagation · ctrl_rate_step()
  end
  EST->>EST: every 4 steps: acc update · ctrl_attitude_step()
  EST->>AKF: on_state (240 Hz): alt_est_predict(a_z)
  EST->>EST: mag update when a new sample has arrived
  IMU->>FC: every 4 ms: calibrations to apply, ToF/flow samples, fc_service()
  IMU->>IMU: report to the watchdog
```

- `ctrl_rate_step()` runs right after the propagation, **before** the Kalman
  corrections, to minimise the gyro → motor latency.
- The IMU period is measured against the MCU crystal over 2 s windows, as
  explained in [IEKF on the microcontroller](../theory/iekf-embedded.md).
- After a read that left the FIFO above the watermark, the task reads again
  at once. INT1 is a level on an edge-triggered interrupt, so this keeps the
  edges coming (see [Troubleshooting](../guides/troubleshooting.md)).

## Code layers

```mermaid
flowchart TB
  subgraph H7["04 - FC_H7_FW/app · tasks and glue of the board"]
    A0["main · imu_task · link_task · sens_task · usb_board<br/>motor_out · log_board · journal · fw_update"]
  end
  subgraph APPL["00 - FC_FW/App/app · tasks shared by every board"]
    A1["app_task · ext_sens · batt_task · log_task · rc_task<br/>params · cfg_store"]
  end
  subgraph LOGIC["portable logic (no HAL, no RTOS, host-tested)"]
    L["app/ (portable part)<br/>flight_loop · flow_tof · board_temp · sample_clock · est_pipeline<br/>ctrl_loop · imu_watch · fc_shared"]
    C["control/<br/>fc_core · alt_ctrl · calib_mgr · checks · battery"]
    LG["log/<br/>log_store · log_queue · log_feed"]
    F["filters/<br/>iekf/ · altitude_kf/"]
    T["telemetry/<br/>proto_v2 · app_link · tlm_ble · ack_cache · usb_link · spsc"]
    D["drivers/<br/>imu_lsm6dsv16x · vl53l1x · flow_bridge"]
  end
  subgraph BOARD["04 - FC_H7_FW/bsp · registers of the STM32H743"]
    B["spi · i2c_bus · dshot_tim · adc_meas · sdmmc · usb_otg<br/>esc_uart · rc_uart · link_uart · clock · watchdog · fault"]
  end
  H7 --> APPL
  H7 --> BOARD
  APPL --> LOGIC
  D -. "bus as function pointers" .-> B
```

- The modules in the middle layer can be compiled by any C compiler. That is
  what `00 - FC_FW/Tests/host` does: see [Testing](testing.md).
- `drivers/` and `bsp/` are separate on purpose: the reasons are in
  [ADR 0005](../decisions/0005-drivers-and-bsp.md). `App/bsp` holds only the headers that the board has to implement and
  the USB CDC device above the driver.

### The flight loop

`app/flight_loop.c` is the loop of the ImuTask, the same on every board. One `floop_step()`:

1. feeds the watchdog, unless the IMU has been lost for too long while disarmed;
2. every 4 ms: calibrations, ToF and flow (`flow_tof.c`), `fc_service()`, the rate-loop watchdog `ctrl_service()`, the
   flight log and the published estimate;
3. runs the IMU watch: event, disarm, restart of the IMU;
4. waits for the IMU interrupt, reads and decodes the FIFO, corrects the samples, measures the sample period
   (`sample_clock.c`);
5. calls `est_process()`, which calls the rate loop at every gyro step, and the altitude prediction and the attitude
   loop at every accelerometer window. The mixer and the motors are at the end of the rate step (`ctrl_loop.c`).

The board gives it eight functions (`floop_board_t`: clock, cycle counter, wait for the interrupt, burst read, IMU
restart, watchdog feed, two telemetry callbacks) and its rates (`floop_cfg_t`): `app/imu_app.c` in `04 - FC_H7_FW`. The gyro step rate is free, 960 Hz here; the accelerometer windows stay at 240 Hz (`FLOOP_ACC_HZ`), because the
low-pass gains of the loop are written for it. The filter constants of `est_config.c` still follow `app_config.h`: a
board with other rates needs its own values there.

The state that the flight core gets is built at every service, never kept: a validity flag that the altitude filter
clears reaches `fc_service()` at the next service.

## Safety isolation

- **The flight core owns the flight state.** `fc_core.c` runs only in the
  ImuTask. A stalled bridge, AppTask or flash write cannot delay a
  failsafe.
- **The app-link timer is refreshed only by CMD frames** (RC, HEARTBEAT or any
  command). Each frame stores its arrival time from the kernel tick,
  the clock of the flight core.
  Connection events, notifications and link-layer traffic do not refresh it. A
  GAP disconnection can only start the failsafe earlier.
- **Watchdog.** 100 ms, fed only when every registered task has reported within its limit. The flight core is also told
  "estimate not usable" when no gyro sample has arrived for 50 ms.
- **AppTask watched** (`fc_app_alive()`, FW 0.27.0). RC and HEARTBEAT do not pass through the AppTask, so with a stopped
  AppTask the link looked healthy while LAND and DISARM were no longer executed. Now its silence counts as the silence
  of the app: failsafe in the air, disarm on the ground. Disarmed and silent for 10 s (a flash save takes less) → the
  watchdog is no longer fed.
- **KILL before the queue** (FW 0.27.0). It is recognised where the frame arrives and executed at the next step of the
  flight core, at most 4 ms later, also with the command queue full or the AppTask stopped.
- **Faults** (`bsp/fault.c`). A HardFault, an NMI, a failed `configASSERT`, a stack overflow or a task that cannot be
  created do the same thing: stop frames to the ESCs, motor pins low, a record in the backup SRAM, reset. If one of them happens in the air the drone
  falls: a CPU that has failed cannot fly it. The next start sends EVENT 52 `FC_RESTARTED` at every connection until
  the first ARM. The same event tells a watchdog reset, and a reset while armed (supply dip).

  Bench check (props off), with the debugger: `g_dbg_app_stop = 1` stops the AppTask.
- **IMU watch** (`app/imu_watch.c`, FW 0.16.9, #106). No gyro sample for 50 ms means the IMU is lost. A sensor once
  stopped for good after bus errors, and nothing noticed. When the IMU is lost:
  - EVENT 45 `IMU_LOST` (ERROR); CHECKS item IMU goes FAIL;
  - armed → disarm (cause 7 `IMU`): without gyro there is nothing to stabilise with, and the motors must not
    restart mid-air with a re-initialised estimator;
  - every 250 ms, SPI and DMA set up again and IMU re-init;
  - samples flowing again for 100 ms → EVENT 46 `IMU_RECOVERED` (arg = outage ms), estimator restarted (~2 s still);
  - samples that come back by themselves, before a re-init has succeeded, do not count: the attitude across the gap is
    unknown, so the re-init and the estimator restart always happen;
  - disarmed and still lost after 5 s → the watchdog is no longer fed and resets the MCU.

  A second IMU takes over first, after 10 ms and only while armed ([Two IMUs](sensors.md#two-imus)).
- **One read that never ends**: every wait on the bus has a limit, and the next read starts from a clean bus.
- **Flash or armed** (firmware 0.32.0). `fc_flash_begin()` gives the configuration flash to the AppTask only while disarmed,
  and ARM and LAUNCH are refused until `fc_flash_end()`.

  Bench check: `g_dbg_imu_off = 1` with the debugger switches the IMU off by register.
- **Separate buses.** The IMU has its own SPI. A hung Qwiic device or barometer delays only its own task.
- **Flash writes** happen only when disarmed (parameter save, calibration save,
  name, the charge of the last flight). The code runs from bank 1 and the
  configuration is in bank 2, so an erase does not stop the CPU ([ADR 0017](../decisions/0017-h7-flash-map-and-configuration-journal.md)).
- **Battery.** The BattTask measures and signals; the flight core decides.
  The task is not in the watchdog, so the flight core watches the
  BattTask heartbeat and treats a silence over 1 s as "battery unknown"
  ([ADR 0007](../decisions/0007-battery-task.md)).
- **Log.** Producers write into their own lock-free rings and never wait; a
  full ring drops records and counts them. Only the LogTask touches the log
  flash ([ADR 0008](../decisions/0008-flash-log-and-usb-cdc.md)).

The reasoning behind these choices is in
[ADR 0003](../decisions/0003-flight-core-in-imu-task.md).
