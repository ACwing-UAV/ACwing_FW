# Firmware architecture

The flight-controller firmware (`00 - FC_FW`) runs FreeRTOS on the Cortex-M4F
core of the STM32WB55. The BLE stack runs on the Cortex-M0+ core (CPU2).
This page shows the tasks, the data paths between them and the layering of the
code. The protocol with the app, the flight core and the sensors have their
own pages: [ACwing Pilot protocol v2](protocol-v2.md),
[Flight core](flight-core.md) and [Sensors and expansion boards](sensors.md).

## Tasks and data paths

```mermaid
flowchart TB
  INT1(["LSM6DSV16X INT1<br/>FIFO threshold, 480 Hz"]) -- "EXTI ISR:<br/>DWT stamp + thread flag" --> IMU

  subgraph CPU1["Cortex-M4F · FreeRTOS"]
    IMU["<b>ImuTask</b> · Realtime<br/>FIFO → IEKF → altitude KF<br/>flight core ~250 Hz<br/><i>feeds the IWDG</i>"]
    TLM["<b>TelemetryTask</b> · BelowNormal<br/>STATE / INIT / STATUS"]
    APPT["<b>AppTask</b> · BelowNormal, 5 ms<br/>commands, params, flash,<br/>calibrations, CHECKS, v2 frames"]
    EXT["<b>ExtTask</b> · BelowNormal, 10 ms<br/>ToF + flow bridge on Qwiic"]
    BAT["<b>BattTask</b> · Normal, 20 ms<br/>ADC, battery monitor"]
    LOG["<b>LogTask</b> · Low, 10 ms<br/>flight log, USB commands"]
    BLETX["<b>BleTxThread</b><br/>GATT notifications"]
  end
  CPU2[["Cortex-M0+ · BLE stack"]]

  IMU -- "qTlm (16 frames)" --> TLM
  TLM -- "LO ring" --> BLETX
  TLM -- "UART DMA" --> VCP(["ST-LINK VCP → PC"])
  APPT -- "HI ring" --> BLETX
  BLETX -- IPCC --> CPU2
  CPU2 -- "CMD write<br/>(HCI thread)" --> LINK["app_link<br/>time stamp · RC seqlock ·<br/>command SPSC"]
  LINK -- "silence, RC" --> IMU
  LINK -- commands --> APPT
  APPT -- "core commands (SPSC)" --> IMU
  IMU -- "results, events,<br/>state snapshot" --> APPT
  IMU -- "estimator snapshot (seqlock),<br/>calibration samples (SPSC)" --> APPT
  APPT -- "calibration to apply (SPSC)" --> IMU
  EXT -- "ToF / flow samples (SPSC)" --> IMU
  BAT -- "level changes (SPSC),<br/>heartbeat" --> IMU
  BAT -- "battery snapshot (seqlock)" --> APPT
  IMU -- "log records (SPSC ring)" --> LOG
  BAT -- "log records (SPSC ring)" --> LOG
  LOG <-- "USB CDC" --> USB(["PC: acwing-tools log"])
```

Every arrow between tasks is either a **lock-free single-producer
single-consumer queue** (`telemetry/spsc.h`) or a **seqlock snapshot**. No task
ever waits on another, and nothing in the ImuTask waits on BLE.

| Task | Priority | Stack (peak measured) | Rate | Owns |
|---|---|---|---|---|
| ImuTask | Realtime | 3 KB (1344 B) | IMU interrupt (480 Hz), flight core every 4 ms | IMU, IEKF and altitude filter state, flight state, IWDG |
| TelemetryTask | BelowNormal | 1 KB (428 B) | queue-driven, STATUS 10 Hz | UART DMA, LO BLE ring producer |
| AppTask | BelowNormal | 2 KB (832 B) | 5 ms | ACK cache, parameters, flash image, calibration fits, HI BLE ring producer |
| ExtTask | BelowNormal | 1 KB (356 B) | 10 ms | the Qwiic devices (probe, poll) |
| BattTask | Normal | 768 B | 20 ms | ADC1, battery estimator ([Battery](battery.md)) |
| LogTask | Low | 2 KB (1292 B, USB download) | 10 ms (1 ms while downloading) | log flash, log store, USB link ([Flight log](logging.md)) |
| BleTxThread | (BLE glue) | 1 KB (532 B) | 10 ms flush | BLE ring consumer, notifications |

Peaks from the STM32CubeIDE FreeRTOS Task List (*Toggle Stack Checking*) on the NUCLEO, after calibrations,
PARAM_SAVE, a USB log download, the motor test and arming (issue #61); the rule is about twice the peak. The ST BLE
tasks are sized the same way in the USER CODE of `Core/Inc/app_conf.h`: HCI_USER_EVT 2 KB (636 B), SHCI_USER_EVT
1.5 KB (740 B), ADV_UPDATE 1 KB (172 B). The Heart Rate task of the CubeMX template is deleted at start
(`hrs_app.c`, USER CODE): its 2.5 KB go back to the heap. `check_cubemx.py` keeps both after a regeneration.

## One IMU interrupt, step by step

```mermaid
sequenceDiagram
  autonumber
  participant ISR as EXTI ISR
  participant IMU as ImuTask
  participant EST as est_pipeline
  participant AKF as alt_est
  participant FC as fc_core
  ISR->>IMU: thread flag (+ DWT time stamp)
  IMU->>IMU: FIFO level (2 B), DMA burst N×7 B
  IMU->>IMU: parse tags · apply calibration (gyro bias, acc offset/scale) · baro → alt_est_baro
  IMU->>EST: est_process(events, dt measured against the MCU clock)
  loop every gyro step (960 Hz)
    EST->>EST: IEKF propagation · ctrl_rate_step()
  end
  EST->>EST: every 4 steps: acc update · ctrl_attitude_step()
  EST->>AKF: on_state (240 Hz): alt_est_predict(a_z)
  EST->>EST: mag update when a new sample is in the FIFO
  IMU->>FC: every 4 ms: calibrations to apply, ToF/flow samples, fc_service()
  IMU->>IMU: feed the IWDG
```

- `ctrl_rate_step()` runs right after the propagation, **before** the Kalman
  corrections, to minimise the gyro → motor latency.
- The IMU period is measured against the MCU crystal over 2 s windows, as
  explained in [IEKF on the microcontroller](../theory/iekf-embedded.md).
- After a read that left the FIFO above the watermark, the task reads again
  at once. INT1 is a level on an edge-triggered EXTI, so this keeps the edges
  coming (see [Troubleshooting](../guides/troubleshooting.md)).

## Code layers

```mermaid
flowchart TB
  subgraph APPL["app/ · tasks and glue"]
    A1["app_main · app_task · ext_sens · batt_task · log_task<br/>params · cfg_store"]
  end
  subgraph LOGIC["portable logic (no HAL, no RTOS, host-tested)"]
    L["app/ (portable part)<br/>flight_loop · flow_tof · sample_clock · est_pipeline<br/>ctrl_loop · imu_watch · fc_shared"]
    C["control/<br/>fc_core · alt_ctrl · calib_mgr · checks · battery"]
    LG["log/<br/>log_store · log_queue · log_feed"]
    F["filters/<br/>iekf/ · altitude_kf/"]
    T["telemetry/<br/>proto_v2 · app_link · tlm_ble · ack_cache · usb_link · spsc"]
    D["drivers/<br/>imu_lsm6dsv16x · vl53l1x · flow_bridge · w25q"]
  end
  subgraph BOARD["bsp/ · STM32WB55, HAL, FreeRTOS"]
    B["imu_i2c · ext_i2c · ble_tlm_svc · cfg_flash_wb<br/>batt_adc · usb_cdc + usb/ (ST USB device)"]
  end
  HAL[["CubeMX: HAL · FreeRTOS · STM32_WPAN"]]
  APPL --> LOGIC
  APPL --> BOARD
  D -. "bus as function pointers" .-> B
  BOARD --> HAL
```

- The modules in the middle layer can be compiled by any C compiler. That is
  what `00 - FC_FW/Tests/host` does: see [Testing](testing.md).
- `drivers/` and `bsp/` are separate on purpose: the reasons are in
  [ADR 0005](../decisions/0005-drivers-and-bsp.md).
- Porting to the ACwing FC rev A (IMU on SPI, compass and baro on the sensor
  hub, I²C1 only for the expansion bus) changes `bsp/` and the CubeMX project,
  not the logic.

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
restart, watchdog feed, two telemetry callbacks) and its rates (`floop_cfg_t`). `app_main.c` is this board code for the
WB55. The gyro step rate is free, 960 Hz here; the accelerometer windows stay at 240 Hz (`FLOOP_ACC_HZ`), because the
low-pass gains of the loop are written for it. The filter constants of `est_config.c` still follow `app_config.h`: a
board with other rates needs its own values there.

The state that the flight core gets is built at every service, never kept: a validity flag that the altitude filter
clears reaches `fc_service()` at the next service.

## Safety isolation

- **The flight core owns the flight state.** `fc_core.c` runs only in the
  ImuTask. A stalled BLE stack, CPU2, AppTask or flash write cannot delay a
  failsafe.
- **The app-link timer is refreshed only by CMD frames** (RC, HEARTBEAT or any
  command). Each frame stores its arrival time from the kernel tick,
  the clock of the flight core.
  Connection events, notifications and link-layer traffic do not refresh it. A
  GAP disconnection can only start the failsafe earlier.
- **Watchdog.** IWDG at 0.5 s, fed only by the ImuTask loop and frozen when the
  debugger halts the core. The flight core is also told "estimate not usable"
  when no gyro sample has arrived for 50 ms.
- **AppTask watched** (`fc_app_alive()`, FW 0.27.0). RC and HEARTBEAT arrive in the BLE context, so with a stopped
  AppTask the link looked healthy while LAND and DISARM were no longer executed. Now its silence counts as the silence
  of the app: failsafe in the air, disarm on the ground. Disarmed and silent for 10 s (a flash save takes less) → the
  IWDG is no longer fed.
- **KILL before the queue** (FW 0.27.0). It is recognised where the frame arrives and executed at the next step of the
  flight core, at most 4 ms later, also with the command queue full or the AppTask stopped.
- **Faults** (`bsp/fault.c`, FW 0.27.0). The timer goes on making the PWM when the code stops. So a HardFault, an NMI, a
  failed `configASSERT`, `Error_Handler`, a stack overflow or a task that cannot be created do the same thing: motor
  pins low as GPIO, a record in RAM (`.noinit`, with a checksum), reset. If one of them happens in the air the drone
  falls: a CPU that has failed cannot fly it. The next start sends EVENT 52 `FC_RESTARTED` at every connection until
  the first ARM. The same event tells a watchdog reset, and a reset while armed (supply dip). With a debugger attached
  the core halts at the place instead of the reset, with the motors already off.

  Bench check (props off), in Live Expressions: `g_dbg_fault = 1` makes a real fault in the ImuTask, `g_dbg_app_stop = 1`
  stops the AppTask.
- **IMU watch** (`app/imu_watch.c`, FW 0.16.9, #106). No gyro sample for 50 ms means the IMU is lost. On the bench
  the sensor once stopped for good after I²C errors, and nothing noticed. When the IMU is lost:
  - EVENT 45 `IMU_LOST` (ERROR); CHECKS item IMU goes FAIL;
  - armed → disarm (cause 7 `IMU`): without gyro there is nothing to stabilise with, and the motors must not
    restart mid-air with a re-initialised estimator;
  - every 250 ms, I²C bus recovery (9 SCL clocks + STOP, peripheral re-init, `imu_i2c_recover`) and IMU re-init;
  - samples flowing again for 100 ms → EVENT 46 `IMU_RECOVERED` (arg = outage ms), estimator restarted (~2 s still);
  - samples that come back by themselves, before a re-init has succeeded, do not count: the attitude across the gap is
    unknown, so the re-init and the estimator restart always happen;
  - disarmed and still lost after 5 s → the IWDG is no longer fed and resets the MCU.

  On the STM32H743 a second IMU takes over first, after 10 ms and only while armed ([Two IMUs](sensors.md#two-imus)).
- **One read that never ends** (`bsp/imu_i2c.c`, firmware 0.32.0) restarts the I²C at once, and the next read is good.
  Before, the HAL stayed busy and every read failed until the watch above: 50 ms, so a single error disarmed the drone.
- **Flash or armed** (firmware 0.32.0). An erase stops the CPU for some 22 ms. `fc_flash_begin()` gives the internal flash
  to the AppTask only while disarmed, and ARM and LAUNCH are refused until `fc_flash_end()`.

  Bench check: `g_dbg_imu_off = 1` in Live Expressions switches the IMU off by register.
- **Bus sharing.** On the bench the ACwing Flow devices share I²C1 with the
  IMU. Every transaction takes a mutex with priority inheritance, so the
  ImuTask waits at most for one short expansion transaction, a few hundred
  microseconds. On the ACwing FC the IMU is on SPI and the lock is
  uncontended.
- **Flash writes** happen only when disarmed (parameter save, calibration save,
  name, the charge of the last flight). On the WB55 they are coordinated with CPU2 through the hardware
  semaphores (`bsp/cfg_flash_wb.c`). The configuration lives in two A/B pages
  at the top of the flash, with a sequence number and a CRC32.

- **Battery.** The BattTask measures and signals; the flight core decides.
  Because the IWDG is fed only by the ImuTask, the flight core watches the
  BattTask heartbeat and treats a silence over 1 s as "battery unknown"
  ([ADR 0007](../decisions/0007-battery-task.md)).
- **Log.** Producers write into their own lock-free rings and never wait; a
  full ring drops records and counts them. Only the LogTask touches the log
  flash ([ADR 0008](../decisions/0008-flash-log-and-usb-cdc.md)).

The reasoning behind these choices is in
[ADR 0003](../decisions/0003-flight-core-in-imu-task.md).

## I²C budget

Each interrupt reads about 2 status bytes and about 5 FIFO words (35 B). That
takes about 1 ms per cycle at 400 kHz, which is fine at 960 Hz but not at
1920 Hz, and about 0.4 ms at 1 MHz Fast-mode Plus. The DMA frees the CPU, but
the transfer time is latency on the rate loop. If unexpected FIFO tags appear
(`ps.unknown`), switch from one burst to word-by-word reads.

## Pin map of the bench (UM3239, UM2435)

| Signal | IKS4A1 | Arduino | STM32WB55 |
|---|---|---|---|
| I²C SCL | CN5-10 | D15 | PB8 (I2C1) |
| I²C SDA | CN5-9 | D14 | PB9 (I2C1) |
| LSM6DSV16X INT1 | CN9-6 | D5 | PA15 (EXTI15, label `IMU_INT1`) |
| ST-LINK VCP | — | — | PB6/PB7 (USART1) |

IKS4A1 **Mode 3**: J4 and J5 on 5-6 only. The LIS2MDL and the LPS22DF are then
behind the LSM6DSV16X sensor hub. PA15 is also JTDI, so debug must be *Serial
Wire*. The ACwing Flow board, if used on the bench, goes on the same
I²C1 (D14/D15) with a Qwiic cable.

**Motors (prepared, disabled).** `motors.c` writes the duty through the board binding `bsp/motor_pwm.c`:
TIM2 CH1–CH4 on PA0–PA3, 64 MHz / 2000 = 32 kHz PWM with 2000 levels. The same pins as M1–M4 of the ACwing FC
rev A (ESC link A). TIM1 is not usable for four motors on the WB55, because its CH4 exists only on PA11 (USB_DM).
`MOTORS_ENABLE = 0` until a power stage is connected; the CI also builds with 1, so the binding keeps linking. On
the bench PA0–PA3 are A3, A2, D1, D0 of the Arduino connector. A power stage is required: low-side logic-level
N-MOSFET, gate resistor, **pull-down on the gate** (it keeps the motor off while the MCU boots or resets, before
the timer is configured), Schottky freewheeling diode and bulk capacitance.
