# Sensors and expansion boards

| Source | Part, bus | Driver | Available on |
|---|---|---|---|
| Barometer | LPS22DF at 0x5D on I2C2, 50 Hz | `lps22df.c`. Optional: if it is missing, the IMU starts without it | ACwing FC, NUCLEO with an X-NUCLEO-IKS4A1 |
| ToF height | VL53L1X at 0x29 on the Qwiic bus (ACwing Flow), long mode, 33 ms (30 Hz) | `vl53l1x.c` (from ST's ULD, BSD-3) | ACwing Flow |
| Optical flow | PMW3901 behind the STM32C011 bridge at 0x3B, 100 Hz motion burst | `flow_bridge.c` on the FC; bridge firmware in [`01 - FLOW_FW`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/01%20-%20FLOW_FW/README.md), same register map (checked by its host test). An unprogrammed bridge leaves FLOW at 0 in CAPS | ACwing Flow |
| Gyroscope, accelerometer | LSM6DSV16X on SPI1, FIFO at 1920 Hz nominal on the flight board, 960 on the NUCLEO: the real rate (its RC oscillator; 916 Hz on the only sensor measured so far) is seeded from `INTERNAL_FREQ_FINE` at start-up, then measured against the MCU clock | `imu_lsm6dsv16x.c` | ACwing FC, NUCLEO with a breakout |
| Second IMU | LSM6DSV32X on SPI4 of the flight board, same rates, accelerometer ±32 g | `imu_lsm6dsv16x.c` with `xl_32g`; [rule](#two-imus) | ACwing FC |
| Compass | IIS2MDC (FC) or LIS2MDL (X-NUCLEO-IKS4A1) at 0x1E on I2C2, 50 Hz | `iis2mdc.c` | ACwing FC, NUCLEO |
| GNSS | u-blox M10 at 0x42 on the Qwiic bus (DDC), UBX only, NAV-PVT at 5 Hz, airborne < 4 g | `drivers/ublox/ubx.c` (parser, builders), `m10.c` (DDC, configuration) | u-blox M10 board |
| GNSS | Teseo-LIV4F at 0x3A on the Qwiic bus, NMEA and two sentences of ST, 5 Hz | `drivers/teseo`: `nmea.c` (text), `teseo_pvt.c` (solution), `teseo.c` (bus, configuration) | ACwing GPS rev C |
| GPS compass | IIS2MDC at 0x1E on the Qwiic bus, 50 Hz, offset cancellation, LPF | `drivers/iis2mdc/iis2mdc.c` | ACwing GPS |

Barometer and compass have their own bus and task: [Barometer and compass](h7.md#barometer-and-compass). Sensor bits in CAPS
are set only for the parts found at run time.

## Expansion bus (Qwiic)

The board has two ports, A and B; any device works on either one ([Qwiic ports](h7.md#qwiic-ports)).

```mermaid
flowchart LR
  subgraph FC["ACwing FC or NUCLEO"]
    EXT["ExtTask<br/>app/ext_sens.c"] --> I2C["app/qwiic.c<br/>port of each device"]
  end
  I2C -- "0x29" --> TOF["VL53L1X<br/>direct on the bus"]
  I2C -- "0x3B" --> BR["STM32C011 bridge"] -- SPI --> PMW["PMW3901"]
  BR -. "XSHUT left high-Z" .-> TOF
  I2C -- "0x42 or 0x3A" --> M10["u-blox M10 or Teseo-LIV4F<br/>ACwing GPS"]
  I2C -- "0x1E" --> MAG["IIS2MDC<br/>ACwing GPS"]
```

The ExtTask probes the devices at boot and every second while one is missing, so
the Flow board can be plugged in later; a new sensor bit makes the AppTask send
CAPS again. It polls them every 10 ms. After 50 consecutive bus errors,
or 0.5 s in which the ToF or the compass answers without a new sample, a device is declared lost and probed again. Every bridge frame goes up, even
without new motion, so that the FC knows the sensor is alive on the ground
too. The ToF is read by the FC directly, so it works whether the bridge is
programmed or not. The bridge firmware is described in
[ACwing Flow bridge](flow-bridge.md).

## GNSS (ACwing GPS)

Decision and reasons: [ADR 0014](../decisions/0014-gnss-input.md), and [ADR 0018](../decisions/0018-teseo-gnss-receiver.md) for the Teseo.
`app/gnss_rx.c` finds which of the two receivers is there; both give the same solution, `gnss_pvt_t`.

### u-blox M10

```mermaid
sequenceDiagram
  participant X as ExtTask (10 ms)
  participant G as M10 (DDC 0x42)
  X->>G: read 0xFD (probe)
  X->>G: CFG-VALSET, RAM layer (UBX on, NMEA off, NAV-PVT, 200 ms, airborne 4 g)
  loop every 10 ms
    X->>G: read 0xFD/0xFE: bytes waiting
    X->>G: read 0xFF, up to 2 x 64 B
    G-->>X: ACK-ACK (configured), NAV-PVT
  end
  Note over X: no ACK and no NAV-PVT in 1 s: VALSET again, 3 times, then lost<br/>no NAV-PVT for 2 s: lost, probed again
```

### Teseo-LIV4F (GPS board rev C)

```mermaid
flowchart LR
  P["probe"] --> R["read 4 values<br/>from its flash"]
  R -- "right" --> RUN["run, 5 Hz"]
  R -- "wrong, and no solution yet" --> W["write, save,<br/>restart"] --> R
  R -- "no answer, refused,<br/>or already in use" --> F["run as it is, 1 Hz"]
```

- The text is read in blocks of 16 bytes, without a register number; 0xFF means "nothing more".
- A solution is GGA + RMC + PSTMPVRAW with the same time. Without PSTMPVRAW there is no vertical velocity: `no_vel_d` = 1.
- The module is never restarted after the first solution: the drone can be flying. At most two saves for each start.
- **Not yet confirmed on a real module:** the sign of the vertical velocity and the other points of the table in ADR 0018.

### What the firmware does with it

- **Solution:** NAV-PVT (or the sentences of the Teseo) into a latest-value slot (`ext_gnss_read`), with its reception time. Usable =
  3D (or GNSS + DR) fix, `gnssFixOK`, position valid, younger than 2 s (`gnss_nav.c`).
- **Compass:** raw samples into the ExtTask queue (`EXT_MAG`, sensor axes, 1.5 mG/LSB). The flight loop turns them into the body
  axes, corrects them and gives them to the estimator: [Two compasses](#two-compasses).
- **Detected is not usable.** CAPS `GNSS` / `MAG_GPS` say that the hardware answered. The flight core uses the position only while
  `app/gnss_pos.c` says that it is good (firmware 0.48.0, [Position outdoors](#position-outdoors)). Until then POS_HOLD without the flow is
  refused (`SENSOR_MISSING`) and the takeoff ends in ALT_HOLD.
- **Telemetry:** NAV `fix`, `sats`, `lat`, `lon`, `altMsl`, `vel NED` from the receiver; the `hdop` field carries the
  **pDOP** (NAV-PVT has no hDOP; from GSA on the Teseo). CHECKS item 4 (3D and ≥ 8 satellites) and item 5 (home not set) are WARN, not FAIL.

### Position outdoors

```mermaid
flowchart LR
  RX["receiver<br/>5 Hz, late"] --> PE["pos_est.c<br/>position, velocity, bias"]
  IMU["world acceleration<br/>240 Hz"] --> PE
  FL["optical flow<br/>10 Hz, if it measures"] --> PE
  WMM["declination.c<br/>true north"] --> PE
  PE --> HW["heading_watch.c<br/>is the compass right?"]
  PE --> GP["gnss_pos.c<br/>usable or not"]
  HW --> GP
  CM["compass calibrated<br/>and measuring at the arming"] --> GP
  GP --> FC["flight core<br/>home, POS_HOLD, HOLD, LAND"]
```

- **Usable** = 5 solutions in a row with 3 m and 0.5 m/s or better (1 sigma, from the receiver), then until 5 m or 1 m/s, or 1.5 s without a
  good one. A receiver that does not give its accuracy is not used.
- **Lost in flight:** `fsGpsLost`, EVENT 24 (HANDOVER_FW §6). Good again: the pilot chooses POS_HOLD again.
- **Compass wrong by more than 40°:** EVENT 24 with argument 1, and no position until the disarm.
- The heading sent to the app is from the true north once the place is known.
- Why it is made so, and its limits: [ADR 0026](../decisions/0026-position-from-the-gnss.md). The log has it in the
  [NAV record](logging.md#position).

## Altitude estimate

The barometer and the ToF feed the [altitude Kalman filter](../theory/altitude-kf.md)
(`filters/altitude_kf/alt_est.c`). It runs in the ImuTask: prediction at
240 Hz from the IEKF attitude and the accelerometer, baro update at 50 Hz, ToF
update at 30 Hz. In short:

- **without ToF** the baro bias cannot be observed, so it is frozen and the
  height follows the baro;
- **with ToF** the baro drift is estimated and the height follows the floor;
  a ToF jump (stepping onto a table) is gated, and the floor is re-anchored
  after 0.5 s;
- **below the ToF minimum range** (about 40 mm; landed, the lens is 11 mm
  above the floor) the reading means "on the ground".

The same logic runs on the **models with and without GNSS**. Only the mode
entered at the end of the takeoff changes: POS_HOLD with a horizontal position
source (the flow; the GNSS once the estimator fuses it), ALT_HOLD otherwise.

## Drift of the barometer with temperature

The data sheet of the LPS22DF gives ±0.45 Pa/°C: up to 9 Pa, 0.75 m, over a warm-up of 20 °C. It matters without the ToF: outdoors
above its range, or with the sensor covered. **The sign belongs to the single part**, so a fixed value would double the error on
half of the boards. `baroTempCo` (id 123) is 0 from the factory and is measured on each board:

1. Settings › Flight log on *always*. Let the board cool down to the temperature of the room.
2. Power it on, still, propellers off, doors and windows closed, no fan. Leave it for 20 minutes.
3. Download the log, then `acwing-tools baro-temp acwing_flight_<id>.bin`. It separates the drift from the weather, which goes on when
   the board is already warm, and refuses a warm-up that is too small or a pressure that moved too much.
4. Do it twice. Set the value only if the two agree within 0.1 Pa/°C.

The firmware (`app/board_temp.c`) takes away the drift from the first sample on, step by step: a new value makes no jump in the
height. It does not correct the air that the propellers move, which can be larger.

The log also has the temperature of **both IMUs**, once per second. The bias of a gyroscope moves by about 0.006 °/s per °C (data
sheet): indoors, without a compass, it becomes a drift of the heading that nothing corrects in flight. The
app shows the temperature of the first IMU, or of the barometer when the IMU does not answer.

## Optical flow below its minimum height

The flow sensor works from 80 mm
(`APP_FLOW_MIN_H`). With the drone on the ground the lens is about 11 mm
above the floor, so on the ground, at lift-off and in the last centimetres of
a landing the bridge rejects every sample (no surface features) and the flow
is invalid by design. Below that height the FC:

- marks the flow **not usable**: no velocity, so NAV `vel` and the ground
  speed read 0, and `fc_setpoint().pos_hold` = 0 (level attitude, no
  position hold);
- judges **FLOW_LOST only** in the air, above 0.15 m on the ToF, and never
  during TAKEOFF or LAND;
- in CHECKS, **on the ground**, checks only that the bridge and the sensor
  answer (OK, with the quality as value). The quality rule (WARN < 50 %)
  applies in the air.

The height comes from the ToF. The flow becomes usable again 20 mm above the
limit; without a valid ToF reading the flow is not used.

```mermaid
flowchart LR
  F["bridge frame<br/>(every 10 ms)"] --> OK{"bridge alive and<br/>PMW3901 OK?"}
  OK -- no --> NU["flow not usable<br/>CHECKS: WARN"]
  OK -- yes --> T{"ToF valid and<br/>height ≥ 80 mm?<br/>(back on at 100 mm)"}
  T -- no --> NU2["not usable: vel = 0,<br/>pos_hold = 0, no FLOW_LOST"]
  T -- yes --> V["usable: velocity =<br/>(flow rate − body rate) × height"]
```

### From counts to speed

`App/app/flow_tof.c`. With $\omega$ the body rates (x forward, y left, z up) and $h$ the height of the ToF:

$$v_x = (f_x + \omega_y)\,h \qquad v_y = (f_y - \omega_x)\,h$$

Nose down ($\omega_y > 0$) turns the camera to the back, and the floor seems to move as in a flight backwards: that part is given
back. $f$ is counts per second times the size of a count.

**Fixed in firmware 0.29.0**, both found by `flow_test`, which starts from the raw counts:

| | Until 0.28 | Now |
|---|---|---|
| size of a count | 0.0205 rad: the one of a **pixel** (42° / 35 px), 10 times too large | 0.00205 rad × `flowScale` |
| rotation | sign inverted: tilting in place read as a movement of 2 ω h | tilting ±15° at 1 Hz, 1 m high: < 0.25 m/s |

With the old values a drone moving at 0.5 m/s read 5 m/s, and the position hold asked for the full tilt from side to side
(30° in simulation).

The datasheet does not give the size of a count, and the open firmwares disagree: Crazyflie 0.00205 (measured), PX4
0.0026, INAV 0.0017, ArduPilot 0.00126. In simulation the hold is stable with all of them up to 1 m, and at 2 m with all
but the last. So `flowScale` (id 109) must be **measured before the first position hold**:

1. Propellers removed, drone level, at a constant height of 0.5 to 1 m above a floor with a clear texture (a trolley, or a
   board that slides on two rails), board on.
2. In Live Expressions read `s_ft.dist` (`flight_loop.c`): the metres seen since the start, x forward, y left.
3. Slide the drone 1 m forward without turning it. `flowScale` = 1 / difference of `dist[0]`. Repeat on y, and backwards.
4. The sign: forward and left must be positive. If not, `APP_FLOW_SIGN_X/Y` in `app_config.h` (they follow the frame-C2
   mounting and still have to be confirmed on the first board).
5. Tilt the drone by hand, ±15° in place: `dist` must come back to within a few centimetres.

## Two IMUs

The first IMU flies and the second is a spare ([ADR 0020](../decisions/0020-second-imu.md)). `app/imu_spare.c`
decides, `app/flight_loop.c` reads both.

| When | What happens | EVENT 59 |
|---|---|---|
| armed, the first gives nothing for 10 ms or repeats the same sample 24 times | the second flies, without a gap or a step in the attitude; no ARM until the restart | `1`, CRITICAL |
| the second stops | the drone goes on with the first; warning in the checks | `2`, WARN |
| the two disagree, disarmed | ARM refused | `3`, ERROR |
| the two disagree, armed | only the warning: nobody knows which one is wrong | `3`, ERROR |
| they agree again, or the second is back | the check is good again | `4`, INFO |
| the second stops after it took over | as with one IMU: motors off | 45 `IMU_LOST` |

## Two compasses

The heading comes from one compass at a time ([ADR 0019](../decisions/0019-two-compasses.md)). `app/compass_sel.c` chooses it, and
compares the two all the time.

```mermaid
flowchart TD
  G["GPS compass, 50 Hz"] --> S["compass_sel.c"]
  F["FC compass, 50 Hz"] --> S
  S -- "the one in use" --> E["estimator: heading"]
  S -- "difference, lost" --> C["pre-flight check 3,<br/>EVENT 56, console"]
```

| When | What happens |
|---|---|
| on the ground | a calibrated compass first, then `compassPrimary`; a change restarts the estimator |
| in flight, the one in use stops (0.5 s) | the other one, if calibrated and if the two agreed; the heading does not jump |
| in flight, no compass to trust | gyro alone, with an ERROR message; the first compass is taken again when it measures |
| indoors in flight | no compass is used, nothing changes |

The GPS board goes flat, with its arrow forward. The GPS board **rev B** needs another matrix (`APP_GPS_MAG_MAP`): see [ADR 0029](../decisions/0029-left-handed-compass.md).
