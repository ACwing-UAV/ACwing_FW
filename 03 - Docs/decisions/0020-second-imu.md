# 0020. Second IMU: a spare that takes over, never an average

- **Status:** Accepted (2026-12-27); in firmware 0.43.0, tested in simulation only
- **Date:** 2026-12-27

## Context

The flight board rev B has two IMUs: an LSM6DSV16X on SPI1 (U5) and an LSM6DSV32X on SPI4 (U6). Until 0.42.0 only the first was
read. If it stopped in flight, the motors stopped after 50 ms, because without a gyroscope nothing can stabilise the drone.

The two parts answer with the same `WHO_AM_I` and have the same registers. Only the accelerometer differs: every full-scale
code means twice as much. Read with the wrong scale, the second IMU would give half of the gravity, with no error anywhere.

## Decision

1. **One IMU at a time goes into the estimator**, never an average. The module `app/imu_spare.c` decides.
2. **Takeover, only while armed:** the first IMU gives no gyro sample for 10 ms, or repeats exactly the same sample 24 times (a real
   sensor has noise). EVENT 59 `1`, CRITICAL. The motors never stop: the limit that stops them is 50 ms.
3. **No gap in the attitude.** While the first is silent, the samples of the second wait in its FIFO. After the takeover the loop
   reads them first.
4. **No step.** The difference between the two (offsets, calibration) is learnt while they agree, about 5 s, and added to the
   samples of the second.
5. **No way back.** After a takeover ARM is refused until the restart. If the second stops too, the motors stop as before.
6. **They are compared all the time**, means of 100 ms, five in a row:

    | | gyroscope | accelerometer | they disagree |
    |---|---|---|---|
    | disarmed | 5 °/s | 0.15 g | ARM refused |
    | armed | 10 °/s | 0.40 g | EVENT 59 `3`: only a warning |

    Not while both turn faster than 115 °/s: the scale errors would look like a fault.
7. **Without the second IMU** the drone flies as with one: a warning in the checks. It is started again every 5 s, only disarmed.
8. **Without the first IMU at the start** there is no flight, as before.

## Consequences

- With two sensors nobody knows which one is wrong. A first IMU that measures badly, but with noise, is **not** replaced in flight.
- The limits are estimates. They must be checked with real vibrations before the first flight.
- SPI4 is read without DMA, because all 16 streams of the STM32H743 are planned: about 2 % of the CPU.
- On a board with one IMU nothing changes, bit by bit (`flight_loop_ref`).
- Common causes stay: supply, vibration, a mistake in the firmware stop both.

## Alternatives considered

- **Average of the two.** Less noise, but the mean of a good and a bad sensor is bad.
- **Change also when they disagree in flight.** Half of the times it would leave the good one.
- **Takeover on the ground too.** There the motors are off: restarting the first is simpler, and a flight never starts on the spare.
- **IMU_SYNC**, the common trigger of the board: not needed, the samples are compared as means.
