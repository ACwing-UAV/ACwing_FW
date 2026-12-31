# 0002. Multi-rate estimation pipeline driven by the IMU FIFO

- **Status:** Accepted
- **Date:** phase 1 (recorded on 2026-10-27)

## Context

The gyroscope has to drive the propagation and the rate loop at 960 Hz. The
accelerometer is noisy and vibrates, so it does not need to be used at
960 Hz. The magnetometer is slow. Timestamps from
separate reads of the IMU would add jitter.

## Decision

- The FIFO of the IMU holds the gyro and acc samples in the order they were
  taken. One burst per interrupt reads them all.
- Compass and barometer are on another bus, read by their own task
  (`sens_app.c`); the flight loop adds their newest samples to the events of
  the FIFO. Until 0.50 they could also come through the sensor hub of the
  IMU, in the same FIFO: no board of ACwing is wired that way.
- `est_pipeline.c` handles the samples:
  - propagation every gyro step (960 Hz);
  - accelerometer update every 4 steps (240 Hz), on a rotation-compensated
    window mean;
  - magnetometer update when a new sample arrives, with its age compensated.
- The sample period is measured against the MCU crystal, not assumed.

## Consequences

- One time base for the IMU, with no per-sample timestamps. The age of a
  compass sample is known on average and compensated.
- The rate loop hook runs right after the propagation, before the
  corrections, which gives the lowest latency.
- The pipeline is pure C, so the same code runs in the PC simulation, in the
  host tests and on the board.
- Cost: the INT1 level on an edge-triggered EXTI needs the "read again at
  once" recovery (see [Troubleshooting](../guides/troubleshooting.md)).

## Alternatives considered

- **One update per sample at 960 Hz.** It costs CPU, and it feeds vibration
  into the attitude.
- **Separate tasks per sensor.** They need locks and timestamps, and they
  bring jitter.
