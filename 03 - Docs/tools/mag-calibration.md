# Magnetometer calibration


Two different things:

- **Offset** (hard iron: magnets and iron near the sensor). It belongs to each drone: the **COMPASS calibration** of the app finds it,
  or `acwing-tools cmd send cal-start compass --port <port>` over USB. Repeat it whenever something near the sensor changes.
- **Axis map** (how the compass is turned with respect to the IMU). It belongs to the board: `BOARD_MAG_MAP` in `board_pins.h`, one for
  each board of `04 - FC_H7_FW/board`. This page finds it from data with `calibMagAxes.m`, once for each new board. The offset
  comes out too, as a check.

**Principle.** The magnetic field is fixed in the world; seen from the rotating
body it must rotate exactly as the integrated gyro says,
$m_j = D_{ij}^\top m_i$. This holds only with the right axis map $M$
($m_{body} = M\,m_{sensor} - h$). All 24 signed-permutation rotations are tried;
for each, the hard-iron $h$ is solved by least squares over pairs of samples
~0.2 s apart:

$$
(I - D^\top) M h = M m_j - D^\top M m_i .
$$

The candidate with the smallest residual wins, and must win by a clear margin.

**Sign.** The gyro cannot tell a field from its opposite: $M$ and $-M$, with $h$ and $-h$, fit equally well, so the 24 rotations
stand for all the 48 maps. Gravity decides: the field of the Earth points **down** in the northern hemisphere. Its angle below the
horizon, the *dip*, is about 60° in Italy (default). Elsewhere give yours, negative in the southern hemisphere: `--dip=-60`, or the
last argument in MATLAB. The axes of the LIS2MDL and of the IIS2MDC are left-handed, so the right map has determinant **−1**; with
+1 the tool warns.

!!! warning "Maps found before 2027"
    Older versions tried only the rotations and gave the opposite of the right map: heading off by 180°. The matrices of firmware 0.49
    and older are all of this kind.

**Procedure**

1. Board without a COMPASS calibration (new, or with its configuration erased). In its `board_pins.h` set the identity map, build and flash:
   ```c
   #define BOARD_MAG_MAP  { 1.0f, 0.0f, 0.0f,   0.0f, 1.0f, 0.0f,   0.0f, 0.0f, 1.0f }
   ```
2. `acwingLiveViewer("serial","COM6")`, reset, keep still 2 s, then ~40 s of slow to
   moderate rotations about **all** axes (tilts included), away from metal objects
   and the USB cable. Close the viewer.
3. Run
   ```matlab
   calibMagAxes('acwing_log_YYYYMMDD_HHMMSS.mat')
   ```
   It prints the residuals of the 4 best hypotheses (warning if the best is not
   clearly separated), the measured dip (warning if more than 15° from the expected one) the line to paste into `board_pins.h` and the offset.
4. Rebuild, flash, run the COMPASS calibration and verify with a new log while rotating in all directions:
   ```matlab
   S = load('acwing_log_....mat'); m = vecnorm(S.L.mag);
   fprintf('|B| mean %.1f uT, variation %.1f%%\n', mean(m), 100*std(m)/mean(m))
   ```
   Expected: |B| ≈ 40–50 µT (local Earth field), variation < 3–5 %. With the
   board level, a 90° turn about the vertical changes yaw by ~90° and tilting
   does not move yaw. **Then point x to magnetic north: yaw must be ~0°, not 180°.** A larger variation points to soft-iron effects (ellipsoid
   fit, not yet implemented).

The offset can be larger than the field of the Earth.

**Without re-flashing.** A log recorded with an already calibrated firmware
can also be used: pass the map and the offset of that drone, and the raw field is
reconstructed. The printed values are always absolute. The numbers here are an example.

```matlab
calibMagAxes(log, [], [-1 0 0, 0 1 0, 0 0 1], [-31.61 -16.44 26.23])        % dip 60
calibMagAxes(log, [], [-1 0 0, 0 1 0, 0 0 1], [-31.61 -16.44 26.23], -60)   % southern hemisphere
```

> **Pitfall.** On a log of a calibrated firmware, calling `calibMagAxes(log)`
> without the firmware values returns ≈ identity and ≈ 0: that is the
> residual *correction*, not the calibration. Pasting that map removes the real
> one. The yaw then locks onto a fixed body axis, the magnetometer is
> always de-weighted, and at rest the same axis points the same way whatever
> the orientation.

`fitHardIron.m` (sphere fit) is kept for a quick hard-iron-only check once the
axis map is known.

**Checking the calibration without re-flashing.** `magCheck.m` works on an
ordinary viewer log recorded with the current firmware: board still for 2 s,
then ~30 s of slow rotations about all axes.

```matlab
out = magCheck('acwing_log_YYYYMMDD_HHMMSS.mat', [-31.61 -16.44 26.23])  % offset of the drone
```

It fits a sphere to the logged (already corrected) field and compares how much
the field direction turns with how much the gyro turns. Possible verdicts:

- **consistent**: residual offset ≈ 0, |B| 25–65 µT;
- **the offset no longer matches**: repeat the COMPASS calibration; the axis
  map is unchanged;
- **the field points the wrong way**: heading off by 180°. Change every sign of `BOARD_MAG_MAP`, then repeat the COMPASS calibration;
- **constant field**: the compass is not delivering new data.

**Python**, same algorithms and same numbers (checked on the same log against
the MATLAB functions), with logs from either viewer:

```bash
acwing-tools calib-mag acwing_log_....mat                       # firmware with identity map, zero offset
acwing-tools calib-mag acwing_log_....mat --map=-1,0,0,0,1,0,0,0,1 --hard-iron=-31.61,-16.44,26.23
acwing-tools fit-hard-iron acwing_log_....mat
acwing-tools mag-check acwing_log_....mat --hard-iron=-31.61,-16.44,26.23
```

With a first value below zero write `=` after the option, as here.
