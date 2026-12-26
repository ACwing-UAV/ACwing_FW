# 0018. GPS board rev C: Teseo-LIV4F, configured in its own flash, NMEA with PSTMPVRAW

- **Status:** Accepted (2026-12-26); in firmware 0.37.0, tested on a model only
- **Date:** 2026-12-26
- **Extends:** [ADR 0014](0014-gnss-input.md), which stays valid for the u-blox M10

## Context

The GPS board rev C has an ST Teseo-LIV4F (GPS L1 and L5) at I²C address 0x3A in place of the u-blox M10. Two choices of ADR 0014
cannot be kept with it: there is no binary message, only text (NMEA), and the module uses a new configuration only after it is
saved in its flash and the module has restarted.

The standard NMEA sentences have no vertical velocity. The horizontal estimator and the altitude filter need it.

## Decision

1. **One solution type** for both receivers, `gnss_pvt_t` (`drivers/common/gnss_pvt.h`). `app/gnss_rx.c` calls the M10 first, then
   the Teseo, and drives the one that answers. Telemetry, checks and the rest see no difference.
2. **Sentences:** GGA, RMC, GSA, and two of ST: `PSTMPVRAW` (velocity north, east, vertical) and `PSTMKFCOV` (accuracy). GGA, RMC and
   PSTMPVRAW with the same time make one solution, in any order.
3. **Read, then write only if needed.** At every probe the four values are read from the flash of the module. All right: nothing
   is written. Else they are written, saved, and the module restarts.

    | CDB | Value | Why |
    |---|---|---|
    | 231, 232 | GGA, GSA, RMC, PSTMKFCOV; PSTMPVRAW | message list of the I²C port |
    | 303 | 0.2 s | 5 Hz, as the M10 |
    | 200, bits 14 and 15 | 0 | "walking mode" and "stop detection" hold or smooth the position of a drone that hovers |

4. **Never a restart in flight:** the module is written only if no solution has been received since the start of the firmware, and
   at most twice for each start. A module with a wrong flash cannot wear it out.
5. **A failed configuration does not lose the receiver.** From the factory it gives GGA, GSA and RMC once a second: position and
   horizontal velocity. `no_vel_d` in the solution says that the vertical velocity is missing.
6. **3D only with GSA.** Without a GSA in the last 3 solutions the fix counts as 2D, and nothing navigates on it. A position that
   the module only estimates (GGA quality 6) is no fix.

## To be confirmed on the module

The manual (UM3009) could be read only in parts. These points come from there, from the I²C driver of ST for the LIV3F, and from the
NMEA driver of ArduPilot:

| Point | Assumed | If wrong |
|---|---|---|
| sign of `Vel_V` | positive up (ArduPilot assumes the same) | vertical velocity reversed: **check before any fusion** |
| `PSTMPVRAW` in the firmware of the module | present; a user of ST's forum says only in the "PVT" version | `no_vel_d`, horizontal part from speed and course |
| bits of CDB 232 | the same as those of the list of the serial port (CDB 228) | the same |
| answers to commands sent over I²C | on I²C | "NOT CONFIGURED", 1 Hz |
| bits 14 and 15 of CDB 200 | from a header of ST for the Teseo family | another setting is off |
| read of 16 bytes at 400 kHz, no clock stretching above 3 ms | as the driver of ST | bus errors in the counter |

## Alternatives considered

- **Configuration at every start in RAM only.** ST says that the message list needs save and restart. Rejected.
- **Configuration once by hand with Teseo Suite.** A new board, or one configured differently, would work badly without a sign.
  It stays possible, on the test points of the board.
- **Without PSTMPVRAW, vertical velocity from the altitude.** It is noise at 5 Hz; the barometer does it better. Rejected.
- **10 Hz.** The module can do it. The IMU fills the gaps, as in ADR 0014.

## Consequences

- The first start with a new module takes some seconds more, for the restart. `gnss` in the console shows `NOT CONFIGURED` until then.
- About 480 bytes of text for each solution: 8 % of the time of the bus at 400 kHz.
- `sensor_bus_t` has an optional `recv`: a read without a register number.
