<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/ACwing-UAV/ACwing/main/brand/ACwing_logo_white.png">
    <img alt="ACwing" src="https://raw.githubusercontent.com/ACwing-UAV/ACwing/main/brand/ACwing_logo_black.png" width="200">
  </picture>
</p>

# ACwing FC – PC tools in Python (`acwing_tools`)

**Project:** ACwing · **Author:** Andrea Cirillo · **Overview:** [repository README](../../README.md) · [documentation](../../03%20-%20Docs/index.md)

Python equivalents of the MATLAB tools in [`02 - Tools/00 - Matlab/`](../00%20-%20Matlab), for users
without MATLAB. They cover:
- telemetry decoding;
- the live 3D viewer;
- raw capture and the byte-level sniffer;
- magnetometer calibration;
- the comparison of the embedded filter with the original and extended IEKF.

The two filters are ported too.

The Python tools produce the **same results** as the MATLAB ones:
- the filters agree with the MATLAB code to ~1e-14;
- the comparison reports the same figures on the same captures.

Logs are interchangeable: a `.mat` written by one viewer is read by the
other language's tools (checked both ways, with identical calibration results). The test suite checks all of this against reference
outputs computed by the MATLAB code itself (see [Tests](#tests)).

## Contents

- [Installation](#installation)
- [MATLAB ↔ Python map](#matlab--python-map)
- [Command line](#command-line)
- [Programs that fly the drone](#programs-that-fly-the-drone)
- [Typical workflows](#typical-workflows)
- [Python API](#python-api)
- [Log format](#log-format)
- [Working without the board](#working-without-the-board)
- [Tests](#tests)
- [Package layout](#package-layout)

## Installation

Python ≥ 3.9. From this folder (`02 - Tools/01 - Python`; quote the path, it contains spaces):

```bash
python -m venv .venv
.venv\Scripts\activate             # Windows   (Linux/macOS: source .venv/bin/activate)
pip install -e .                   # numpy, scipy, matplotlib, pyserial + the "acwing-tools" command
pip install -e ".[ble]"            # optional: BLE link (bleak)
```

Without installing, run from this folder with `pip install -r requirements.txt`
and `python -m acwing_tools ...`.

Before the ACwing rename the package was `iekf_tools` and the command
`iekf-tools`. The old command still works, as an alias of `acwing-tools`. If
you installed the package under its old name, uninstall it first:
`pip uninstall iekf-tools`, then run `pip install -e .`.

The board appears as **"ACwing FC"**, a virtual COM port, on its own USB connector. On the NUCLEO-H753ZI that is the user USB
connector (CN13): the ST-LINK connector has only the text console.
- **Windows**: `COMx`;
- **Linux**: `/dev/ttyACMx`. Add your user to the `dialout` group if the port
  cannot be opened.
- **macOS**: `/dev/cu.usbmodem*`.

## MATLAB ↔ Python map

| MATLAB (`00 - Matlab/`) | Python (`acwing_tools`) | Command line |
|---|---|---|
| `Viewer/acwingLiveViewer.m` | `viewer.live_viewer`, `viewer.LiveViewer` | `acwing-tools viewer COM6` |
| `acwingLiveViewer("ble", ...)` | `ble_io.BleSource` + `viewer.LiveViewer` | `acwing-tools viewer --ble [NAME]` |
| `blelist` | `ble_io.scan` | `acwing-tools scan` |
| `FiltersComparison/tlmCapture.m` | `capture.tlm_capture` | `acwing-tools capture COM6 --duration 60` |
| `FiltersComparison/tlmSniffer.m` | `capture.tlm_sniffer` | `acwing-tools sniff COM6` |
| `FiltersComparison/compareEmbeddedVsMatlab.m` | `compare.compare_embedded` | `acwing-tools compare acwing_cap_*.bin` |
| `MagCalib/calibMagAxes.m` | `magcalib.calib_mag_axes` | `acwing-tools calib-mag acwing_log_*.mat` |
| `MagCalib/fitHardIron.m` | `magcalib.fit_hard_iron` | `acwing-tools fit-hard-iron acwing_log_*.mat` |
| `MagCalib/magCheck.m` | `magcalib.mag_check` | `acwing-tools mag-check acwing_log_*.mat --hard-iron X,Y,Z` |
| `Telemetry/parseTelemetry.m` | `telemetry.parse_telemetry` | |
| `Telemetry/decodeState/Init/Status/Replay.m` | `telemetry.decode_state/init/status/replay` | |
| `Telemetry/crc16ccitt.m`, `statusDiagnosis.m` | `telemetry.crc16ccitt`, `telemetry.status_diagnosis` | |
| `IEKF_originalVersion/iekfAttitude.m` (+ `expSO3`, `logSO3`, `skewSym`) | `filters.iekf_attitude` (+ `exp_so3`, `log_so3`, `skew_sym`) | |
| `IEKF_embeddedVersion/iekfAttitudeEmb.m` + `iekfCore*.m` | `filters.iekf_attitude_emb` + `filters.embedded.core_*` | |
| `Viewer/quat2rotmLocal.m`, `so3ToQuat.m` | `common.quat2rotm`, `common.rotm2quat` | |
| `initPath.m` | not needed (`pip install -e .`) | |
| — | `logio.load_log`, `logio.save_log` (MATLAB-compatible `.mat`) | `acwing-tools info file` |
| — | `simulate.synthetic_stream` (test stream, no board) | `acwing-tools viewer --replay file.bin` |

Function and option names follow MATLAB. Arrays keep the MATLAB layout:
- inputs `3 × N`;
- attitudes `3 × 3 × N`;
- covariances `n × n × N`.

So porting a MATLAB script is mechanical.

## Command line

`acwing-tools <command>` (or `python -m acwing_tools <command>`); `-h` on any
command lists its options.
Lists of numbers (`--map`, `--hard-iron`) take commas or spaces. When the
first value is negative, write `--hard-iron=-5,0,0`, otherwise the shell
argument is taken as an option.

| Command | What it does |
|---|---|
| `viewer PORT [--baud 921600] [--log-dir DIR]` | Live 3D board + triad in the NWU frame. Text panel: roll/pitch/yaw, packet rate, lost packets, display lag, bias, flags, calibration. Writes `acwing_log_*.mat` (every 10 s and on exit) and the raw `acwing_log_*.bin`. Stop by closing the window or with Ctrl+C: the log is saved in both cases. |
| `viewer --ble [NAME_OR_ADDRESS] [--decim 4]` | Same viewer over BLE (needs `bleak`). Without a name, the strongest board advertising `ACwFC` is used (`IEKF…`, the name of older firmware, is recognised too). `--decim N`: STATE every N acc updates (4 = 60 Hz, 8 = 30 Hz), written to the CMD characteristic. The panel adds a `BLE:` line (state, MTU, drops, notifications). |
| `scan [--timeout 5]` | Lists the BLE devices advertising, ACwing boards marked. |
| `capture --ble [NAME] [--duration 30] [--decim 4]` | Records the BLE stream to `acwing_ble_*.bin` without graphics and prints every 2 s the notifications/s, kB/s, STATE/s, lag and the firmware BLE fields. Use it to tell a slow link from a slow viewer. |
| `viewer --replay FILE.bin [--rate B/s]` | Same viewer fed by a recorded capture (default 19 kB/s ≈ real time; `--rate 0` = as fast as possible). |
| `capture PORT [--duration 60] [--out-dir DIR]` | Raw bytes to `acwing_cap_*.bin`, no decoding: for a firmware built with `REPLAY=1` or `2` (~44 kB/s). Reports the rate over the second half (~44 kB/s expected). |
| `sniff PORT [--duration 3]` / `sniff --file FILE.bin` | Bytes → frames → STATUS → diagnosis of the first broken link (no bytes, wrong port, IMU, interrupt, FIFO, compass, calibration). |
| `compare FILE.bin [--no-plot]` | Embedded vs reference filters ([validation](../../03%20-%20Docs/tools/validation.md)). Exit code 0 = MATCH, 1 = DIVERGE, 2 = unusable capture. |
| `calib-mag LOG.mat [--gap 0.2] [--map M] [--hard-iron H] [--dip 60]` | Magnetometer axis map + hard-iron ([magnetometer calibration](../../03%20-%20Docs/tools/mag-calibration.md)); prints the `#define` line of the map for `board_pins.h` and the offset that the COMPASS calibration must find. `--map`/`--hard-iron`: values of the firmware that recorded the log (default identity / 0); the result is always absolute. `--dip`: angle of the Earth field below the horizon, it gives the sign of the map (negative in the southern hemisphere). |
| `mag-check LOG.mat [--hard-iron H] [--dip 60]` | Is the current calibration still valid? Sphere fit of the logged field and rotation consistency with the gyro, sign of the field; prints the corrected offset if needed. |
| `fit-hard-iron LOG.mat [--no-plot]` | Sphere fit of the hard-iron offset, with a 3D plot. |
| `info FILE` | Summary of a `.bin` (frames per type, last STATUS diagnosis) or a `.mat` log. |
| `cmd send NAME [ARGS] --port P \| --ble [NAME] [--seq N] [--repeat K]` | Sends one protocol v2 command from the PC and prints its ACK (result, reason) and the answers (PARAM, EVENT, CALIB). Names: `arm`, `disarm`, `takeoff 1.5`, `kill`, `mode 2`, `param-get logMode`, `param-set logMode 2`, `cal-start gyro`, `cal-abort`, `motor-test 1 10 500`, `request caps`, `stream-rates 2 0 0 0 0`, `rc T Y P R`… or `raw OP HEX…` for any bytes. `--seq` fixes the sequence number, `--repeat` sends it K times with the same seq. |
| `cmd listen --port P \| --ble [NAME] [--seconds 10] [--checks]` | Prints the ACK, EVENT, PARAM and CALIB frames as they arrive, for example while the app works on the other link. |
| `cmd test_suite repeat\|bad\|rates\|usb --port P \| --ble [NAME]` | Ready-made bench checks, PASS/FAIL per step: `repeat` (same seq twice → one effect, two identical ACKs), `bad` (every op with an empty payload → INVALID, unknown op → UNSUPPORTED), `rates` (STREAM_RATES FLIGHT 2 Hz, then back to 10 Hz after reconnecting), `usb` (ground-link rules of ADR 0009: parameters and calibrations allowed, ARM/KILL/MOTOR_TEST/TAKEOFF refused with NOT_OVER_USB). Over BLE disconnect the app first: the board takes one central. |
| `fw info --port P \| --ble [NAME]` | Firmware that runs on the flight board (start of its hash), confirmed or on trial, state of an update |
| `fw flash FILE.signed.bin --port P \| --ble [NAME] [--no-start] [--force]` | Sends a signed firmware, starts it and waits until it is confirmed (about 2 minutes). Refuses a file for another board. Interrupted, the same command goes on from there. `--no-start` stops after the check |

## Programs that fly the drone

The library `acwing` has one function for each block of the app ([ADR 0034](../../03%20-%20Docs/decisions/0034-program-libraries.md)). It flies a simulated drone, or the real one [through the app](#the-real-drone-through-the-app). Start with the simulator. On Windows download the [simulator](../../00%20-%20FC_FW/Tests/sitl/README.md) and start `acwing-sim.exe --pilot 3`. On Linux, in `00 - FC_FW/Tests/sitl`:

```bash
make -j4 sitl && ./sitl --pilot 3
```

then, in another terminal, a program:

```python
from acwing import Drone

drone = Drone()               # the simulator; Drone("tcp:127.0.0.1:5771") or the variable ACWING_PORT for another port
drone.wait_for_pilot()        # the pilot arms, takes off and allows it
drone.takeoff(1.5)            # to this height
drone.speed = 0.8             # m/s, from now on
for _ in range(4):
    drone.forward(1)
    drone.turn_left(90)
if drone.battery > 30:
    drone.hover(2)
drone.land()
```

| | |
|---|---|
| `forward` `back` `left` `right` `up` `down` | m |
| `turn_left` `turn_right` | degrees |
| `move(forward, left, up, turn)` | several in one move; `turn` + to the left |
| `velocity(forward, left, up, turn)` | a speed, m/s and degrees per second: returns at once, holds for half a second |
| `takeoff(height)` `land()` `hover(seconds)` | |
| `height` `battery` `speed` | m above the take-off point, %, m/s |

Each function but `velocity` returns when the drone is there. Otherwise it raises an error, all of them `DroneError`:

| Error | The drone |
|---|---|
| `Refused` | does not fly this order, and hovers: outside the circle that the pilot allowed, too low, too high. The program can go on |
| `Ended` | is in the hands of the pilot or of a safety rule. The program is over until the pilot allows it again |
| `NotAllowed` | waits for the pilot |
| `LinkLost` | says nothing. It ends the order that it has, then hovers |

`velocity` is for programs that look and correct. Call it again and again; when the program is silent the drone stops:

```python
while drone.height < 1.5:
    drone.velocity(up=0.8 * (1.6 - drone.height))
```

A program that ends without `land()` leaves the drone hovering, for the pilot to land. The same words in C++ and with ROS 2: [`07_ROS2`](../../07_ROS2/README.md#programs).

### The real drone, through the app

The same programs, without a change ([ADR 0035](../../03%20-%20Docs/decisions/0035-control-from-the-pc.md)). **Not yet tried with a real drone.** You need the app on Android or iPhone, and phone and PC on the same network.

1. Close the simulator, which uses the same port. On the PC:

    ```bash
    acwing-tools phone
    ```

2. In the app, connected to the drone: **Programs**, **Control from the PC**, and scan the code.
3. Start the program on the PC. It waits.
4. In the app: arm, take off, give control. The program goes on.

The pilot holds the phone for the whole flight. A stick, or **Take control from the PC**, ends the program.

| | |
|---|---|
| The phone does not find the PC | Many school and guest networks keep devices apart: turn on the hotspot of the phone and connect the PC to it. On Windows let Python through the firewall, private networks |
| The PC has more than one network | `--address 192.168.1.20`, the one that the phone can reach |
| The port is taken | the simulator is open, or `--port` and `--programs` for others |

One program commands at a time; others, such as the ROS 2 bridge, can read.

## Typical workflows

These follow the [PC tools](../../03%20-%20Docs/tools/pc-tools.md), [magnetometer calibration](../../03%20-%20Docs/tools/mag-calibration.md) and [validation](../../03%20-%20Docs/tools/validation.md) pages step by step; only the commands change.

**Live view**:

```bash
acwing-tools viewer COM6              # start, THEN reset the board and keep it still 2-4 s
```

**Live view over BLE** (flight board only: the NUCLEO has no Bluetooth, see [BLE telemetry](../../03%20-%20Docs/firmware/ble.md)):

```bash
acwing-tools scan                     # the board must be listed (disconnect any phone first)
acwing-tools viewer --ble             # or: --ble ACwFC --decim 8
```

The BLE reception runs in a separate process. Bluetooth notifications arrive
through Python callbacks, and in the viewer's own process the 3D redraw delayed
them: on Windows the viewer showed 23 packets/s instead of 60 and a growing
lag, with nothing lost. The panel's `BLE:` line shows the notifications/s
actually received.

The BLE link carries the same frames as USB, with STATE decimated and no
REPLAY. Log and `.bin` have the same format as over USB, so every other tool
works on them. Use USB for `capture` and `compare`.

**Magnetometer calibration** ([page](../../03%20-%20Docs/tools/mag-calibration.md)):
1. Record ~40 s of rotations about all axes with the viewer.
2. Run, passing the values of the firmware that recorded the log:
   ```bash
   acwing-tools calib-mag acwing_log_YYYYMMDD_HHMMSS.mat --map=-1,0,0,0,1,0,0,0,1 --hard-iron=-31.61,-16.44,26.23
   ```
   If that firmware had the identity map and zero offset, omit both options.
   Do not omit them on a calibrated firmware: the result would be the residual
   correction (≈ identity, ≈ 0), not the calibration.
3. To check an existing calibration without re-flashing:
   ```bash
   acwing-tools mag-check acwing_log_YYYYMMDD_HHMMSS.mat --hard-iron=-31.61,-16.44,26.23
   ```

**Embedded-vs-reference validation** ([page](../../03%20-%20Docs/tools/validation.md)):
1. Build and flash with `REPLAY=2` (original filter) or `REPLAY=1` (full filter): `make -C "04 - FC_H7_FW" flash BOARD=nucleo_h743 REPLAY=2`.
2. Record and compare:
   ```bash
   acwing-tools capture COM6 --duration 60      # then reset the board immediately
   acwing-tools compare acwing_cap_YYYYMMDD_HHMMSS.bin
   ```

The comparison prints the same report as `compareEmbeddedVsMatlab.m`:
- capture integrity;
- absolute and sigma-normalised differences;
- MATCH/DIVERGE;
- the coverage line in mode 0.

It then shows three figures: Euler angles, continuous quaternion, and
difference/bias.

**Commands from the PC** (bench checks #37 and #74; [protocol v2](../../03%20-%20Docs/firmware/protocol-v2.md)):

```bash
acwing-tools cmd test_suite usb --port COM7          # the USB ground-link rules
acwing-tools cmd send param-set logMode 2 --port COM7
acwing-tools cmd send arm --ble --repeat 2 --seq 9   # one arm, two identical ACKs
acwing-tools cmd test_suite bad --ble                # app disconnected first
acwing-tools fw flash ACwing_FC_H7.signed.bin --port COM7
```

## Python API

```python
from acwing_tools.telemetry import read_capture, parse_telemetry, decode_state
from acwing_tools.filters import iekf_attitude, iekf_attitude_emb
from acwing_tools.compare import compare_embedded
from acwing_tools.logio import load_log
from acwing_tools.magcalib import calib_mag_axes

frames, rest = parse_telemetry(read_capture("acwing_cap.bin"))
states = [decode_state(f.payload) for f in frames if f.type == 1]

out = compare_embedded("acwing_cap.bin", do_plot=False)   # out.ok, out.dAng, out.extended, ...

L = load_log("acwing_log.mat")          # works for MATLAB and Python logs
cal = calib_mag_axes(L)               # cal.M, cal.hardIronBody, cal.ratio

# the filters, as in MATLAB: inputs 3 x N, options with the MATLAB names
R, b, P = iekf_attitude(gyro, acc, mag, dt, gRef, mRef, {"sigmaAcc": 0.03})
R, b, P, info = iekf_attitude_emb(gyro, acc, mag, dt, gRef, mRef,
                                  {"accNisGate": 4, "inflTau": 0.5, "lockoutTime": 0.5})
```

Decoded packets and results are `Struct` objects: a `dict` with attribute access
(`s.q`, `I.sigmaAcc`), with the field names of the MATLAB structs.

## Log format

Both viewers save the variable `L` in `acwing_log_YYYYMMDD_HHMMSS.mat` with the
same layout (see `logio.py`):

| Field | Shape | Content |
|---|---|---|
| `seq` | 1×N | filter sample index (wrap-around removed) |
| `t_us` | 1×N | filter time [µs] |
| `q` | 4×N | attitude quaternion `[w x y z]`, body → world |
| `bias` | 3×N | gyro bias [rad/s] |
| `acc` | 3×N | accelerometer window mean [g] |
| `gyro` | 3×N | gyro window mean [rad/s] |
| `mag` | 3×N | magnetometer, body frame, hard-iron removed [µT] |
| `flags` | 1×N | STATE flags: 1 running, 2 new mag, 4 acc de-weighted, 8 mag de-weighted, 16 overrun, 32 still |
| `t_pc` | 1×N | PC time since the viewer started [s] |
| `init` | struct | last INIT packet (empty if none) |
| `status` | struct array | STATUS packets (10 Hz) |
| `resetAt` | 1×K | sample indices (1-based) after a board reboot |

Next to every log, the viewer writes the raw byte stream (`.bin`), which
`compare` and `info` accept.

## Working without the board

- `acwing-tools viewer --replay acwing_log_*.bin` replays any recorded session in
  real time.
- `simulate.synthetic_stream()` generates a telemetry stream with a known
  motion, magnetometer axis map and hard-iron:
  ```bash
  python -c "from acwing_tools.simulate import write_stream; write_stream('sim.bin')"
  acwing-tools viewer --replay sim.bin
  ```
  The stream contains INIT, STATUS and STATE frames, with the raw sensor field
  as the firmware logs it during the calibration acquisition. `calib-mag` on
  the resulting log must recover the given map and offset.

## Tests

```bash
pip install -e ".[test]"
pytest                    # 26 tests, ~25 s
```

| Test file | Checks |
|---|---|
| `test_proto_v2.py` | decoders of protocol v2 against the structs of the firmware, compiled from `proto_v2.h` |
| `test_telemetry.py` | CRC check value; parser on random chunks with garbage and false syncs; skip of REPLAY; decoding of every packet type; STATUS diagnosis |
| `test_filters.py` | `iekf_attitude` and `iekf_attitude_emb` (three configurations, all extensions) vs the MATLAB outputs: attitude < 1e-11, bias < 1e-12, covariance < 1e-14; SO(3) maps |
| `test_compare.py` | `compare_embedded` on a mode-1 and a mode-0 capture (stillness, NIS inflation, mag age, 1 lockout) vs the MATLAB `compareEmbeddedVsMatlab` figures; **negative control**: a 20 % change of the dip tolerance in INIT must give DIVERGE |
| `test_ble.py` | STATUS of 54 and 62 bytes; board discovery by name/address/RSSI; a stream cut into 20-byte notifications reassembles exactly; viewer fed by notifications from another thread (4× decimated stream: 0 lost, BLE line in the panel, `.bin` identical); a real gap on a decimated stream counted once; reception through the worker process (radio replaced by a recorded stream); headless `capture --ble` |
| `test_tools.py` | viewer replay (log, `.bin` identical to the stream), `.mat` round trip, `calib_mag_axes` recovers a known axis map and hard-iron, `fit_hard_iron`, `mag_check` finds a stale hard-iron and its absolute correction, sniffer diagnosis, CLI |

Fixtures in `tests/data`:
- `capture_mode1.bin` and `capture_mode0.bin` (160 kB each): frames produced by
  the firmware C code compiled on a PC with a simulated IMU. They have the same
  format as the board's.
- `filter_inputs.mat`: synthetic inputs for the filter parity test.
- `filter_reference.mat` and `compare_reference.mat`: outputs of the MATLAB
  code on those inputs.

To regenerate the references after a change in the MATLAB filters:

```bash
python tests/reference/make_inputs.py                  # from 02 - Tools/01 - Python
cd tests/reference && matlab -batch make_reference     # or: octave-cli --eval make_reference
```

## Package layout

```
02 - Tools/01 - Python/
├── README.md, pyproject.toml, requirements.txt
├── acwing/              programs that fly the drone: drone.py the words, link.py the conversation, orders.py the errors
├── acwing_tools/
│   ├── __main__.py      command line (acwing-tools)
│   ├── common.py        Struct, quaternion/rotation helpers
│   ├── proto_v2.py      decoders of the frames of protocol v2: flight, battery, position, motors (used by 07_ROS2)
│   ├── telemetry.py     CRC, parser, decoders, STATUS diagnosis
│   ├── filters/
│   │   ├── original.py  iekf_attitude + exp/log/skew (IEKF_originalVersion)
│   │   └── embedded.py  iekf_attitude_emb + core_* (IEKF_embeddedVersion, mirror of iekf.c)
│   ├── compare.py       embedded vs original/extended filter
│   ├── viewer.py        live 3D viewer + logging
│   ├── capture.py       raw capture, sniffer
│   ├── magcalib.py      axis map + hard-iron, sphere fit, calibration check
│   ├── logio.py         MATLAB-compatible .mat logs
│   ├── serial_io.py     serial port / file replay sources
│   ├── tcp_port.py      the simulator, as if it were a serial port
│   ├── ble_io.py        BLE source (bleak, in a worker process): scan, discovery, TLM notifications, CMD
│   └── simulate.py      synthetic telemetry stream (USB or BLE: decimated STATE,
│                        62-byte STATUS, notification cutting)
└── tests/               pytest suite, fixtures, MATLAB reference generators
```

**BLE requirements:** a Bluetooth 4.0+ adapter, with Windows 10+, macOS, or
Linux with BlueZ (`bluetoothd` running). No pairing is needed: the service is
open. A board connected to a phone is not visible to the PC: disconnect the
phone first.
