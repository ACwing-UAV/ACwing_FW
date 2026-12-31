# Flight log and USB download

The firmware records a flight log on the microSD
card of the board, and sends it to the PC over the FC's USB port. Recording and download are done by the
**LogTask**; the other tasks only put records in a queue.

| What | Where |
|---|---|
| On-flash format (shared with the PC decoders) | `App/log/log_format.h` |
| Sector ring store | `App/log/log_store.c` |
| Record queues, record builders | `App/log/log_queue.c`, `App/log/log_feed.c` |
| LogTask: recording policy, USB commands | `App/app/log_task.c` |
| microSD card | `app/log_file.c`, `app/card_file.c`, `app/sd_card.c`, `bsp/sdmmc.c` in `04 - FC_H7_FW` |
| Raw record of the IMUs | `app/raw_log.c` in `04 - FC_H7_FW` |
| Log in RAM, for the PC tests | `App/log/log_flash_ram.c` |
| USB link (framing) and CDC binding | `App/telemetry/usb_link.c`, `App/bsp/usb_cdc.c`, `App/bsp/usb/`; `bsp/usb_otg.c` in `04 - FC_H7_FW` |
| PC: download and decode | `acwing-tools log …` (Python, USB or BLE), `acwingLogDownload` (USB or BLE) / `acwingLogDecode` (MATLAB) |

## Data path

```mermaid
flowchart LR
  IMU["ImuTask<br/>LR_ATT, LR_VERT 50 Hz<br/>LR_MOTOR 20 Hz<br/>LR_FLIGHT, LR_EST, LR_NAV 10 Hz<br/>LR_TEMP 1 Hz<br/>LR_EVENT"] -- "queue 4 KB" --> LT
  BT["BattTask<br/>LR_POWER 10 Hz"] -- "queue 512 B" --> LT
  LT["LogTask · Low<br/>page buffer 256 B"] -- "page program,<br/>sector erase" --> FL[("microSD card")]
  PC(["PC: acwing-tools log"]) <-- "USB CDC<br/>A5 5A frames" --> LT
  APP(["ACwing Pilot"]) <-- "BLE: last flight<br/>(via the AppTask)" --> LT
```

- **Producers never block.** Each producing task has its own lock-free
  single-producer single-consumer byte ring. A record goes in whole or not
  at all; when a ring is full the record is counted as lost, and the LogTask
  writes an `LR_DROP` record with the count.
- **Rings sized for a slow write.** A card can stop for some hundred milliseconds. The ImuTask ring holds about 1.2 s of records (≈ 3.2 kB/s; 1 s with the
  motors, ≈ 4.1 kB/s), so a slow write does not lose data.
- **The LogTask is the only owner** of the flash and of the store: no locks.
  It runs at `osPriorityLow`, every 10 ms (1 ms while a download runs). The card has its own bus, SDMMC1.

## Recording policy

| logMode (param 70) | Behaviour |
|---|---|
| 0 | off |
| 1 (default) | one log per flight: from ARM to 1 s after DISARM |
| 2 | one log per power-on, always recording |

- Records produced before the log opens are discarded, except the events: the
  last 8 events (≤ 2 s old) are written right after `LR_INFO`, so the ARMED
  event is in the log although the log opens a few milliseconds after it.
- **USB has priority.** Any log command from the PC (list, read, erase) closes
  the open log **before** answering, and pauses recording for 5 s after the
  last command. A download never reads a log that is still being written, and
  the list shows every log final. Since firmware 0.16.1 this holds for the
  list too; before, it showed the newest log as "recording". The same holds
  for the BLE "last flight". With `logMode` 2 a new log opens when the 5 s
  pause ends, so while the Flight logs screen shows a BLE entry the app
  repeats the list every 3 s to keep the pause going (#97). Otherwise a
  Download pressed later got the short new log.
- **Record rates are exact on average.** The 50 Hz and 10 Hz records advance
  their next time by exactly one period (`logf_due`), so the IMU rate does not
  slow them down. Before firmware 0.16.1, with an IMU that runs at 916 Hz, they came out at about 46 Hz and 9 Hz.
- The rate is about **3.4 kB/s**: 16 MB hold about 80 minutes. With the motors it is about 4.3 kB/s. When the flash
  is full the oldest sectors are erased and reused.

## On-flash format (format 1)

The flash is a **ring of 4 KB sectors**. A log is a run of consecutive
sectors. Every sector starts with a header:

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | magic `0x474C4341` ("ACLG") |
| 4 | u32 | serial: global sector counter, the newest sector has the highest |
| 8 | u16 | log id |
| 10 | u16 | sequence of the sector in the log (0 = first) |
| 12 | u32 | uptime when the log started, ms |
| 16 | u8 | format (1) |
| 17 | u8 | reserved |
| 18 | u16 | CRC-16/CCITT-FALSE of bytes 0–17 |

Then records, until the end of the sector or the first `0xFF` (erased):

```text
[type u8][len u8][payload: len bytes][crc8]      CRC-8/SMBUS over type, len, payload
```

A record never crosses a sector. All values are little-endian.

| Type | Record | Rate | Content |
|---|---|---|---|
| `0x01` | INFO | first record | firmware, board, format, start time, CAPS sensors |
| `0x02` | TIME | after INFO, and when the app sets the clock | uptime, UTC seconds and ms, the phone's time-zone offset (firmware 0.6) |
| `0x10` | ATT | 50 Hz | quaternion (×32767), gyro (mrad/s), acc (mg) |
| `0x11` | VERT | 50 Hz | h, vz, height and climb set points, thrust, ToF, flow quality, pressure, flags |
| `0x12` | FLIGHT | 10 Hz | armed, mode, automatic action, failsafe bits, flags, sticks, app-link silence |
| `0x13` | EVENT | on event | level, code, argument (same codes as the EVENT frame) |
| `0x14` | EST | 10 Hz | gyro bias, attitude uncertainty, vibration, loop rate, jitter, CPU, magnetic interference |
| `0x15` | MOTOR | 20 Hz, boards with the telemetry of the ESCs (firmware 0.42) | for each motor throttle, electrical speed, temperature of the ESC; magnets of the rotor; motors suspected and lost; missing torque ([below](#motors)) |
| `0x16` | NAV | 10 Hz, from the first good solution of the GNSS (firmware 0.48) | position and velocity of the estimate and of the receiver, accuracy, declination, error of the heading, solutions refused ([below](#position)) |
| `0x17` | TEMP | 1 Hz (firmware 0.54) | temperatures of both IMUs and of the barometer, pressure as the sensor gave it, drift taken away from it ([use](sensors.md#drift-of-the-barometer-with-temperature)) |
| `0x20` | POWER | 10 Hz | vbat, current, mAh, cell (sagged and at rest), %, level, R per cell, cells, present |
| `0x7F` | DROP | when records were lost | count, producer |

The exact layouts are the packed structs of `log_format.h`, checked with
`_Static_assert`; the Python and MATLAB decoders follow them.

### Motors

The MOTOR record shows why the drone gave up a motor, or did not ([Loss of one motor](control.md#loss-of-one-motor)):

- **suspect**: the telemetry says that the motor does not turn, or its ESC is silent. It alone changes nothing.
- **missing**: torque missing on roll and pitch, divided by the collective. The share of the thrust of motor $k$ that is missing is
  $n/2\,(m_r R_k + m_p P_k)$, with $R_k$, $P_k$ of the [layout](control.md#motor-layout); above 0.5 for 20 ms the motor is given up.
- **lost**: the drone flies without it. A motor good in the speeds and in `lost` is a false alarm: keep that log.
- The speed is the electrical one in steps of 100 rpm: mechanical rpm = 200 × value / magnets. The decoders do it, with `motorPoles` as it was in flight.
- The telemetry gives about 40 values per second for each motor, so the record takes every second one.

### Position

The NAV record compares the estimate with the last solution of the receiver, both in metres to the true north and west of `origin`.

- **estimate and receiver:** the solution is late. In a flight at constant speed the difference is speed × delay: that measures the delay
  assumed by the filter (0.12 s).
- **usable** false in flight = the position was lost; `accurate` false = the accuracy of the receiver was the reason.
- **heading_err:** the error of the compass that the motion shows, 0 while there was too little acceleration. Values that stay above
  10° ask for a new calibration of the compass. `heading_wrong` = above 40°, position not used.
- **refused** that grows in every flight = noise limits too tight, or a bad place for the antenna.

### Wall clock

The FC has no battery-backed clock, so a record time is milliseconds after
power-on. The app (and the PC tools before they list the logs) sends
**SET_TIME** with the phone's UTC time and time-zone offset; the LogTask keeps
it as an offset from the uptime until the next reset and writes an `LR_TIME`
record right after `LR_INFO` of every new log, and into the open log when the
command arrives. The decoders turn it into a date (`wallclock` in Python and
MATLAB, `DecodedLog.wallclock` in the app). A new record type does not change
the format number: older readers skip it as unknown.

## The store

- **Mount** (at boot): the store reads the 20-byte header of every sector
  once, finds the newest sector by
  its serial, and rebuilds the list of logs from the oldest. The next write
  goes to the sector after the newest.
- **Writing**: records are packed into a 256-byte page buffer; a full page is
  programmed at once. A new sector is erased just before use. A log always
  starts on a new sector.
- **Power loss** loses at most the page in RAM. The record cut at the last
  programmed page fails its CRC and the reader skips it; the log stays
  readable.
- **Wrap**: erasing the oldest sector shortens the oldest log, which becomes
  *truncated* (its first sector is gone, the rest still decodes); a log that
  loses all its sectors disappears from the list. A log that would overwrite
  its own first sector is closed.
- **Erase**: LOG_ERASE erases the sectors that hold data (or the whole chip
  when the driver offers it); log ids restart from 1.

## microSD card (STM32H743)

The flight board has a card in place of the NOR flash. The store is the same ring of sectors, inside **one file**:

```mermaid
flowchart LR
  LT["LogTask<br/>log_store.c"] -- "sectors, pages" --> LF["log_file.c"]
  LF -- "blocks of 512 bytes" --> SD["sd_card.c<br/>SDMMC1, 1 line, 12.5 MHz"]
  SD --> F[("ACWING.LOG<br/>16 MB in one piece")]
  LF -. "only when the card is prepared" .-> FF["FatFs"] -.-> SD
```

- **In flight the file system is not touched.** The file is made once, with all its space in one piece; then the firmware writes only
  inside it. A loss of supply costs the last block of 512 bytes, never the other logs or files.
- **At each start** the firmware looks at the 4096 sectors: some seconds before a log can begin (estimate, to be measured). A flight
  armed before that is recorded from there on.
- **First start with a card:** longer, to make the file. If the supply goes in that moment, a card can be left with a damaged
  folder, as with any device: use an empty card, or one with a copy.
- **Cards:** FAT32 or FAT16, 16 MB free. exFAT (cards above 32 GB as sold) is refused: format them as FAT32.
- The firmware deletes nothing. An `ACWING.LOG` that it cannot use stays there, and there is no log.
- **Card lost in flight:** seen at the next write. A new attempt every 5 s, in flight too; the recording goes on in a new log.
- The app shows the log only when a card is ready, and the last flight over Bluetooth works as with the flash. All the
  logs, and the erase, over [USB](#usb-link).

To read the card on a PC, copy the file and split it:

```bash
acwing-tools log split ACWING.LOG --out-dir logs       # one acwing_flight_<id>.bin for each flight
acwing-tools log decode logs/acwing_flight_00003.bin --csv out
```

MATLAB reads the same `.bin` files. The date of the file on the card means nothing; the one inside the log comes from the app.

## Raw record of the IMUs

The flight log has 50 Hz: it cannot show vibration, which starts near 190 Hz in hover. `rawLog` (param 122) records **every sample of both
IMUs** as it comes from the sensor, in a second file of the card. **Off from the factory**; read only while disarmed.

| rawLog | Records |
|---|---|
| 0 (default) | nothing, and no file is made |
| 1 | from ARM to 1 s after DISARM |
| 2 | always |

```mermaid
flowchart LR
  IMU["ImuTask<br/>every FIFO read of IMU 1 and 2"] -- "128 blocks of 512 bytes<br/>in AXI SRAM" --> LT["LogTask"] --> F[("ACWING.RAW<br/>128 MB in one piece")]
```

- **The flight loop never waits.** A full buffer drops the read and counts it. It holds about 0.9 s at 1920 Hz; a card may stop for 250 ms.
- **Rate:** about 40 kB/s at 960 Hz, 75 kB/s at 1920 Hz. The file is a ring: the newest 50 or 30 minutes stay.
- **Each read has** its time in CPU cycles and a number, each block a CRC. Every 4 s the scales, the axes, the sample rate and the filters are
  written again.
- **The file is made on the ground**, once, as `ACWING.LOG` and after it. A loss of supply costs at most the last second. An `ACWING.RAW` that is not
  ours is left as it is, and nothing is recorded.
- **"Raw" is after the filters of the sensor.** The gyroscope passes up to about 150 Hz, the accelerometer only up to 10 Hz (LPF2): a line of the
  motors is attenuated in the first and almost gone in the second. Use the gyroscope for the lines.
- The file is not sent over USB or Bluetooth: take the card out. Layout: `app/raw_log.h`.

```bash
acwing-tools raw ACWING.RAW --log logs/acwing_flight_00003.bin --plot out --csv out
```

It gives the real sample rate, the samples lost, the time between the reads and the lines of each axis, with the motors that turn at that
frequency or at half or a third of it, the rms and the samples at full scale. `--log` is the flight log of the same power-on: without the telemetry of the ESCs there are no speeds.

## USB link

The FC enumerates as a **USB CDC virtual COM port** (ST's development VID/PID
0x0483/0x5740, so the standard drivers bind on every OS). The baud rate set
by the PC is ignored. Both directions carry protocol v2 frames
(`A5 5A | TYPE | LEN | PAYLOAD | CRC16`):

- PC → drone: type `0x20` **CMD**, payload `op, seq, args` (the same bytes as
  a BLE command write);
- drone → PC: `0x10` LOG_ENTRY, `0x11` LOG_DATA, `0x0E` ACK, and the
  telemetry of the ground link.

| Command | Op | Arguments | Answer |
|---|---|---|---|
| LOG_LIST | `0x50` | – | one LOG_ENTRY per log, then ACK |
| LOG_READ | `0x51` | id u16, offset u32, length u32 (0 = to the end) | LOG_DATA frames (id u16, offset u32, ≤ 240 bytes), then ACK |
| LOG_ERASE | `0x52` | `"WIPE"` | ACK IN_PROGRESS, then ACK when done |
| SET_TIME | `0x43` | unix_s u32, ms u16, tz_min i16 | ACK (BLE too; not a log command: it does not pause the recording) |

LOG_ENTRY: id u16, index u8, count u8, flags u8 (bit 0 truncated, bit 1 being
written), sectors u16, start time u32 (ms after power-on), bytes u32.

The ACK always comes **after** the data, so it means "complete". LOG_READ and
LOG_ERASE are refused with `ARMED` while armed; an unknown id is
`INVALID / OUT_OF_RANGE`; a board without log flash answers
`REJECTED / SENSOR_MISSING`. The LogTask executes the log commands and
SET_TIME; it passes every other command to the AppTask, which carries
parameters, calibrations and telemetry over USB and refuses the flight
commands ([USB: a ground link](protocol-v2.md#usb-a-ground-link)). The parser
resynchronises after a bad CRC, so a corrupted frame does not swallow the
next command.

CAPS bit 11 FLASH_LOG is set when a log store is mounted, and SYSTEM.log is
the percentage of sectors in use.

## Over Bluetooth: the last flight

The same LOG_LIST and LOG_READ work over BLE, on every platform the app runs
on (iOS included, where USB is not available), limited to **the last
flight**:

- the commands are written raw to the CMD characteristic (`op, seq, args`);
  the AppTask, which owns the BLE rings, forwards them to the LogTask through
  an SPSC queue, and moves the answers (LOG_ENTRY, LOG_DATA, ACK) to the HI
  ring through a second queue;
- LOG_LIST lists only the newest log; LOG_READ accepts only that log
  (`REJECTED / OUT_OF_RANGE` otherwise); LOG_ERASE is `UNSUPPORTED`;
- both are refused while armed, and arming stops a running download;
- log frames may fill the HI ring up to 60 %, so ACKs and events keep their
  room; while a download runs, the STATE stream (LO ring) is starved.

At a few kB/s up to ~20 kB/s (depending on the phone), a 5-minute flight
(about 1 MB) takes 1–3 minutes. The whole memory and the erase stay on USB,
which is about 50 times faster. From a PC: `acwing-tools log get --ble`.

## On the PC

```bash
acwing-tools log list --port /dev/ttyACM0          # COM7 on Windows
acwing-tools log get --port /dev/ttyACM0           # all logs -> acwing_flight_<id>.bin
acwing-tools log get 12 13 --port COM7 --out-dir logs
acwing-tools log get last --port COM7                # the newest log only
acwing-tools log decode logs/acwing_flight_00012.bin --csv out --mat out
acwing-tools log erase --port COM7 --yes
acwing-tools log get --ble                         # the last flight over Bluetooth (needs bleak)
```

`decode` prints a summary (duration, battery from start to end, minimum cell,
mAh, events) and writes one CSV per record type and/or a `.mat` file (variable
`F`). In MATLAB:

```matlab
run('<repo>/02 - Tools/00 - Matlab/initPath.m')
files = acwingLogDownload('COM7', 'all', 'logs');   % or 'ble' / 'ble:ACwFC': last flight only
F = acwingLogDecode(files{end});
acwingLogDownload('COM7', 'erase')                  % USB only, asks to type YES
plot(F.power.t, F.power.cell), hold on, plot(F.vert.t, F.vert.h)
```

The Python and MATLAB decoders give the same numbers on the same file, and the
two download clients follow the same rules (chunks of 256 KB over USB and 32 KB
over BLE, the wait extended only by log frames, so the telemetry a ground link
streams never hides a lost ACK). Tests: `tests/test_flightlog.py` and
`00 - Matlab/tests/testFlightLog.m` (MATLAB or Octave), both in CI.

## Status and limits

- **Card and USB** have been used only on the PC and in the emulator, never a real card or a real PC.
- **The app**: ACwing Pilot has a Flight logs screen (Settings › Drone &
  firmware): the last flight over BLE on every platform, every log and erase
  over USB through Web Serial (Chrome/Edge on PC and Mac, Android Chrome), a
  viewer and `.bin`/CSV export identical to the Python tools. Tested against
  the app's simulator and the firmware test vector, not yet against a board.
  USB inside the native Android app is still open (needs a USB-serial plugin);
  see [`HANDOVER_APP.md`](https://github.com/ACwing-UAV/ACwing_FW/blob/main/02%20-%20Tools/02%20-%20App/HANDOVER_APP.md).
