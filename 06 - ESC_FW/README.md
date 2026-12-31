# Firmware of the ACwing ESC

The four controllers of the ESC (AT32F421) run [AM32](https://github.com/am32-firmware/AM32), which is not ours. This folder has only what
the board needs on top of it: one target, the settings, and a build that always gives the same file.

**Never run on a board.** Built and compared with the AM32 source only.

| File | What |
|---|---|
| `acwing_target.h` | the target `ACWING_ESC_F421`: pins of `AT32DEV_F421`, 15 mV/A instead of 20 |
| `settings.py` | the settings page, field by field with the reasons; comparison of what was read back |
| `build.sh` | takes AM32 2.22 and its bootloader V20 at fixed commits and the compiler of the AM32 releases, builds, puts all in one image |

## Build

On Linux, with `git`, `make`, `curl` and Python 3. KV and number of magnets are the ones of the motor fitted, here T-Motor F1404 2900 KV:

```bash
./build.sh 2900 14
```

It gives `build/ACwing_ESC_normal` and `build/ACwing_ESC_reversed`, as `.bin` and `.hex`: bootloader, firmware and settings, 32 KB from
`0x08000000`. **With the settings already inside, no controller ever starts with an erased page**, which AM32 reads as 3D mode and telemetry
at intervals on.

## Program, before the boards are stacked

1. No battery and no propellers. 3.3 V and ground on their pads, SWDIO and SWCLK of one controller: positions in the
   [ESC specification](https://github.com/ACwing-UAV/ACwing_HW/blob/main/00%20-%20Docs/01%20-%20ESC_Docs/ACwing_ESC_spec.md), section 6.
2. Write `ACwing_ESC_normal.hex` with a tool that knows the AT32F421: the Artery ICP Programmer with an AT-Link, or an OpenOCD with
   `target/at32f421xx.cfg`. STM32CubeProgrammer does not know this chip.
3. Read 32 KB from `0x08000000` back to a file and compare:

    ```bash
    python3 settings.py check --kv 2900 --poles 14 read_M1.bin build/ACwing_ESC_normal.bin
    ```

4. The same for the other three.
5. Boards stacked, battery, still **no propellers**: motor test from the app, one motor at a time. M1 and M4 must turn clockwise seen from above,
   M2 and M3 counter-clockwise. For a motor that turns the wrong way write `ACwing_ESC_reversed.hex`, or swap two of its wires.

Do not update these controllers with the AM32 configurator: its firmware for other boards has a different current scale. Its settings page can be
read with it, and compared with `settings.py check` after a change.

## Licence

AM32 and its bootloader are GPL-3.0, as this repository. Whoever receives the images must be able to get the sources: the two commits in
`build.sh` and this folder.
