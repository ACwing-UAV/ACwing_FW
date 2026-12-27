# 0022. The flight controller carries the firmware of the flow board and loads it

- **Status:** Proposed. Written and tested on the PC, **never run on hardware**
- **Date:** 2026-12-27

## Context

The flow board has an STM32C011 with 16 KB of flash: no room for a bootloader of ours. ST's bootloader in ROM answers on I²C, on the same
two pins as the Qwiic cable. [ADR 0015](0015-firmware-and-app-updates.md) §3 had the app send a second image, for the flow board, that the
flight controller would store, check and pass on.

## Decision

### 1. One image, not two

**The firmware of the STM32H743 contains the one of the flow board** (about 4 KB of 640), built from the same commit. When the bridge
answers with another version, older or newer, the flight controller loads its own. This replaces the FLOW target of ADR 0015 §2 and §3.

- The two always match: nobody can fly a combination that was never tested.
- One transfer and one signature. The image of the flow board is under the signature of the flight controller's.
- A new flow board needs no debugger: an empty chip starts its ROM bootloader by itself.

### 2. The way in

The firmware 1.1 of the bridge has a register `BOOT` that wants the four bytes "BOOT" in one write. The bridge then sets the flag
"flash empty" (`FLASH_ACR`) and resets. With that flag the chip starts from the ROM. The flag is lost with the supply, so a power cut before
the erase brings the old firmware back.

After the loading the bootloader jumps to the new firmware, which clears the flag and resets once more.

### 3. The loading

- Only with the **motors off**. Armed half way: it waits, and the drone has no optical flow for that flight.
- One bus transaction every 10 ms, so ToF, compass and receiver keep being read. About 5 s.
- The chip must say that it is an STM32C011. Another device at 0x64 is not written.
- Erase, then write and read back in blocks of 128 bytes. **The first 8 bytes go last**: until then the chip counts as empty, and a power
  cut brings it back to the ROM bootloader. The flash writes 8 bytes at a time, so they are all there or not at all.
- Three loads for each start of the flight controller, then `UPDATE FAILED` on the console.

## Alternatives

| Alternative | Why not |
|---|---|
| two images from the app (ADR 0015 §3) | a second transfer, a second signature, versions that may not match |
| jump to the ROM from the firmware | the chip is not as after a reset: watchdog running, clocks and I²C changed |
| only newer versions | after a return to an older flight firmware, the two would not match |
| a small bootloader of ours | 16 KB in all, and one more thing to maintain |

## Consequences

- **A bridge with firmware 1.0 cannot enter its bootloader**: one last load over SWD. It works as before until then.
- A bridge firmware that starts and hangs can no longer be asked: SWD. So the bridge must be tried on the bench before a release.
- The STM32WB55 bench does not load it: its firmware has no image inside.
- The flight controller restarted in the middle: on the flight board the port loses its supply too, so it starts again. On the NUCLEO the
  bootloader can be left waiting inside a command: remove the USB supply and give it back.
- The app does not show it yet. The console of the STM32H743 does.

## Validation

`Tests/host/test_flow_load.c` runs the loader under the task of the sensors against a model of the chip: supply cut at each of the 528
transactions, and restart of the flight controller at each of them. The bridge always ends with the right firmware. Also: a wrong bit, a
worn flash, silence, another chip, arming half way.

**From memory and second-hand sources, to be confirmed on the board:** ST's site was not reachable. The protocol was checked against
stm32flash, the flag against a search result of RM0490, the address 0x64 and the pins against earlier notes. The steps are in
[ACwing_FW#197](https://github.com/ACwing-UAV/ACwing_FW/issues/197).
