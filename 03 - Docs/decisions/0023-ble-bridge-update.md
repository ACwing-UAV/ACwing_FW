# 0023. The flight controller carries the firmware of the BLE bridge and loads it

- **Status:** Proposed. Written and tested on the PC, **never run on hardware**
- **Date:** 2026-12-27

## Context

The Bluetooth bridge (STM32WB5MMG) has no bootloader of ours ([ADR 0021](0021-h7-bootloader.md)): the STM32H743 must load it, through ST's
bootloader in ROM. The board has all the wires: the serial port of the link is the one that the ROM listens to (USART1, PA9 and PA10), and
the STM32H743 drives `WB_NRST` and `WB_BOOT0`. [ADR 0015](0015-firmware-and-app-updates.md) §2 had the app send a separate image.

## Decision

### 1. One image, not two

**The firmware of the STM32H743 contains the one of the bridge** (35 KB of 636), built from the same commit. The two ends of the link
always match, and there is one transfer and one signature. This replaces the image for the bridge of ADR 0015 §2.

### 2. When it loads

| The bridge | What the STM32H743 does |
|---|---|
| says another version, older or newer | loads its own |
| no STATUS after three resets, about 12 s | compares the whole flash with its image, and loads it if they differ |
| no STATUS, and the flash is right | writes nothing: `FIRMWARE GOOD: radio stack?` on the console |

Always with the **motors off**. The bridge counts as not healthy from the first moment, so nobody can arm meanwhile. A dead bridge in
flight is reset as before, never loaded. Two attempts for each start of the flight controller.

### 3. The loading

1. `WB_BOOT0` high, reset. The port goes to 115200 baud with even parity. CTS and RTS are released: on the bridge they are also the USB pins,
   where its bootloader looks for a PC.
2. The chip must say that it is an STM32WB55 (0x495).
3. Comparison up to the first difference.
4. Erase of the pages of the image only, 4 KB each. **The radio stack at the top of the flash is never touched**, nor are the option bytes.
5. Blocks of 256 bytes, each one read back. The first block, with the vectors, goes last: a program loaded half way never starts.
6. Start of the new firmware, which clears the flag "flash empty". Then `WB_BOOT0` low and one more reset.

About 10 s estimated: 7 to 8 s are the serial port.

## Alternatives

| Alternative | Why not |
|---|---|
| separate image from the app | a second transfer, a second signature, versions that may not match |
| update over the air by the bridge itself | code of ours next to the radio stack, and nobody to repair it after a cut |
| a faster serial port | the bootloader measures the baud rate on the first byte: 115200 is the speed that ST guarantees |
| compare only the first block | two versions can have the same vectors: the bridge would never be updated |

## Consequences

- **A new module still needs the debugger once**: for the radio stack of ST, not for our firmware.
- After every update of the flight controller the phone loses the connection for about 10 s: the app must say so.
- A bridge whose firmware starts and hangs is loaded again too: the boot pin works whatever the firmware does. This is not so for the
  flow board.
- To change the bridge, raise the version in `bridge_version.h`: with the same number the flight controller sees no difference.
- With the debugger on the bridge, a firmware of another version is overwritten by the flight controller.
- On the NUCLEO boards one more wire is needed, on the boot pin. Without it the two attempts fail and the link works as before.

## Validation

`Tests/test_bridge_load.c`: the loader against a model of the chip. The supply is cut, or the flight controller restarted, at 1467 moments
of a loading: the bridge always ends with the right firmware and the radio stack untouched. Also a wrong bit, another chip, silence,
refusals, one bit of difference in the last byte. `Tests/test_link.c`: the same model behind the real link: older firmware, empty chip,
armed, radio stack that does not start, boot pin not connected.

**Not tested:** the chip. The protocol (AN3155) and the numbers of the chip were checked against the sources of stm32flash and from memory: ST's
site was not reachable. The steps are in [ACwing_FW#197](https://github.com/ACwing-UAV/ACwing_FW/issues/197).
