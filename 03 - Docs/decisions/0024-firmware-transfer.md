# 0024. Firmware transfer to the STM32H743 over USB and Bluetooth

- **Status:** Proposed. Written and tested on the PC, **never run on hardware**
- **Date:** 2026-12-27

## Context

The bootloader of the STM32H743 exchanges two images ([ADR 0021](0021-h7-bootloader.md)), but the new one could only be written with the
debugger. [ADR 0015](0015-firmware-and-app-updates.md) §2 described a transfer before this board existed. Since then the firmware carries
the ones of the flow board and of the bridge (ADR 0022 and 0023): **one file updates the whole drone**.

## Decision

### 1. Commands

| Command | Content | Answer |
|---|---|---|
| `0x60` FW_INFO | – | FW frame, ACK |
| `0x61` FW_BEGIN | size u32, first 8 bytes of the SHA-256 of the image | FW frame, ACK |
| `0x62` FW_DATA | sequence 0, offset u32, bytes | **no ACK** |
| `0x63` FW_APPLY | – | ACK, then restart after 0.5 s |
| `0x64` FW_ABORT | – | ACK |

FW_DATA is the only command longer than 20 bytes: 240 bytes of image over USB, up to 238 over Bluetooth (MTU of the phone, less 9).

The drone sends the **FW frame** `0x12` at least 5 times a second during an update: phase, error, next offset, room after it. The sender
never goes beyond next + room, and goes back to next when it has not moved for half a second. A lost block, a repeated one or a lost
connection need nothing else: after a reconnection FW_BEGIN with the same image goes on from where it was.

There is no "end" command: with the last byte the drone checks the image by itself.

### 2. What protects the drone

| Rule | Why |
|---|---|
| only disarmed, no motor test, no calibration; during the transfer ARM, saving and the other commands are refused with reason 28 | the flash bank that receives also holds the configuration |
| KILL, DISARM and the reads always pass | |
| the check is MCUboot's own code: hash, signature, board. Before FW_APPLY | a wrong file is known at once, not after a restart |
| the sector with the request of the bootloader is erased first | what was there cannot start half overwritten |
| a firmware on trial takes no update (reason 29) | the other slot holds the way back |
| 2 minutes without data end the update | a phone that went away does not block the arming |
| one link at a time. APPLY and ABORT also from the other one | |

The running firmware is touched only by the bootloader, after FW_APPLY. A power loss before that changes nothing.

### 3. Bluetooth

The bridge passes the long writes in a frame of their own (`05`), after every other one: a KILL never waits for a block of image. The queue
is of 4 blocks; what does not fit is dropped and sent again. With a bridge older than 0.1.3 the drone says "14 bytes per block": slow, but
it works.

### 4. After the restart

The sender compares the hash of the running image with the one of its file, then waits for the "confirmed" flag, about 60 s. **The old
firmware comes back at the next restart if the power is removed before that.** The bridge loads its own new firmware meanwhile, and the
phone loses the connection for about 10 s more.

## Alternatives

| Alternative | Why not |
|---|---|
| ACK for each block | one round trip of the radio for each 238 bytes: 4 to 8 times slower |
| CRC for each block | both links already have one; the hash covers the whole image |
| confirmation asked to the user | the drone knows better than the user whether its sensors run (ADR 0015 §1) |

## Consequences

- Estimated: over USB 5 s for the erase and the transfer; over Bluetooth 10 to 40 s, with the phone; exchange 10 to 30 s; confirmation
  60 s. **To be measured.**
- 8 KB more for the USB port and 8 KB for the received blocks, in the memory for the DMA. One task more, at the lowest priority.
- **The development key is public.** An image signed with it is accepted by every board with today's bootloader: the key for the releases
  comes before any drone leaves the bench.
- The STM32WB55 answers UNSUPPORTED.
- The first update needs the debugger: bootloader and a firmware from 0.46.0.
