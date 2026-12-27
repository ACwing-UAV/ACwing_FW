# 0021. Bootloaders: MCUboot on the STM32H743, ST's ROM bootloaders for the other two chips

- **Status:** Proposed. The one of the STM32H743 is written, tested on the PC and in the emulator, **never run on hardware**
- **Date:** 2026-12-27

## Context

[ADR 0015](0015-firmware-and-app-updates.md) was written when the flight controller was an STM32WB55. The flight board now has
two microcontrollers ([ADR 0016](0016-h7-and-ble-bridge.md)), and the flow and GPS boards hang on its Qwiic ports.

| Chip | Flash | How new firmware can get in |
|---|---|---|
| STM32WB55, bench | 512 KB for the application | MCUboot, already there (ADR 0015 §1) |
| **STM32H743**, flight board | 2 MB, sector of 128 KB, words of 32 bytes with an ECC | nothing but the debugger, and ST's ROM bootloader over USB (BOOT button) |
| STM32WB5MMG, Bluetooth bridge | 1 MB, shared with ST's radio stack | ST's ROM bootloader on USART1: the board connects it to USART3 of the H743, which also drives `WB_NRST` and `WB_BOOT0` |
| STM32C011, flow board | 16 KB | ST's ROM bootloader on I²C, on the same two pins as the Qwiic cable |
| Teseo-LIV4F, GPS board | a finished receiver of ST, **no microcontroller of ours** | ST's Teseo Suite on the test pads: PRG and RST are not on the cable |

## Decision

### 1. One bootloader of ours per drone, on the STM32H743

| Chip | Decision |
|---|---|
| STM32H743 | **MCUboot**, the same sources and key format as the STM32WB55, with the flash of this chip (below) |
| STM32WB5MMG | no bootloader of ours. The H743 loads it through the ROM bootloader, from the image inside its own firmware: [ADR 0023](0023-ble-bridge-update.md) |
| STM32C011 | no room for one. The same, as in ADR 0015 §3. The firmware of the flow board needs a command to enter the ROM bootloader. To be written |
| Teseo-LIV4F | nothing to write. The flight controller could read and show its version |

If a load through a ROM bootloader is cut half way, that chip does not start, but its ROM bootloader still answers: the H743 tries
again. The H743 has nobody that could do the same for it, so it needs two images and a way back.

### 2. MCUboot on the STM32H743

- Map of [ADR 0017](0017-h7-flash-map-and-configuration-journal.md): bootloader in sector 0, the running image in slot 0, the
  received one in slot 1. Method of ADR 0015: exchange, one run on trial, confirmation, or back to the old one.
- **It starts from the internal oscillator** and leaves the clocks alone: a dead crystal does not stop an update, and the
  application finds the chip as after a reset.
- **Motor outputs safe first.** An exchange takes some tens of seconds: the pins stay low all the time.
- **The watchdog runs before the jump** (0.5 s): a new image that stops before it starts its own is taken back too.
- **An image names its board.** Flight board and NUCLEO have the same chip and different pins, so the wrong image would drive the
  wrong ones. `imgtool --cid h7-<board>` puts the name under the signature and MCUboot refuses any other.
- The application confirms after 60 s of IMU and attitude estimate running, disarmed (`boot_confirm.c`, the same as on the STM32WB55).
  It is one word in bank 1: the CPU stops for 0.1 to 0.2 ms.

### 3. A write cut by a power loss

On this chip a flash word that was being written when the power failed gives an ECC error, which is a bus fault, and must not be
written again before an erase. MCUboot knows only "written" and "blank". `boot/port/slot_flash.c` translates:

| Damaged word | Read as | Why |
|---|---|---|
| the magic number, last word of a slot | blank | it is written last: without it there is no request, and MCUboot erases before it writes there again |
| any other mark | done (0x01) | MCUboot writes a mark **after** the step it stands for. Read as blank, the step would be repeated when its source may be gone: **no image left** |
| in an image | 0x01 | hash and signature are wrong, as they must be |

### 4. Two builds

- `make`: linked at `0x08000000`, for the debugger, as before. **Loading it erases the bootloader.**
- `make MCUBOOT=1`: linked at `0x08020400` and signed. The CI builds both.

## Alternatives

| Alternative | Why not |
|---|---|
| hardware swap of the two banks | no trial run with a way back; it would move the configuration too (ADR 0017) |
| run from either slot without an exchange | two builds for each version, linked at two addresses; the code would erase the bank it runs from |
| only the USB bootloader in ROM | BOOT button and a PC, no signature, no way back |
| a bootloader of ours on the STM32WB5MMG | a second one to maintain, next to the radio stack, for a chip that the H743 can always load again |

## Consequences

- **This does not yet bring an update from the app.** The images reach the slots with the debugger. The transfer (ADR 0015 §2), the two
  loaders for the bridge and the flow board, and the app are the next steps, in this order.
- A start takes longer: hash and signature of about 180 KB at 64 MHz. Estimated below one second, to be measured.
- An exchange moves whole sectors of 128 KB. With the image of today, estimated 10 to 30 s: the app will have to say so.
- One case ends with the old image though nothing is wrong with the new one: power lost at the very last write before the trial run. It
  is asked again.
- The development key is public: **whoever has the repository can sign an image**. The releases need their own key (ADR 0015 §4),
  and a bootloader built with it, before any drone leaves the bench.
- The bootloader of the STM32WB55 does not look at the board. If that chip ever flies again, it needs the same check.

## Validation

**On the PC** (`boot_test`, in `make check`): the real MCUboot on the whole flash, with the rules of the chip (a word written once per
erase, words and sectors damaged by a cut).

| Case | Result |
|---|---|
| trial, revert, confirmation, the largest image | as decided; configuration never touched, no word written twice |
| other key, other board, no board, one bit changed, a word that cannot be read | refused, the old image starts |
| power cut at **every** erase and mark, and at a sample of the copies, in three ways: trial, revert, permanent, larger image (`boot_test all`: 5061 cuts) | always starts, always the right image |
| a second cut in the first steps of the recovery (1932 pairs) | the same |
| confirmation or request cut | the old or the new image, and it stays |
| damaged marks read as blank instead, on purpose | the test finds boards that do not start: the rule of §3 is needed |

**In the emulator** (Renode, `boot.resc` and `boot_confirm.resc` in `Tests/renode`): bootloader and signed image of the NUCLEO, trial of a new version, revert,
trial again, confirmation after a minute, reset: it stays. The emulator has no ECC and no time for the flash.

**Not tested:** the chip. The steps are in issue [ACwing_FW#197](https://github.com/ACwing-UAV/ACwing_FW/issues/197).
