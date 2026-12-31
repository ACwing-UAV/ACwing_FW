# 0017. STM32H743: flash map and configuration journal

- **Status:** Proposed. Implemented and host-tested; **never run on hardware**
- **Date:** 2026-12-25

## Context

The configuration (parameters, name, calibrations: one image of 1420 bytes) is saved by `App/app/cfg_store.c`, which
writes two pages in turn. That suits small pages, of about 4 KB. The flash of the STM32H743 is different:

| | Small pages | STM32H743 |
|---|---|---|
| smallest erase | 4 KB, about 25 ms | **128 KB, of the order of seconds** |
| smallest write | 8 bytes | **32 bytes** ("flash word") with its own ECC, once per erase |
| during an erase | the CPU stops | the CPU stops only if it reads **the same bank** |
| word half written by a power loss | an interrupt (NMI) | reading it gives a **bus fault** |

Two pages of 128 KB erased at every save would work, but every save would take seconds and would wear the flash.
The map must leave room for MCUboot on this chip.

## Decision

### 1. Flash map

| Bank | Sectors | Address | Size | Use |
|---|---|---|---|---|
| 1 | 0 | `0x08000000` | 128 KB | bootloader ([ADR 0021](0021-h7-bootloader.md)) |
| 1 | 1–7 | `0x08020000` | 896 KB | slot 0: the application that runs |
| 2 | 0–5 | `0x08100000` | 768 KB | slot 1: the received update |
| 2 | 6–7 | `0x081C0000` | 256 KB | configuration |

- **The code runs from bank 1; everything that the application erases is in bank 2.** The flash reads one bank while it
  erases the other, so an erase does not stop the flight code, the interrupts or the motor outputs. Besides, the
  commands that save are refused while armed, as today.
- **One exception:** MCUboot's "image confirmed" flag is in slot 0, so in bank 1. It is one word and no
  erase, written while disarmed (ADR 0015).
- **The slots differ by one sector on purpose:** swap-using-move, the method of ADR 0015, wants one sector more in
  slot 0. The largest image is 640 KB with header and signature. The shared code is 118 KB today.
- An image for the debugger starts at `0x08000000`, one for the bootloader at `0x08020400`. The linker script limits both to
  636 KB: what links always fits its slot.
- `app/flash_map.h` is the only definition. `Tests/check_flash_map.py` compares it with the linker script and with the
  rules of MCUboot.

### 2. Configuration: a journal

- Each sector has 32 slots of 4 KB. A save writes one record in the next free slot; **nothing is overwritten**. When
  the sector is full, the other one is erased and continues: one erase every 32 saves.
- A record is a header (one flash word: magic, id, length, sequence, CRC-32 of the data, CRC-32 of the header) and
  the data.

| Rule | Reason |
|---|---|
| the header is written first | a slot with data in it is never taken for a free one |
| a record counts only if both CRCs are right | a record cut by a power loss does not exist |
| each write is read back; if wrong, the next slot is used | a word cut while written may look blank and not take data |
| only the sector **without** the newest record is erased | the last good configuration is always there |
| that sector is erased just before its first record, even if it looks blank | an erase cut by a power loss may look finished |
| no state in RAM: every call looks at the flash | nothing to get out of step |

**A power loss at any point costs at most the record being written.** The save before it stays valid.

### 3. `cfg_store.c` on the journal

One save is one record; its id is the version of the image. After a firmware update that raises the version and is taken
back by the bootloader, the older firmware still finds its own images. `app/cfg_flash.c` is the whole link between the two.
The journal is in `04 - FC_H7_FW`, because only this chip uses it (ADR 0016).

Until firmware 0.50.3 `cfg_store.c` was the one of earlier prototypes, unchanged: it had two pages, its own CRC and its own
sequence number on top of those of the journal, and two copies of the image in RAM. The two protections did the same work.

### 4. Hardware access

- `bsp/nvm_h7.c`, on `bsp/flash_h7.c`, takes offsets inside the configuration area: no mistake of a caller can erase the code.
- **Damaged words:** they are read with the bus fault turned into a flag (`FAULTMASK` + `BFHFNMIGN`, then `DBECCERR`),
  so a record cut by a power loss cannot stop the start-up. Interrupts are off for the eight reads of one word.
- **Cache:** the MPU makes the area Device memory. It never enters the cache, and the CPU never reads it ahead by
  itself, which would stop it during an erase. The driver still invalidates the cache after each write.
- **Watchdog:** an erase waits with `osDelay()`, so the other tasks run and feed it. All waits have a limit.

## Alternatives

| Alternative | Why not |
|---|---|
| two sectors used as two pages | seconds and one erase for every save |
| both sectors in different banks | the one in bank 1 would stop the code during its erase |
| swap of the two banks by hardware for the updates | it would also move the configuration, and needs a slot per bank of the same size |
| external flash or microSD | a second driver at start-up, and the card can be removed |
| EEPROM emulation of ST | needs their HAL and stores small variables, not one image |

## Consequences

- The configuration takes 256 KB for an image of 1.4 KB. The chip has 2 MB.
- One save in 32, and the first on a new chip, takes the time of an erase. The AppTask waits meanwhile, so its commands
  and its acknowledgements wait too. **To check when the AppTask runs on this chip:** the watchdog limit of that task,
  and how long the app waits for the answer to a save. KILL does not pass through the AppTask.
- `SWAP_BANK` in the option bytes must stay 0.
- A firmware that changes the record format must still read this one.

## Validation

**Host** (`journal_test`), on a flash simulated in RAM that counts every broken rule: word written twice, sector used
after an erase that was cut.

| Case | Result |
|---|---|
| 1000 records | all read back; 16 erases per sector |
| power loss at every write and every erase of 140 records, in three ways (word that looks blank, word with an ECC error, word complete) | the new record or the previous one, always whole; then it goes on |
| a second power loss, at every step of the next record (records at the sector changes) | the same |
| 5000 random power losses on the same chip | it goes on |
| ECC error in any word of the newest record | the previous one |
| everything damaged, or content of something else | no configuration (defaults); the next save works |
| words that do not keep their data | next slot, then the other sector |
| `cfg_store.c` on top, 200 saves, power loss at every step at the sector changes | the new image or the previous one |
| sequence number over 2^32 | right order |

**Emulator** (Renode 1.17.1, `make FLASH_TEST=1`): the register sequence is accepted; 70 saves with three erases, none
failed; reset in the middle of the saves: the last configuration is read; one word of it damaged: the one before.
The emulator has no ECC, no "written once" rule, no cache and no time for erase and write.

**On the NUCLEO, still to do:** the same `FLASH_TEST=1` image ([README](https://github.com/ACwing-UAV/ACwing_FW/tree/main/04%20-%20FC_H7_FW)
of the project): ECC error without a fault, time of an erase, code not stopped during an erase, then the power removed
during the saves.
