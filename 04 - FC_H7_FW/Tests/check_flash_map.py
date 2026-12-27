#!/usr/bin/env python3
"""The flash map (app/flash_map.h, ADR 0017) against what depends on it:

  - an image without the bootloader starts at the beginning of bank 1; with it, after the header in slot 0 (Makefile). Neither
    can be longer than one that fits its slot;
  - the bootloader is linked in its own sector (boot/Makefile);
  - the largest image of the map is the one that swap-using-move allows, computed here as MCUboot does (app_max_size() in
    swap_move.c: the swap state takes whole sectors, and slot 0 needs one more to move the image by one sector);
  - the code of the application never leaves bank 1, the bank that it does not erase.
"""
import os, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))


def read(rel):
    with open(os.path.join(HERE, "..", rel), encoding="utf-8") as f:
        return f.read()


def defines(text):
    d = {}
    for name, value in re.findall(r"^#define\s+(\w+)\s+(.+?)\s*(?:/\*.*)?$", text, re.M):
        expr = re.sub(r"\b(0x[0-9A-Fa-f]+|\d+)u\b", r"\1", value)
        expr = re.sub(r"\b([A-Z]\w+)\b", lambda m: str(d[m.group(1)]), expr).replace("/", "//")
        d[name] = eval(expr, {"__builtins__": {}})               # arithmetic on numbers, from our own header
    return d


def flash_region(ld):
    m = re.search(r"^\s*FLASH\s*\(rx\)\s*:\s*ORIGIN\s*=.*?:\s*(0x[0-9A-Fa-f]+)\s*,\s*LENGTH\s*=.*?:\s*(\d+)K", ld, re.M)
    return int(m.group(1), 16), int(m.group(2)) * 1024


def swap_move_max(m):
    """3 writes per sector of the slot, 4 more words of flags and sizes, the magic: far below one sector, rounded up to it"""
    sector, write = m["FLASH_SECTOR_BYTES"], m["FLASH_WORD_BYTES"]
    slot0 = m["MAP_SLOT0_BYTES"] // sector
    trailer = 3 * slot0 * write + 4 * write + 16
    trailer = -(-trailer // sector) * sector
    return min(m["MAP_SLOT0_BYTES"] - trailer - sector, m["MAP_SLOT1_BYTES"] - trailer)


def main():
    m = defines(re.sub(r"_Static_assert.*", "", read("app/flash_map.h")).replace("#define FLASH_MAP_H", ""))
    origin, length = flash_region(read("STM32H743xI.ld"))
    err = []
    mk, boot = read("Makefile"), read("boot/Makefile")
    start = int(re.search(r"_flash_start=(0x[0-9A-Fa-f]+)", mk).group(1), 16)
    if start != m["MAP_SLOT0_ADDR"] + m["MAP_IMAGE_HEADER"] or f"VECT_TAB_OFFSET={start - m['MAP_BANK1_ADDR']:#x}" not in mk:
        err.append(f"the image for the bootloader starts at {start:#x} with another vector table, or not after the header of slot 0")
    if f"_flash_start={m['MAP_BOOT_ADDR']:#010x}" not in boot or f"_flash_size={m['MAP_BOOT_BYTES'] // 1024}K" not in boot:
        err.append("the bootloader is not linked in its sector")
    if origin != m["MAP_BANK1_ADDR"]:
        err.append(f"the image starts at {origin:#x}, not at {m['MAP_BANK1_ADDR']:#x}")
    if swap_move_max(m) != m["MAP_IMAGE_MAX"]:
        err.append(f"MCUboot allows an image of {swap_move_max(m):#x}, the map says {m['MAP_IMAGE_MAX']:#x}")
    if m["MAP_IMAGE_HEADER"] + length + m["MAP_IMAGE_TLV"] > m["MAP_IMAGE_MAX"]:
        err.append(f"FLASH of the linker script {length:#x} plus header and signature is more than {m['MAP_IMAGE_MAX']:#x}")
    if m["MAP_SLOT0_ADDR"] + m["MAP_IMAGE_MAX"] > m["MAP_BANK2_ADDR"]:
        err.append("an image in slot 0 reaches bank 2")
    for e in err:
        print("FAIL", e)
    if not err:
        print(f"flash map: bootloader {m['MAP_BOOT_BYTES'] // 1024} KB, slot 0 {m['MAP_SLOT0_BYTES'] // 1024} KB, slot 1 "
              f"{m['MAP_SLOT1_BYTES'] // 1024} KB, configuration {m['MAP_CFG_BYTES'] // 1024} KB; image up to "
              f"{length // 1024} KB")
    return 1 if err else 0


if __name__ == "__main__":
    sys.exit(main())
