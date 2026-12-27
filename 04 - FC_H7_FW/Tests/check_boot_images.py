#!/usr/bin/env python3
"""The files that go on the board with the bootloader, after "make boot" and "make MCUBOOT=1" for both boards:

  - the vector table of the application is right after the header, and stack and entry point are inside RAM and slot 0;
  - signature right, name of the board right: the bootloader of the other board has another one;
  - the bootloader starts at 0x08000000 and holds the number of its board.
"""
import os
import struct
import subprocess
import sys

TOP = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
KEY = os.path.join(TOP, "..", "00 - FC_FW", "Boot", "keys", "dev-ecdsa-p256.pem")
BOARDS = ("fc_b", "nucleo_h743")
SLOT0, HEADER, SLOT0_END = 0x08020000, 0x400, 0x08100000
TLV_CID = 0x75


def read(*path):
    with open(os.path.join(TOP, *path), "rb") as f:
        return f.read()


def cid(board):
    out = subprocess.run([sys.executable, os.path.join(TOP, "boot", "board_id.py"), board], capture_output=True, text=True, check=True)
    return bytes(int(x, 16) for x in out.stdout.split(","))


def image(board):
    path = os.path.join(TOP, "build", board + "_boot", "ACwing_FC_H7.signed.bin")
    d = read(path)
    magic, _, hdr, prot, size = struct.unpack("<IIHHI", d[:16])
    sp, pc = struct.unpack("<II", d[HEADER:HEADER + 8])
    signed = subprocess.run(["imgtool", "verify", "-k", KEY, path], capture_output=True).returncode == 0
    ids, at = [], hdr + size + 4                                     # the protected TLVs: the signature covers them
    while at < hdr + size + prot:
        t, n = struct.unpack("<HH", d[at:at + 4])
        ids += [d[at + 4:at + 4 + n]] if t == TLV_CID else []
        at += 4 + n
    return {"header": magic == 0x96F3B83D and hdr == HEADER, "stack in DTCM": 0x20000000 < sp <= 0x20020000,
            "entry point in slot 0": SLOT0 + HEADER < pc < SLOT0_END and pc & 1 == 1, "signature": signed, "board": ids == [cid(board)]}


def bootloader(board):
    d = read("boot", "build", board, "ACwing_boot_H7.bin")
    sp, pc = struct.unpack("<II", d[:8])
    other = [b for b in BOARDS if b != board]
    return {"bootloader: vectors": 0x20000000 < sp <= 0x20020000 and 0x08000000 < pc < SLOT0,
            "bootloader: board": cid(board) in d and not any(cid(b) in d for b in other)}


def main():
    bad = 0
    for b in BOARDS:
        for what, ok in {**image(b), **bootloader(b)}.items():
            if not ok:
                bad += 1
                print(f"FAIL {b}: {what}")
    print(f"bootloader and signed images of {len(BOARDS)} boards: {bad} failed")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
