#!/usr/bin/env python3
"""The 2 MB of flash of a NUCLEO for boot.resc: bootloader, image in slot 0, the same image with version 9.9.9 in slot 1 with the
request of an update.  python3 boot_flash.py <flash.bin>   (after "make boot" and "make MCUBOOT=1", both with BOARD=nucleo_h743)"""
import os
import subprocess
import sys

TOP = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
KEY = os.path.join(TOP, "..", "00 - FC_FW", "Boot", "keys", "dev-ecdsa-p256.pem")
APP = os.path.join(TOP, "build", "nucleo_h743_boot", "ACwing_FC_H7")


def read(path):
    with open(path, "rb") as f:
        return f.read()


def main(out):
    subprocess.run(["imgtool", "sign", "-k", KEY, "--header-size", "0x400", "--pad-header", "--align", "32", "--max-align", "32",
                    "--slot-size", "0xC0000", "--max-sectors", "8", "--vid", "acwing", "--cid", "h7-nucleo_h743", "--version", "9.9.9",
                    "--pad", APP + ".bin", out], check=True, stdout=subprocess.DEVNULL)
    new = read(out)
    flash = bytearray(b"\xff" * 0x200000)
    for at, data in ((0, read(os.path.join(TOP, "boot", "build", "nucleo_h743", "ACwing_boot_H7.bin"))),
                     (0x20000, read(APP + ".signed.bin")), (0x100000, new)):
        flash[at:at + len(data)] = data
    with open(out, "wb") as f:
        f.write(flash)


if __name__ == "__main__":
    main(sys.argv[1])
