#!/usr/bin/env python3
"""The files of fw_update.resc:  python3 fw_update_files.py <work folder>   (after "make boot" and "make MCUBOOT=1", both with
BOARD=nucleo_h743). flash.bin = bootloader and firmware; frames.bin = the same firmware as version 9.9.9, in FW_DATA frames."""
import os
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOP = os.path.join(HERE, "..", "..")
sys.path.insert(0, os.path.join(TOP, "..", "02 - Tools", "01 - Python"))
from acwing_tools.fwupdate import APPLY, BEGIN, DATA, parse_image  # noqa: E402
from acwing_tools.telemetry import encode_frame  # noqa: E402

KEY = os.path.join(TOP, "..", "00 - FC_FW", "Boot", "keys", "dev-ecdsa-p256.pem")
APP = os.path.join(TOP, "build", "nucleo_h743_boot", "ACwing_FC_H7")


def read(path):
    with open(path, "rb") as f:
        return f.read()


def write(path, data):
    with open(path, "wb") as f:
        f.write(data)


def script(work, name, include, files, more=""):
    with open(os.path.join(work, name), "w", encoding="utf-8") as f:
        f.writelines(f"${key}=@{work}/{file}\n" for key, file in files.items())
        f.write(more + f"include @{HERE.replace(' ', chr(92) + ' ')}/{include}\n")


def main(work):
    work = os.path.abspath(work)
    new = os.path.join(work, "new.bin")
    subprocess.run(["imgtool", "sign", "-k", KEY, "--header-size", "0x400", "--pad-header", "--align", "32", "--max-align", "32",
                    "--slot-size", "0xC0000", "--max-sectors", "8", "--vid", "acwing", "--cid", "h7-nucleo_h743", "--version", "9.9.9",
                    APP + ".bin", new], check=True, stdout=subprocess.DEVNULL)
    image = parse_image(read(new))
    flash = bytearray(b"\xff" * 0x200000)
    for at, data in ((0, read(os.path.join(TOP, "boot", "build", "nucleo_h743", "ACwing_boot_H7.bin"))), (0x20000, read(APP + ".signed.bin"))):
        flash[at:at + len(data)] = data
    write(os.path.join(work, "flash.bin"), flash)
    write(os.path.join(work, "frames.bin"), b"".join(
        encode_frame(0x20, struct.pack("<BBI", DATA, 0, at) + image.data[at:at + 240]) for at in range(0, image.size, 240)))
    begin = encode_frame(0x20, struct.pack("<BBI", BEGIN, 1, image.size) + image.id)
    apply = encode_frame(0x20, bytes([APPLY, 2]))
    script(work, "run.resc", "fw_update.resc", {"flash": "flash.bin", "frames": "frames.bin", "out": "console.txt", "control": "control.txt",
                                                "data": "data.bin", "after": "after.bin"},
           f'$size={image.size}\n$begin="{begin.hex()}"\n$apply="{apply.hex()}"\n')
    script(work, "start.resc", "fw_update_start.resc", {"flash": "after.bin", "out": "console2.txt"})


if __name__ == "__main__":
    main(sys.argv[1])
