#!/usr/bin/env python3
"""Signs an image of the STM32H743 for its bootloader: the layout of the slots and the name of the board (ADR 0021).

  sign.py --key key.pem --board fc_a --version 0.47.0 in.bin out.signed.bin

A key with a password: imgtool asks for it, or it takes the one in RELEASE_KEY_PASSWORD (release.yml)."""
import argparse
import os
import subprocess

LAYOUT = ["--header-size", "0x400", "--pad-header", "--align", "32", "--max-align", "32", "--slot-size", "0xC0000", "--max-sectors", "8"]


def sign(key, board, version, source, target):
    password = os.environ.get("RELEASE_KEY_PASSWORD")
    # without a terminal of its own imgtool reads the password from its input: it is never in the command line nor in a file
    how = {"input": password + "\n", "text": True, "start_new_session": True} if password else {}
    subprocess.run(["imgtool", "sign", "-k", key, *LAYOUT, "--vid", "acwing", "--cid", "h7-" + board, "--version", version, source, target],
                   check=True, **how)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    for name in ("key", "board", "version"):
        ap.add_argument("--" + name, required=True)
    ap.add_argument("source")
    ap.add_argument("target")
    a = ap.parse_args()
    sign(a.key, a.board, a.version, a.source, a.target)
