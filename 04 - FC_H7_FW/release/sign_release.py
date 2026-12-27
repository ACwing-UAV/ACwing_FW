#!/usr/bin/env python3
"""Signs what "make release" has built:  sign_release.py --key key.pem [--build ../build/release] [--out ../build/signed]

It refuses files built with other keys than the release ones, the development key above all, and checks its own signature with the
public halves of the repository. The workflow release.yml runs it, or you on your computer: then it asks for the password."""
import argparse
import hashlib
import os
import subprocess
import sys
import tempfile

import key_table
from sign import sign


def stop(text):
    sys.exit("STOP: " + text)


def read(path):
    with open(path, "rb") as f:
        return f.read()


def keys_of_release(table):
    keys, dev = key_table.read(table), key_table.read(key_table.DEV_KEY)[0]
    if len(keys) not in (1, 2) or len(set(keys)) != len(keys):
        stop("the repository must have two different release keys, or the reserve one alone")
    if dev in keys:
        stop("the development key is among the release keys: anyone could sign")
    return keys, dev


def check_build(name, data, keys, dev):
    if dev in data:
        stop(f"{name} accepts the development key")
    if not all(k in data for k in keys):
        stop(f"{name} was not built with the release keys")


def signed_with(keys, image):
    for name, der in zip(("release", "reserve")[-len(keys):], keys):
        with tempfile.TemporaryDirectory() as d:
            pem = os.path.join(d, "public.pem")
            with open(pem, "w", encoding="ascii") as f:
                f.write(key_table.pem(der))
            if subprocess.run(["imgtool", "verify", "-k", pem, image], capture_output=True).returncode == 0:
                return name
    return None


def release(key, build, out, table=key_table.RELEASE_KEYS):
    keys, dev = keys_of_release(table)
    info = dict(line.split("=", 1) for line in read(os.path.join(build, "release.txt")).decode().split())
    boot, app = (read(os.path.join(build, n)) for n in ("ACwing_boot_H7.bin", "ACwing_FC_H7.bin"))
    check_build("the bootloader", boot, keys, dev)
    check_build("the firmware", app, keys, dev)
    os.makedirs(out, exist_ok=True)
    stem = f"{info['board']}-{info['version']}"
    image = os.path.join(out, f"ACwing-FC-{stem}.signed.bin")
    sign(key, info["board"], info["version"], os.path.join(build, "ACwing_FC_H7.bin"), image)
    who = signed_with(keys, image)
    if not who:
        os.remove(image)
        stop("the key that signed is not a release key")
    with open(os.path.join(out, f"ACwing-bootloader-{stem}.bin"), "wb") as f:
        f.write(boot)
    names = sorted(n for n in os.listdir(out) if n.endswith(".bin"))
    with open(os.path.join(out, "SHA256SUMS"), "w", encoding="ascii", newline="\n") as f:
        f.writelines(f"{hashlib.sha256(read(os.path.join(out, n))).hexdigest()}  {n}\n" for n in names)
    print(f"signed with the {who} key, motors {'ON' if info['motors'] == '1' else 'off'}: " + ", ".join(names))
    return who


if __name__ == "__main__":
    top = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--key", required=True)
    ap.add_argument("--build", default=os.path.join(top, "release"))
    ap.add_argument("--out", default=os.path.join(top, "signed"))
    a = ap.parse_args()
    release(a.key, a.build, a.out)
