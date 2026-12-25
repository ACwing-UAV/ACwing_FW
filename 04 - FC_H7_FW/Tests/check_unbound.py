#!/usr/bin/env python3
"""Functions that the shared App/ code needs and that nobody provides on the STM32H743 yet.

They are the board bindings (bsp/) still to be written, listed in unbound.txt. The build fails when the list is wrong in
either direction, so a new dependency of App/ on the board is seen in the pull request that adds it.
"""
import argparse, subprocess, sys


def nm(tool, *args):
    out = subprocess.run([tool, *args], capture_output=True, text=True, check=True).stdout
    return {l.split()[-1] for l in out.splitlines() if l.strip() and not l.rstrip().endswith(":")}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prefix", default="arm-none-eabi-")
    ap.add_argument("--app", required=True)
    ap.add_argument("--defs", nargs="+", required=True, help="objects and libraries that provide functions")
    ap.add_argument("--expected", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    cpu = ["-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard"]
    libs = [subprocess.run([a.prefix + "gcc", *cpu, "-print-file-name=" + n], capture_output=True, text=True, check=True).stdout.strip()
            for n in ("libc_nano.a", "libm.a", "libgcc.a")]
    missing = nm(a.prefix + "nm", "-u", a.app) - nm(a.prefix + "nm", "--defined-only", "-g", *a.defs, *libs)
    with open(a.expected, encoding="utf-8") as f:
        expected = {l.split("#")[0].strip() for l in f} - {""}
    for s in sorted(missing - expected):
        print(f"FAIL App/ needs {s}: nobody provides it on the STM32H743. Bind it, or add it to {a.expected}")
    for s in sorted(expected - missing):
        print(f"FAIL {s} is in {a.expected} but it is bound, or not used any more: remove it")
    if missing != expected:
        return 1
    size = subprocess.run([a.prefix + "size", a.app], capture_output=True, text=True, check=True).stdout.splitlines()[1].split()
    text, data, bss = (int(x) for x in size[:3])
    print(f"shared App/ code, all of it: FLASH {(text + data) / 1024:.1f} KB, RAM {(data + bss) / 1024:.1f} KB (static); "
          f"{len(missing)} functions wait for a binding")
    with open(a.out, "w", encoding="utf-8") as f:
        f.write("\n".join(sorted(missing)) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
