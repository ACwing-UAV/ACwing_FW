#!/usr/bin/env python3
"""Compiles the portable sources of App/ for the Cortex-M7 (the STM32H743 of the next flight board, ADR 0016).

Compile only, no link: there is no H7 project yet. It proves that the shared code has no hidden dependency on the
STM32WB55, its HAL or the Cortex-M4. Warnings in our own files are errors. Used by the CI (job `firmware-target`);
locally:  python3 "00 - FC_FW/Tests/target/build_m7.py"

Not portable, on purpose: the board support (bsp/), the ST libraries of the WB55 and the files in NOT_YET. A file
that becomes portable must leave the list (the script fails if one of them compiles).
"""
import os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))   # 00 - FC_FW
APP = os.path.join(ROOT, "App")
OUT = os.path.join(ROOT, "Tests", "target", "build", "m7")
SKIP_DIRS = ("bsp", "st_usb", "st_hal")          # prefixes of folder names
NOT_YET = {                                      # they include the HAL (main.h) or CMSIS-RTOS2 (cmsis_os2.h)
    "app/app_main.c", "app/app_task.c", "app/batt_task.c", "app/ext_sens.c", "app/log_task.c",
    "telemetry/tlm_uart.c",
}
FLAGS = ("-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -std=gnu11 -Og -Wall -DARM_MATH_CM7 -c").split()


def walk():
    dirs, files = [], []
    for d, sub, names in os.walk(APP):
        sub[:] = sorted(s for s in sub if not s.startswith(SKIP_DIRS))
        dirs.append(d)
        files += [os.path.join(d, n) for n in sorted(names) if n.endswith(".c")]
    return dirs, files


def main():
    dirs, files = walk()
    inc = [f"-I{d}" for d in dirs] + ["-I" + os.path.join(ROOT, "Drivers", "CMSIS", "Include")]
    os.makedirs(OUT, exist_ok=True)

    def compile_one(f):
        rel = os.path.relpath(f, APP).replace(os.sep, "/")
        werror = [] if rel.startswith("third_party/") else ["-Werror"]
        obj = os.path.join(OUT, rel.replace("/", "_")[:-2] + ".o")
        r = subprocess.run(["arm-none-eabi-gcc", *FLAGS, *werror, *inc, f, "-o", obj], capture_output=True, text=True)
        return rel, r.returncode == 0, r.stderr

    with ThreadPoolExecutor(os.cpu_count() or 2) as ex:
        results = list(ex.map(compile_one, files))
    failed = 0
    for rel, ok, err in results:
        if ok and rel in NOT_YET:
            failed += 1
            print(f"FAIL {rel} compiles now: take it out of NOT_YET")
        elif not ok and rel not in NOT_YET:
            failed += 1
            print(f"FAIL {rel}\n{err}")
    gone = NOT_YET - {r[0] for r in results}
    for rel in sorted(gone):
        failed += 1
        print(f"FAIL {rel} in NOT_YET does not exist")
    print(f"cortex-m7: {sum(ok for _, ok, _ in results)} files compiled, {len(NOT_YET)} not portable yet, {failed} errors")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
