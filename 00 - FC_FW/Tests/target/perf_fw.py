#!/usr/bin/env python3
"""Instructions of the flight loop on an emulated Cortex-M4F (QEMU), and a budget for them.

The flight of Tests/host/test_flight_loop.c (43 s: calibration, take-off, position hold, landing, IMU lost) runs with the
firmware modules compiled for the target at a given optimization level. Two blocks are counted:
  est_process   attitude and height filters, control loops, motor outputs: once per FIFO read (about 480 times a second)
  fc_service    flight core and outer loop: at most 250 times a second
QEMU counts instructions, not cycles: wait states, cache and FPU latency are not in the numbers. They compare two builds
and catch a regression; the CPU load is measured on the board (SYSTEM.cpu, STATUS proc_cyc_max).

  python3 perf_fw.py                    -O2, as the Release configuration, checked against the budget (CI)
  python3 perf_fw.py --opt=-Os --no-budget
"""
import argparse, os, re, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
HOST = os.path.join(ROOT, "Tests", "host")
CPU = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
# mean instructions per second of flight, all calls of the block; about 10 % above the present value
BUDGET = {"est_process": 3.0, "fc_service": 0.65}


def lists():
    out = subprocess.run(["make", "-s", "flight_loop_lists"], cwd=HOST, capture_output=True, text=True, check=True).stdout
    return {l.split()[0]: l.split()[1:] for l in out.splitlines() if l.strip()}


def build(opt, tmp, extra, prof):
    """the sources of the flight loop test at `opt`; the simulation (test file, stubs) always at -O2"""
    l = lists()
    app = os.path.join(ROOT, "App")
    inc = [f"-I{os.path.join(HOST, i)}" for i in l["INC"]]
    base = ["arm-none-eabi-gcc"] + CPU + ["-std=gnu11", "-g", "-ffunction-sections", "-fdata-sections", "-DMOTORS_ENABLE=1", "-DAPP_BLE_STATE_DECIM_DEFAULT=4", "-DFLOOP_PERF", "-w"] + (["-DFLOOP_PROFILE"] if prof else []) + inc

    def one(src):
        full = os.path.normpath(os.path.join(HOST, src))
        sim = not full.startswith(app)
        obj = os.path.join(tmp, os.path.basename(src) + ".o")
        flags = ["-O2", "-DHOST_TEST"] if sim else [opt] + extra + ([] if src.endswith("app_main.c") else ["-DHOST_TEST"])
        subprocess.run(base + flags + ["-c", full, "-o", obj], check=True)
        return obj
    srcs = l["SRC"] + ["../../App/app/app_main.c", "../target/perf/start.c"]
    with ThreadPoolExecutor(os.cpu_count() or 2) as ex:
        objs = list(ex.map(one, srcs))
    elf = os.path.join(tmp, "perf.elf")
    subprocess.run(["arm-none-eabi-gcc"] + CPU + ["--specs=rdimon.specs", "-T", os.path.join(HERE, "perf", "mps2.ld"),
                   "-Wl,--gc-sections", "-Wl,--no-warn-rwx-segments"] + [f"-Wl,--wrap={w}" for w in l["WRAP"]] + objs + ["-lm", "-o", elf], check=True)
    return elf


def run(elf):
    r = subprocess.run(["qemu-system-arm", "-M", "mps2-an386", "-nographic", "-monitor", "none", "-serial", "none",
                        "-icount", "shift=6", "-semihosting-config", "enable=on,target=native", "-kernel", elf],
                       capture_output=True, text=True, timeout=900, cwd=HOST, stdin=subprocess.DEVNULL)
    txt = r.stdout + r.stderr
    m = re.search(r"PERF seconds (\d+) failed (\d+)", txt)
    if r.returncode or not m or m.group(2) != "0":
        sys.exit(f"the flight failed in the emulator (exit {r.returncode}):\n{txt[-3000:]}")
    sec = int(m.group(1))
    return txt, sec, {n: (int(c), int(a), int(x)) for n, c, a, x in
                 re.findall(r"PERF (\w+) calls (\d+) mean (\d+) max (\d+)", txt)}


def profile(elf, txt, top):
    """samples of each firmware function (the simulation and the C library functions it uses alone are left out)"""
    syms = []
    for l in subprocess.run(["arm-none-eabi-nm", "-n", "-S", elf], capture_output=True, text=True, check=True).stdout.splitlines():
        f = l.split()
        if len(f) == 4 and f[2] in "tTwW":
            syms.append((int(f[0], 16), int(f[1], 16), f[3]))
    count = {}
    for a, n in re.findall(r"BIN (\w+) (\d+)", txt):
        a = int(a, 16)
        name = next((s[2] for s in syms if s[0] <= a + 8 < s[0] + s[1]), "?")
        count[name] = count.get(name, 0) + int(n)
    for name, n in sorted(count.items(), key=lambda x: -x[1])[:top]:
        print(f"  {name:32s} {n * 1250 / 1e6:8.2f} M instructions")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--opt", default="-O2")
    ap.add_argument("--cflag", action="append", default=[], help="another compiler option for the firmware sources")
    ap.add_argument("--no-budget", action="store_true")
    ap.add_argument("--profile", type=int, default=0, metavar="N", help="the N functions with the most instructions")
    a = ap.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        elf = build(a.opt, tmp, a.cflag, bool(a.profile))
        txt, sec, res = run(elf)
        if a.profile:
            profile(elf, txt, a.profile)
            return
    over = []
    for name, (calls, mean, peak) in res.items():
        per_s = calls * mean / sec
        print(f"{a.opt} {' '.join(a.cflag)} {name:12s} {calls / sec:6.1f} calls/s  mean {mean:6d}  max {peak:6d} instructions  {per_s / 1e6:6.2f} M/s")
        if not a.no_budget and per_s > BUDGET[name] * 1e6:
            over.append(f"{name}: {per_s / 1e6:.2f} M/s > {BUDGET[name]} M/s")
    if over:
        sys.exit("instruction budget exceeded: " + ", ".join(over))


if __name__ == "__main__":
    main()
