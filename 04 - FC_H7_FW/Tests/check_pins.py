#!/usr/bin/env python3
"""Checks the pin table of the flight board (board/fc_a/board_pins.h):

  - every signal of the hardware pin map (ACwing_FC_pinmap.md, copy from the hardware repository) is in the table with
    the same port and function, and nothing else is;
  - the copy has not been edited here (SHA-256 below);
  - every alternate function is the one of ST's pin data (pin_af.csv), and so are the ADC channels of the NUCLEO;
  - the ADC channels of the driver (BOARD_CH_*) are the ones of the table;
  - the three revision pins (bsp/board_rev.h) are not connected on this revision;
  - no pin is used twice; the motor outputs are low, the sensor chip selects high, the bridge boot pin low in the safe
    state. On the NUCLEO every motor pin is an input with a pull-down until the timers start, and none is PA1 or PA7, which
    the Ethernet PHY drives.
"""
import csv, hashlib, os, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
BOARD = os.path.join(HERE, "..", "board")
CSV_SHA256 = "02289c574ab64d1e31d8a909ec164b52e8835662ae2efafc1021b2ac3cd62dd6"    # with LF; commit in README.md
NO_PERIPHERAL = {"UART6_TX": "USART6_TX", "UART6_RX": "USART6_RX"}     # the map names them only in the column "use"
LINE = re.compile(r"^\s*X\((\w+),\s*([A-H]),\s*(\d+),\s*([\w-]+),\s*(\w+),\s*(\w+)\)")


def table(board):
    with open(os.path.join(BOARD, board, "board_pins.h"), encoding="utf-8") as f:
        text = f.read()
    rows = [m.groups() for m in map(LINE.match, text.splitlines()) if m]
    if len(rows) != len(re.findall(r"^\s*X\(", text, re.M)):
        sys.exit(f"{board}: a line of the table cannot be read")
    return {net: (f"P{port}{pin}", fn, af, safe) for net, port, pin, fn, af, safe in rows}, len(rows)


def check_board(name, t, n, err):
    if len(t) != n:
        err.append(f"{name}: a net is listed twice")
    pins = [v[0] for v in t.values()]
    for p in sorted({p for p in pins if pins.count(p) > 1}):
        err.append(f"{name}: {p} is used twice")


def check_map(t, err):
    path = os.path.join(BOARD, "fc_a", "ACwing_FC_pinmap.md")
    with open(path, "rb") as f:
        data = f.read().replace(b"\r\n", b"\n")          # the original has CRLF, git stores LF
    if hashlib.sha256(data).hexdigest() != CSV_SHA256:
        err.append("ACwing_FC_pinmap.md changed: take a new copy from the hardware repository, then update the commit "
                   "in README.md and the SHA-256 here")
    # first table: | pin | port | net | peripheral | use |; supplies, reset and BOOT0 have no port
    rows = [[c.strip() for c in s.strip("|").split("|")] for s in data.decode().split("\n## ")[1].splitlines() if s.startswith("|")][2:]
    want = {r[2]: (r[1].removesuffix("_C"), r[3] or NO_PERIPHERAL.get(r[2], "GPIO")) for r in rows if re.fullmatch(r"P[A-H]\d+(_C)?", r[1])}
    for net in sorted(want.keys() - t.keys()):
        err.append(f"{net} ({want[net][0]}) is in the pin map and not in board_pins.h")
    for net in sorted(t.keys() - want.keys()):
        err.append(f"{net} is in board_pins.h and not in the pin map")
    for net in sorted(want.keys() & t.keys()):
        if want[net] != t[net][:2]:
            err.append(f"{net}: pin map {want[net]}, board_pins.h {t[net][:2]}")
    return len(want)


def check_rev(t, err):
    """The revision pins must be free in the pin map: a net on one of them would change the letter of the board."""
    with open(os.path.join(BOARD, "fc_a", "board_pins.h"), encoding="utf-8") as f:
        m = re.search(r"^#define BOARD_REV_PORT\s+GPIO([A-H]).*\n#define BOARD_REV_PIN\s+(\d+)u", f.read(), re.M)
    if not m:
        sys.exit("fc_a: BOARD_REV_PORT and BOARD_REV_PIN not found")
    with open(os.path.join(BOARD, "fc_a", "ACwing_FC_pinmap.md"), encoding="utf-8") as f:
        free = re.search(r"^\*\*Not connected.*$", f.read(), re.M)[0]
    for p in (f"P{m[1]}{int(m[2]) + i}" for i in range(3)):
        if not re.search(rf"\b{p} \(", free) or p in [v[0] for v in t.values()]:
            err.append(f"fc_a: {p} is a revision pin and must be open on rev A")


def check_af(name, t, err):
    with open(os.path.join(BOARD, "fc_a", "pin_af.csv"), encoding="utf-8") as f:
        af = {(r["port"], r["function"]): r["af"] for r in csv.DictReader(f)}
    analog = re.compile(r"^(GPIO|ADC\d_INP\d+|RCC_OSC_(IN|OUT))$")
    n = 0
    for net, (pin, fn, a, _) in t.items():
        want = "NO_AF" if analog.match(fn) else af.get((pin, fn), "not in pin_af.csv")
        n += want != "NO_AF"
        if a != want:
            err.append(f"{name}: {net} {pin} {fn}: alternate function {a}, ST says {want}")
    return n


def check_adc(name, t, err):
    with open(os.path.join(BOARD, name, "board_pins.h"), encoding="utf-8") as f:
        ch = dict(re.findall(r"^#define BOARD_CH_(\w+)\s+(\d+)u", f.read(), re.M))
    for c, net in (("VBAT", "VBAT_SNS"), ("CUR_A", "CUR_A"), ("CUR_B", "CUR_B")):
        if t.get(net, (0, ""))[1] != f"ADC1_INP{ch.get(c)}":
            err.append(f"{name}: BOARD_CH_{c} is {ch.get(c)}, the table says {t.get(net)}")
    with open(os.path.join(BOARD, "fc_a", "pin_af.csv"), encoding="utf-8") as f:
        af = {(r["port"], r["function"]) for r in csv.DictReader(f)}
    for net, v in t.items():
        if name != "fc_a" and v[1].startswith("ADC") and v[:2] not in af:
            err.append(f"{name}: {net} {v[0]} {v[1]}: not in pin_af.csv")


def check_safe(fc, nucleo, err):
    want = {f"M{i}_MCU": "LOW" for i in range(1, 9)} | {"IMU1_CS": "HIGH", "IMU2_CS": "HIGH", "WB_BOOT0": "LOW", "WB_NRST": "OPEN"}
    for net, s in want.items():
        if fc.get(net, (0, 0, 0, "missing"))[3] != s:
            err.append(f"fc_a: {net} must be {s} in the safe state")
    if nucleo.get("WB_NRST", (0, 0, 0, "missing"))[3] != "OPEN":
        err.append("nucleo_h743: WB_NRST must be OPEN: the other board drives its reset too")
    if nucleo.get("WB_BOOT0", (0, 0, 0, "missing"))[3] != "LOW":
        err.append("nucleo_h743: WB_BOOT0 must be LOW: the bridge would stay in its bootloader")
    for i in range(1, 9):
        if nucleo.get(f"M{i}_MCU", (0, 0, 0, "missing"))[3] != "PULLDOWN":
            err.append(f"nucleo_h743: M{i}_MCU must be PULLDOWN")
    for net, v in nucleo.items():
        if v[0] in ("PA1", "PA7") and v[1] != "GPIO":
            err.append(f"nucleo_h743: {net} on {v[0]}, which the Ethernet PHY drives")


def main():
    err = []
    fc, n_fc = table("fc_a")
    nu, n_nu = table("nucleo_h743")
    check_board("fc_a", fc, n_fc, err)
    check_board("nucleo_h743", nu, n_nu, err)
    nets = check_map(fc, err)
    check_rev(fc, err)
    n_af = check_af("fc_a", fc, err) + check_af("nucleo_h743", nu, err)
    check_adc("fc_a", fc, err)
    check_adc("nucleo_h743", nu, err)
    check_safe(fc, nu, err)
    for e in err:
        print("FAIL", e)
    print(f"pins: {nets} signals of the hardware pin map, {n_af} alternate functions, {len(err)} errors")
    return 1 if err else 0


if __name__ == "__main__":
    sys.exit(main())
