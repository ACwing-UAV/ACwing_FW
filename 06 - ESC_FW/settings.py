#!/usr/bin/env python3
"""Settings of AM32 for the ACwing ESC: the page at 0x08007C00 of each controller.

  settings.py image --kv KV --poles N [--reversed] BOOT.bin FIRMWARE.bin OUT.bin    whole flash, 32 KB
  settings.py check --kv KV --poles N READ.bin [IMAGE.bin]                          what was read back, against the wanted values
  settings.py layout eeprom.h version.h                                             the places below, against the AM32 source

Why each value: 03 - Docs/firmware/dshot.md, "AM32 settings". An erased page (all 0xFF) is not harmless: AM32 would read 3D mode
and telemetry at intervals as on. The bootloader does not start the firmware then, but only looks at the first byte.
"""
import argparse, re, sys

BASE, APP, PAGE, END = 0x08000000, 0x1000, 0x7C00, 0x8000
USED = 192                      # bytes that AM32 reads
VERSION = (2, 22)
EEPROM_VERSION, BOOT_VERSION = 4, 20

# place, name in eeprom.h, value. The ones that matter to us have a reason; the others are the defaults of AM32 2.19
FIXED = [
    (0, "reserved_0", 1), (1, "eeprom_version", EEPROM_VERSION), (2, "reserved_1", BOOT_VERSION), (3, "major", VERSION[0]), (4, "minor", VERSION[1]),
    (5, "max_ramp", 160), (6, "minimum_duty_cycle", 4), (7, "disable_stick_calibration", 0), (8, "absolute_voltage_cutoff", 10),
    (9, "current_P", 100), (10, "current_I", 0), (11, "current_D", 50), (12, "active_brake_power", 0),
    (13, "brake_on_zero_throttle", 0), (14, "demag_comp", 0), (15, "reserved_eeprom_3", 0), (16, "reserved_eeprom_3+1", 0),
    (18, "bi_direction", 0),                # 3D mode off
    (19, "use_sine_start", 0), (20, "comp_pwm", 1), (21, "variable_pwm", 1),
    (22, "stuck_rotor_protection", 1),      # the ESC has no short-circuit protection of its own
    (23, "advance_level", 26),              # 10 + 16: 15 degrees
    (24, "pwm_frequency", 24),              # kHz: losses, gate voltage at 3S
    (25, "startup_power", 100), (28, "brake_on_stop", 0), (29, "stall_protection", 0), (30, "beep_volume", 5),
    (31, "telemetry_on_interval", 0),       # four outputs on one wire: only when asked
    (32, "low_threshold", 128), (33, "high_threshold", 128), (34, "neutral", 128), (35, "dead_band", 50),
    (36, "low_voltage_cut_off", 0),         # it would stop the motors in flight
    (37, "low_cell_volt_cutoff", 50), (38, "rc_car_reverse", 0), (39, "use_hall_sensors", 0),
    (40, "sine_mode_changeover_thottle_level", 15), (41, "drag_brake_strength", 10),
    (42, "driving_brake_strength", 10),     # 10 = the dead time stays the one of the target
    (43, "temperature", 141),               # over 140 = off: the flight controller warns at 80 degC
    (44, "current", 102),                   # over 100 = off: each controller measures the current of all four motors
    (45, "sine_mode_power", 6),
    (46, "input_type", 1),                  # DShot, not found out at every start
    (47, "auto_advance", 0),
]


def wanted(kv, poles, rev):
    if not 20 <= kv <= 10220:
        sys.exit("--kv: 20 to 10220")
    if not 2 <= poles <= 40 or poles % 2:
        sys.exit("--poles: even, 2 to 40")
    return sorted(FIXED + [(17, "dir_reversed", rev), (26, "motor_kv", round((kv - 20) / 40)), (27, "motor_poles", poles)])


def page(kv, poles, rev):
    b = bytearray(b"\xff" * (END - PAGE))   # the rest erased: factory tune, no CAN
    for at, _, v in wanted(kv, poles, rev):
        b[at] = v
    return bytes(b)


def image(a):
    boot, app = (open(p, "rb").read() for p in (a.boot, a.app))
    if len(boot) > APP or len(app) > PAGE - APP:
        sys.exit("bootloader or firmware too large")
    if b"ACWING_ESC_F421\0" not in app[-32:]:
        sys.exit("the firmware is not the ACwing target")
    out = boot.ljust(APP, b"\xff") + app.ljust(PAGE - APP, b"\xff") + page(a.kv, a.poles, int(a.reversed))
    with open(a.out, "wb") as f:
        f.write(out)
    print(f"{a.out}: {len(out)} bytes, {'reversed' if a.reversed else 'normal'}, KV {a.kv}, {a.poles} poles")


def check(a):
    """The whole flash (32 KB or more) or the page alone. The direction may be either: it is shown."""
    d = open(a.read, "rb").read()
    p = d[PAGE:END] if len(d) >= END else d
    if len(p) < USED:
        sys.exit(f"{a.read}: {len(d)} bytes, wanted the whole flash from 0x{BASE:08x} or the page at 0x{BASE + PAGE:08x}")
    rev = p[17]
    bad = [f"{name} is {p[at]}, wanted {v}" for at, name, v in wanted(a.kv, a.poles, rev) if p[at] != v]
    if rev > 1:
        bad.append(f"dir_reversed is {rev}, wanted 0 or 1")
    if a.image:
        if len(d) < END:
            sys.exit("to compare with the image, read the whole flash")
        want = open(a.image, "rb").read()
        n = sum(x != y for x, y in zip(d[:PAGE], want[:PAGE]))
        if n:
            bad.append(f"bootloader or firmware: {n} bytes differ from {a.image}")
    for b in bad:
        print("FAIL", b)
    print(f"{a.read}: {'NOT GOOD, do not fly' if bad else 'good'}, direction {'reversed' if rev == 1 else 'normal' if rev == 0 else '?'}")
    return 1 if bad else 0


def layout(a):
    """The places of the fields from the source: one byte each, in order, arrays aside."""
    text = open(a.eeprom, encoding="utf-8").read()
    body = re.sub(r"//.*", "", text[text.index("struct {") + 8:text.index("uint8_t buffer[")])
    at, found = 0, {}
    for name, n in re.findall(r"(?:uint8_t|char)\s+(\w+)(?:\[(\d+)\])?\s*;", body):
        for k in range(int(n or 1)):
            found[at + k] = name if k == 0 else f"{name}+{k}"
        at += int(n or 1)
    v = open(a.version, encoding="utf-8").read()
    num = {k: int(re.search(rf"{k}\s+(\d+)", v)[1]) for k in ("VERSION_MAJOR", "VERSION_MINOR", "EEPROM_VERSION")}
    bad = [f"{i}: {name} here, {found.get(i)} in AM32" for i, name, _ in wanted(2900, 14, 0) if found.get(i) != name]
    if at != USED:
        bad.append(f"{at} bytes of settings in AM32, {USED} here")
    if (num["VERSION_MAJOR"], num["VERSION_MINOR"], num["EEPROM_VERSION"]) != (*VERSION, EEPROM_VERSION):
        bad.append(f"version {num}")
    for b in bad:
        print("FAIL", b)
    print(f"settings: {len(FIXED) + 3} fields, {len(bad)} differences from the AM32 source")
    return 1 if bad else 0


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(required=True)
    i, c, y = s.add_parser("image"), s.add_parser("check"), s.add_parser("layout")
    for q in (i, c):
        q.add_argument("--kv", type=int, required=True)
        q.add_argument("--poles", type=int, required=True)
    i.add_argument("--reversed", action="store_true")
    for n in ("boot", "app", "out"):
        i.add_argument(n)
    c.add_argument("read")
    c.add_argument("image", nargs="?")
    y.add_argument("eeprom")
    y.add_argument("version")
    i.set_defaults(run=image); c.set_defaults(run=check); y.set_defaults(run=layout)
    a = p.parse_args()
    return a.run(a) or 0


if __name__ == "__main__":
    sys.exit(main())
