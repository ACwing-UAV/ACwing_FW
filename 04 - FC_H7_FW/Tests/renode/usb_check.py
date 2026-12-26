#!/usr/bin/env python3
"""Reads what the simulated PC and the console wrote during usb.resc:  python3 usb_check.py <work folder>"""
import os, re, struct, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "02 - Tools", "01 - Python"))
from acwing_tools.telemetry import crc16ccitt  # noqa: E402

STATE, INIT, STATUS, ACK = 0x01, 0x02, 0x03, 0x0E
LINE = "00c20100000008"                                            # 115200 8N1


def frames(b):
    """(type, payload) of every frame, and the bytes that belong to none"""
    out, lost, i = [], 0, 0
    while i + 6 <= len(b):
        n = b[i + 3] + 6
        if b[i:i + 2] == b"\xa5\x5a" and i + n > len(b):
            break                                                  # the last one, cut by the end of the run
        if b[i:i + 2] == b"\xa5\x5a" and crc16ccitt(b[i + 2:i + n - 2]) == struct.unpack("<H", b[i + n - 2:i + n])[0]:
            out.append((b[i + 2], b[i + 4:i + n - 2]))
            i += n
        else:
            lost += 1
            i += 1
    return out, lost


def main(work):
    fails = []

    def check(ok, what):
        print("ok  " if ok else "FAIL", what)
        if not ok:
            fails.append(what)

    with open(os.path.join(work, "control.txt"), encoding="utf-8") as f:
        ctl = [x.split(" ", 1) for x in f.read().splitlines()]
    got = dict(ctl)
    text = {k: bytes.fromhex(got.get(k, ""))[2:].decode("utf-16le") for k in ("string1", "string2", "string3")}
    check(got.get("device", "")[16:24] == "83044057", "device descriptor")
    c = bytes.fromhex(got.get("config", ""))
    check(len(c) == 67 and struct.unpack("<H", c[2:4])[0] == 67, f"configuration descriptor, {len(c)} bytes in two packets")
    check(text["string1"] == "ACwing" and text["string2"] == "ACwing FC" and len(text["string3"]) == 12, f"strings {text}")
    lines = [v for k, v in ctl if k == "line"]
    check(len(lines) == 200 and set(lines) == {LINE}, f"line coding read {len(lines)} times while the data flow")

    with open(os.path.join(work, "data.bin"), "rb") as f:
        fr, lost = frames(f.read())
    seq = [struct.unpack("<H", p[:2])[0] for t, p in fr if t == STATE]
    steps = [(b - a) & 0xFFFF for a, b in zip(seq, seq[1:])]
    check({STATE, INIT, STATUS} <= {t for t, _ in fr} and lost == 0, f"{len(fr)} frames, {lost} bytes outside a frame")
    check(len(seq) > 400 and sum(s != 1 for s in steps) <= 2, f"{len(seq)} STATE frames, without gaps but the two with the port closed")
    acks = {(p[0], p[1]): tuple(p[2:4]) for t, p in fr if t == ACK}
    check(acks.get((0x12, 1)) == (1, 18), "ARM refused: NOT_OVER_USB")
    check(acks.get((0x43, 2)) == (0, 0), "SET_TIME in two packets")
    check(acks.get((0x20, 3)) == (0, 0), "PARAM_GET")

    with open(os.path.join(work, "console.txt"), encoding="utf-8", errors="replace") as f:
        said = [m.group(1) for m in re.finditer(r"^usb (.*?) lost_tlm=0 bad=0\r?$", f.read(), re.M)]
    seen = [s for i, s in enumerate(said) if s != "off" and (i == 0 or s != said[i - 1])]
    check(seen == ["no PC", "connected", "port open", "connected", "port open", "no PC", "port open"], f"console: {' > '.join(seen)}")
    print(f"{len(fails)} failed")
    return bool(fails)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
