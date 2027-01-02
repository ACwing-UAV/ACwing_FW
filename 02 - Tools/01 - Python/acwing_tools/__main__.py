"""Command-line interface: ``python -m acwing_tools <command> ...`` (or ``acwing-tools`` once installed).

Commands (MATLAB equivalent in brackets):

  viewer         live 3D attitude viewer + log, USB or BLE [acwingLiveViewer]
  scan           list the boards advertising over BLE      [blelist]
  capture        raw telemetry to .bin, no decoding       [tlmCapture]
  sniff          byte-level link diagnosis                [tlmSniffer]
  compare        embedded filter vs reference filters     [compareEmbeddedVsMatlab]
  calib-mag      magnetometer axis map + hard-iron        [calibMagAxes]
  fit-hard-iron  hard-iron sphere fit                     [fitHardIron]
  baro-temp      drift of the barometer with temperature
  mag-check      is the firmware mag calibration still valid?  [magCheck]
  info           summary of a capture (.bin) or log (.mat)
  log            flight logs over the FC USB port: list, get, erase, decode; split (microSD card)
                                                          [acwingLogDecode]
  raw            raw record of the two IMUs (ACWING.RAW of the microSD card): sample rate,
                 samples lost, vibration spectra beside the speeds of the motors
  cmd            protocol v2 commands from the PC (USB or BLE): send, listen,
                 test_suite (repeat, bad, rates, usb)
  fw             firmware update of the flight board (USB or BLE): info, flash
  phone          programs on this PC fly the drone through the app, with the permission of the pilot
"""
from __future__ import annotations

import argparse
import os
import struct
import sys
import time


def _cmd_viewer(a):
    from .viewer import live_viewer
    try:
        live_viewer(port=a.port, baud=a.baud, log_dir=a.log_dir, replay=a.replay,
                    replay_rate=None if a.rate <= 0 else a.rate,
                    ble=a.ble, ble_decim=a.decim)
    except (RuntimeError, ImportError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


def _cmd_phone(a):
    from .phone import serve
    return serve(a.address, a.programs, a.port)


def _cmd_scan(a):
    from .ble_io import is_board_name, scan
    try:
        devs = scan(a.timeout)
    except (ImportError, RuntimeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    if not devs:
        print("No BLE device found.")
        return 1
    print(f"{'name':24s} {'address':40s} RSSI")
    for name, addr, rssi in devs:
        mark = "  <-- ACwing board" if is_board_name(name) else ""
        print(f"{name or '-':24s} {addr:40s} {rssi:4d}{mark}")
    return 0 if any(is_board_name(n) for n, _, _ in devs) else 1


def _cmd_capture(a):
    from .capture import ble_capture, tlm_capture
    if a.ble is not None:
        try:
            ble_capture(a.ble, a.duration, a.decim, a.out_dir)
        except (RuntimeError, ImportError) as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            return 2
        return 0
    if not a.port:
        print("capture: give a serial port or --ble [NAME]", file=sys.stderr)
        return 2
    tlm_capture(a.port, a.duration, a.baud, a.out_dir)


def _cmd_sniff(a):
    from .capture import tlm_sniffer
    if a.file:
        with open(a.file, "rb") as fh:
            tlm_sniffer(a.file, a.baud, a.duration, data=fh.read())
    else:
        tlm_sniffer(a.port, a.baud, a.duration)


def _cmd_compare(a):
    from .compare import CompareError, compare_embedded
    try:
        out = compare_embedded(a.capture, do_plot=not a.no_plot)
    except CompareError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    return 0 if out.ok else 1


def _floats(text, n, name):
    v = [float(x) for x in text.replace(",", " ").split()]
    if len(v) != n:
        raise SystemExit(f"{name}: expected {n} numbers, got {len(v)}")
    return v


def _add_dip(s):
    s.add_argument("--dip", type=float, default=60.0,
                   help="angle of the Earth field below the horizon [deg], where the log was recorded "
                        "(default 60, Italy; negative in the southern hemisphere: --dip=-60)")


def _cmd_calib(a):
    from .magcalib import calib_mag_axes
    calib_mag_axes(a.log, a.gap,
                   map_fw=_floats(a.map, 9, "--map") if a.map else None,
                   hard_iron_fw=_floats(a.hard_iron, 3, "--hard-iron") if a.hard_iron else None, dip=a.dip)


def _cmd_magcheck(a):
    from .magcalib import mag_check
    out = mag_check(a.log, _floats(a.hard_iron, 3, "--hard-iron") if a.hard_iron else None, dip=a.dip)
    return 0 if out.verdict == "ok" else 1


def _cmd_fit(a):
    from .magcalib import fit_hard_iron
    fit_hard_iron(a.log, do_plot=not a.no_plot)


def _cmd_info(a):
    import numpy as np
    if a.file.lower().endswith(".mat"):
        from .logio import load_log
        L = load_log(a.file)
        n = L.seq.size
        dur = (L.t_us[-1] - L.t_us[0]) * 1e-6 if n > 1 else 0.0
        print(f"{a.file}: {n} STATE samples over {dur:.1f} s, {len(L.status)} STATUS, "
              f"INIT {'present' if L.init else 'missing'}, {L.resetAt.size} reboots")
        if n:
            print(f"  |mag| mean {np.mean(np.linalg.norm(L.mag, axis=0)):.1f} uT, "
                  f"|acc| mean {np.mean(np.linalg.norm(L.acc, axis=0)):.3f} g")
        return 0
    from .telemetry import decode_status, frame_counts, parse_telemetry, read_capture, status_diagnosis
    data = read_capture(a.file)
    frames, rest = parse_telemetry(data)
    c = frame_counts(frames)
    print(f"{a.file}: {len(data)} bytes, {len(frames)} valid frames, {len(rest)} trailing bytes")
    print("  " + "   ".join(f"{k} {v}" for k, v in c.items()))
    st = [fr for fr in frames if fr.type == 3]
    if st:
        print("  last STATUS: " + status_diagnosis(decode_status(st[-1].payload)))
        from .telemetry import timing_report
        print("\n".join(timing_report(frames)))
    return 0


def _cmd_baro_temp(a):
    from . import barotemp, flightlog
    with open(a.log, "rb") as fh:
        r = barotemp.fit(flightlog.decode_log(fh.read()))
    print("\n".join(barotemp.report(r)))
    return 0 if r.ok else 1


def _cmd_raw(a):
    from . import flightlog as fl
    from . import rawimu as ri
    log = None
    if a.log:
        with open(a.log, "rb") as fh:
            log = fl.decode_log(fh.read())
    try:
        recs = ri.read(a.file)
    except (OSError, ValueError, struct.error) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    if a.session is not None:
        recs = [r for r in recs if r.session == a.session]
    if not recs:
        print("No recording.")
        return 1
    stem = os.path.splitext(os.path.basename(a.file))[0]
    for r in recs if a.all or a.session is not None else recs[-1:]:
        motors = ri.motor_hz(log, r) if log else {}
        print("\n".join(ri.report(r, motors)))
        for f in ri.save_spectra(r, a.csv, stem) if a.csv else []:
            print(f"  -> {f}")
        if a.plot:
            os.makedirs(a.plot, exist_ok=True)
            f = os.path.join(a.plot, f"{stem}_{r.session}.png")
            ri.plot(r, motors, f)
            print(f"  -> {f}")
    return 0


def _cmd_log(a):
    from . import flightlog as fl
    if a.action == "decode":
        if not a.target:
            print("log decode: give a downloaded log .bin", file=sys.stderr)
            return 2
        for path in a.target:
            with open(path, "rb") as fh:
                data = fh.read()
            if len(fl.split_ring(data)) > 1:
                print(f"log decode: {path} holds several logs, first use: log split", file=sys.stderr)
                return 2
            L = fl.decode_log(data)
            print(f"{path}:")
            print("\n".join("  " + x for x in fl.summary(L)))
            stem = os.path.splitext(os.path.basename(path))[0]
            if a.csv:
                for f in fl.save_csv(L, a.csv, stem):
                    print(f"  -> {f}")
            if a.mat:
                out = os.path.join(a.mat, stem + ".mat") if os.path.isdir(a.mat) else a.mat
                fl.save_mat(L, out)
                print(f"  -> {out}")
        return 0
    if a.action == "split":
        if not a.target:
            print("log split: give the ACWING.LOG file of the microSD card", file=sys.stderr)
            return 2
        for path in a.target:
            files = fl.split_file(path, a.out_dir)
            print(f"{path}: {len(files)} log(s)")
            for f in files:
                print(f"  -> {f}")
        return 0
    if not a.port and a.ble is None:
        print(f"log {a.action}: give the FC USB port with --port (e.g. COM7 or /dev/ttyACM0), "
              "or --ble [NAME] for the last flight", file=sys.stderr)
        return 2
    if a.ble is not None and a.action == "erase":
        print("log erase: USB only (--port)", file=sys.stderr)
        return 2
    want_last = a.action == "get" and [x.lower() for x in a.target] == ["last"]
    ids = None
    if a.action == "get" and a.target and not want_last:
        try:
            ids = [int(x) for x in a.target]
        except ValueError:
            print("log get: give log ids (numbers, see 'log list'), 'last' for the newest, or nothing for all",
                  file=sys.stderr)
            return 2
    try:
        link = fl.FcLink.open_ble(a.ble) if a.ble is not None else fl.FcLink.open(a.port)
    except Exception as exc:                                    # pragma: no cover
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    try:
        link.set_time()                                         # LR_TIME in the next logs (firmware >= 0.6)
        if a.action == "list":
            logs = link.list_logs()
            if not logs:
                print("No logs on the drone.")
            for e in logs:
                fl_ = ("truncated " if e.truncated else "") + ("recording" if e.active else "")
                print(f"  log {e.id:5d}  {e.bytes / 1024:8.0f} kB  started {e.t0_ms / 1000:8.1f} s after power-on  {fl_}")
        elif a.action == "get":
            if want_last:
                logs = link.list_logs()
                if not logs:
                    print("No logs on the drone.")
                    return 0
                ids = [max(e.id for e in logs)]

            def prog(i, o, n):
                print(f"\r  log {i}: {100 * o // max(n, 1):3d} %", end="", flush=True)
            files = fl.download_all(link, a.out_dir, ids, prog)
            print()
            for f in files:
                print(f"  -> {f}")
        elif a.action == "erase":
            if not a.yes:
                print("log erase deletes every log on the drone: add --yes", file=sys.stderr)
                return 2
            link.erase()
            print("Erased.")
    except fl.LinkError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    finally:
        link.close()
    return 0


def _cmd_cmd(a):
    from . import cmdtest as ct
    if (a.port is None) == (a.ble is None):
        print("cmd: give the FC USB port (--port COM7) or --ble [NAME]", file=sys.stderr)
        return 2

    def opener():
        return ct.CmdLink.open(port=a.port, ble=a.ble, wait=a.wait)
    try:
        link = opener()
    except Exception as exc:                                    # pragma: no cover
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    try:
        link.frames(0.3)                                        # let the link settle (BLE: INIT, CAPS ...)
        if a.action == "send":
            if not a.what:
                print("cmd send NAME [ARGS] (or raw OP HEX...)", file=sys.stderr)
                return 2
            try:
                op, payload = ct.encode_args(a.what[0], a.what[1:])
            except ValueError as exc:
                print(f"ERROR: {exc}", file=sys.stderr)
                return 2
            r = link.send(op, payload, seq=a.seq, repeat=a.repeat)
            print(f"{link.kind.upper()} -> {ct.OP_NAMES.get(op, hex(op))} seq {r.seq} payload {payload.hex() or '-'}"
                  + (f" x{a.repeat}" if a.repeat > 1 else ""))
            for f in r.frames:
                line = ct.describe(f, listing=(op == ct.OP["param-list"]))
                if line and not line.startswith("CHECKS"):
                    print("  " + line)
            if op not in ct.NO_ACK and not r.acks:
                print("  no ACK")
            return 0 if (op in ct.NO_ACK or (r.acks and r.acks[0][0] == 0)) else 1
        if a.action == "listen":
            t_end = __import__("time").monotonic() + a.seconds
            while __import__("time").monotonic() < t_end:
                for f in link.frames(0.2):
                    line = ct.describe(f)
                    if line and (a.checks or not line.startswith("CHECKS")):
                        print(line, flush=True)
            return 0
        name = a.what[0] if a.what else ""
        if name not in ct.SUITES:
            print(f"cmd test_suite NAME: one of {', '.join(ct.SUITES)}", file=sys.stderr)
            return 2
        print(f"test_suite {name} over {link.kind.upper()}")
        steps = ct.suite_rates(link, opener) if name == "rates" else ct.SUITES[name](link)
        return 1 if ct.print_steps(steps) else 0
    finally:
        link.close()


def _cmd_fw(a):
    from . import cmdtest as ct, fwupdate as fw
    if (a.port is None) == (a.ble is None):
        print("fw: give the FC USB port (--port COM7) or --ble [NAME]", file=sys.stderr)
        return 2

    def opener():
        return ct.CmdLink.open(port=a.port, ble=a.ble, wait=2.0)

    def show(what, part):
        text = {"erase": "erasing", "send": "sending", "confirm": "the new firmware runs, waiting for its confirmation"}[what]
        print(f"\r{text}" + (f" {100 * part:3.0f} %" if what != "confirm" else "") + "   ", end="", flush=True)
    link = None
    try:
        image = None
        if a.action == "flash":
            if not a.file:
                print("fw flash FILE.signed.bin", file=sys.stderr)
                return 2
            with open(a.file, "rb") as fh:
                image = fw.parse_image(fh.read())
        link = opener()
        u = fw.Updater(link, show)
        m = u.info()
        print(f"running {m.run.hex()} ({'confirmed' if m.confirmed else 'ON TRIAL'}), board {m.board.hex()}, "
              f"update: {fw.PHASES[m.phase] if m.phase < len(fw.PHASES) else m.phase}")
        if image is None:
            return 0
        if m.run == image.id and not a.force:
            print(f"{image.version} already runs (--force sends it again)")
            return 0
        t0 = time.monotonic()
        u.send(image)
        print(f"\n{image.version}, {image.size} B, received and checked in {time.monotonic() - t0:.0f} s")
        if a.no_start:
            return 0
        u.start()
        link.frames(0.3)
        link.close()
        link = None
        print("restart: the drone changes its firmware, do not remove the power")
        time.sleep(3.0)
        fw.wait_confirmed(opener, image, progress=show)
        print(f"\n{image.version} runs and is confirmed")
        return 0
    except (fw.UpdateError, OSError, RuntimeError) as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        return 1
    finally:
        if link is not None:
            link.close()


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="acwing_tools", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("phone", help="programs on this PC fly the drone through the app")
    s.add_argument("--address", help="address of this PC on the network of the phone, if the one found is wrong")
    s.add_argument("--port", type=int, default=5771, help="where the app connects (5771)")
    s.add_argument("--programs", type=int, default=5770, help="where the programs of this PC connect (5770, as the simulator)")
    s.set_defaults(func=_cmd_phone)

    s = sub.add_parser("viewer", help="live 3D viewer (serial port, BLE, or replay of a .bin)")
    s.add_argument("port", nargs="?", help="serial port, e.g. COM6 or /dev/ttyACM0")
    s.add_argument("--ble", nargs="?", const="", metavar="NAME_OR_ADDRESS",
                   help="use BLE instead of the serial port; without a value the board is found "
                        "automatically (name ACwFC or IEKF...). Needs: pip install bleak")
    s.add_argument("--decim", type=int, default=4,
                   help="BLE only: STATE every N acc updates (default 4 = 60 Hz; 8 = 30 Hz)")
    s.add_argument("--baud", type=int, default=921600)
    s.add_argument("--log-dir", default=".", help="folder for the .mat log and the .bin capture")
    s.add_argument("--replay", metavar="BIN", help="replay a recorded capture instead of a port")
    s.add_argument("--rate", type=float, default=19000.0,
                   help="replay speed in bytes/s (0 = as fast as possible)")
    s.set_defaults(func=_cmd_viewer)

    s = sub.add_parser("scan", help="list the devices advertising over BLE (needs bleak)")
    s.add_argument("--timeout", type=float, default=5.0, help="scan time [s] (default 5)")
    s.set_defaults(func=_cmd_scan)

    s = sub.add_parser("capture", help="record raw telemetry to .bin, no graphics (USB or BLE)")
    s.add_argument("port", nargs="?", help="serial port (omit with --ble)")
    s.add_argument("--ble", nargs="?", const="", metavar="NAME_OR_ADDRESS",
                   help="record the BLE link instead, printing the received rates every 2 s")
    s.add_argument("--decim", type=int, default=4, help="BLE only: STATE every N acc updates")
    s.add_argument("--duration", type=float, default=60.0, help="seconds (default 60)")
    s.add_argument("--baud", type=int, default=921600)
    s.add_argument("--out-dir", default=".")
    s.set_defaults(func=_cmd_capture)

    s = sub.add_parser("sniff", help="byte-level link diagnosis")
    s.add_argument("port", nargs="?", default="")
    s.add_argument("--baud", type=int, default=921600)
    s.add_argument("--duration", type=float, default=3.0)
    s.add_argument("--file", help="analyse a recorded .bin instead of the port")
    s.set_defaults(func=_cmd_sniff)

    s = sub.add_parser("compare", help="embedded filter vs original/extended reference")
    s.add_argument("capture", help="raw capture .bin recorded with firmware built with REPLAY=1 or 2")
    s.add_argument("--no-plot", action="store_true")
    s.set_defaults(func=_cmd_compare)

    s = sub.add_parser("calib-mag", help="magnetometer axis map + hard-iron from a log")
    s.add_argument("log", help="viewer log .mat (MATLAB or Python)")
    s.add_argument("--gap", type=float, default=0.2, help="pair spacing [s] (default 0.2)")
    s.add_argument("--map", metavar="'9 VALUES'",
                   help="BOARD_MAG_MAP of the firmware that recorded the log (row-major, as in "
                        "board_pins.h); default identity")
    s.add_argument("--hard-iron", metavar="'X Y Z'",
                   help="offset (COMPASS calibration) of the drone that recorded the log [uT]; default 0")
    _add_dip(s)
    s.set_defaults(func=_cmd_calib)

    s = sub.add_parser("mag-check", help="is the firmware magnetometer calibration still valid?")
    s.add_argument("log", help="viewer log .mat recorded with the CURRENT firmware")
    s.add_argument("--hard-iron", metavar="'X Y Z'",
                   help="current offset [uT]: prints the corrected value")
    _add_dip(s)
    s.set_defaults(func=_cmd_magcheck)

    s = sub.add_parser("fit-hard-iron", help="hard-iron sphere fit from a log")
    s.add_argument("log")
    s.add_argument("--no-plot", action="store_true")
    s.set_defaults(func=_cmd_fit)

    s = sub.add_parser("baro-temp", help="baroTempCo of this board, from the flight log of a warm-up on the ground")
    s.add_argument("log", help="flight log .bin, recorded with logMode 2 from the start of a cold board")
    s.set_defaults(func=_cmd_baro_temp)

    s = sub.add_parser("log", help="flight logs: list / get / erase over the FC USB port, decode a .bin")
    s.add_argument("action", choices=("list", "get", "erase", "decode", "split"))
    s.add_argument("target", nargs="*", help="get: log ids, 'last' for the newest (default all); decode: downloaded .bin files; split: ACWING.LOG of the microSD card")
    s.add_argument("--port", help="FC USB port (CDC), e.g. COM7 or /dev/ttyACM0: every log")
    s.add_argument("--ble", nargs="?", const="", metavar="NAME_OR_ADDRESS",
                   help="use BLE instead (needs bleak): the last flight only")
    s.add_argument("--out-dir", default=".", help="get, split: folder for the .bin files")
    s.add_argument("--csv", metavar="DIR", help="decode: one CSV per record type into DIR")
    s.add_argument("--mat", metavar="FILE_OR_DIR", help="decode: save as .mat (variable F)")
    s.add_argument("--yes", action="store_true", help="erase: confirm")
    s.set_defaults(func=_cmd_log)

    s = sub.add_parser("raw", help="raw record of the IMUs: rate, samples lost, vibration spectra")
    s.add_argument("file", help="ACWING.RAW copied from the microSD card")
    s.add_argument("--log", metavar="BIN", help="flight log (.bin) of the same flight: speeds of the motors beside the lines")
    s.add_argument("--session", type=int, help="this recording only (default: the newest)")
    s.add_argument("--all", action="store_true", help="every recording in the file")
    s.add_argument("--csv", metavar="DIR", help="spectra as CSV into DIR")
    s.add_argument("--plot", metavar="DIR", help="spectra as PNG into DIR")
    s.set_defaults(func=_cmd_raw)

    s = sub.add_parser("cmd", help="protocol v2 commands from the PC (USB or BLE): send / listen / test_suite")
    s.add_argument("action", choices=("send", "listen", "test_suite"))
    s.add_argument("what", nargs="*", help="send: NAME [ARGS] or raw OP HEX...; test_suite: repeat | bad | rates | usb")
    s.add_argument("--port", help="FC USB port (CDC), e.g. COM7 or /dev/ttyACM0")
    s.add_argument("--ble", nargs="?", const="", metavar="NAME_OR_ADDRESS",
                   help="use BLE instead (needs bleak; disconnect the app first)")
    s.add_argument("--seq", type=lambda x: int(x, 0), help="send: this sequence number (default: the next one)")
    s.add_argument("--repeat", type=int, default=1, help="send: times, with the same seq")
    s.add_argument("--wait", type=float, default=1.0, help="seconds to wait for an ACK")
    s.add_argument("--seconds", type=float, default=10.0, help="listen: how long")
    s.add_argument("--checks", action="store_true", help="listen: also print the CHECKS frames")
    s.set_defaults(func=_cmd_cmd)

    s = sub.add_parser("fw", help="firmware update of the flight board (USB or BLE): info / flash FILE.signed.bin")
    s.add_argument("action", choices=("info", "flash"))
    s.add_argument("file", nargs="?", help="flash: the signed image (*.signed.bin)")
    s.add_argument("--port", help="FC USB port (CDC), e.g. COM7 or /dev/ttyACM0")
    s.add_argument("--ble", nargs="?", const="", metavar="NAME_OR_ADDRESS",
                   help="use BLE instead (needs bleak; disconnect the app first)")
    s.add_argument("--no-start", action="store_true", help="send and check only: nothing changes until it is started")
    s.add_argument("--force", action="store_true", help="also when this firmware already runs")
    s.set_defaults(func=_cmd_fw)

    s = sub.add_parser("info", help="summary of a capture .bin or a log .mat")
    s.add_argument("file")
    s.set_defaults(func=_cmd_info)
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if args.cmd == "viewer" and sum(x is not None and x is not False for x in
                                    (args.port, args.replay, args.ble)) != 1:
        print("viewer: give exactly one of: a serial port, --ble [NAME], --replay <file.bin>",
              file=sys.stderr)
        return 2
    rc = args.func(args)
    return int(rc or 0)


if __name__ == "__main__":
    sys.exit(main())
