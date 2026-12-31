"""Raw record of the two IMUs: ACWING.RAW of the microSD card.

The format is in ``04 - FC_H7_FW/app/raw_log.h``: blocks of 512 bytes used as a
ring, with the bursts of the FIFO of each sensor as they were read (7 bytes per
word: tag, x, y, z). From the times of the reads come the real sample rate and
the jitter; from the two-bit counter in the tag the samples lost.

The spectra are of the raw counts turned into rad/s and g in body axes, without
the calibration. With a flight log (``.bin``) of the same power-on the speeds of
the motors are beside the lines: both files use the uptime of the drone.
"""
from __future__ import annotations

import csv
import os
import struct
from typing import Dict, List, Optional

import numpy as np

from .common import Struct
from .telemetry import crc16ccitt

BLOCK = 512
FILE_MAGIC, BLOCK_MAGIC, FORMAT = 0x46525741, 0x42525741, 1
HDR = struct.Struct("<IIIIIHHHH")           # magic id n t_ms lost session used crc rsv
CHUNK = struct.Struct("<BBHI")              # kind seq len cyc
INFO = struct.Struct("<3scIIH2H2HBB18b")
KIND_INFO = 0x10
TAG_GYRO, TAG_ACC = 1, 2


def _blocks(data: bytes):
    """Valid blocks (n, session, t_ms, lost, payload), oldest first; and how many were bad."""
    magic, fid, fmt = struct.unpack_from("<IIB", data)
    if magic != FILE_MAGIC or fmt != FORMAT:
        raise ValueError("not an ACWING.RAW file of format 1")
    out, bad = [], 0
    for at in range(BLOCK, len(data) - BLOCK + 1, BLOCK):
        m, i, n, t_ms, lost, session, used, crc, _ = HDR.unpack_from(data, at)
        if m != BLOCK_MAGIC or i != fid:
            continue
        b = bytearray(data[at:at + BLOCK])
        b[24:26] = b"\0\0"
        if crc16ccitt(bytes(b)) != crc or used > BLOCK - HDR.size:
            bad += 1
            continue
        out.append((n, session, t_ms, lost, bytes(b[HDR.size:HDR.size + used])))
    out.sort(key=lambda x: x[0])
    return out, bad


def _info(p: bytes) -> Struct:
    v = INFO.unpack(p)
    return Struct(fw=".".join(str(x) for x in v[0]), hw_rev=v[1].decode("ascii", "replace"), cycles_hz=v[2], t_ms=v[3],
                  odr=v[4], dps=[x / 1e5 for x in v[5:7]], g=[x / 1e6 for x in v[7:9]], gy_lpf1=v[9], xl_lpf2=v[10],
                  map=np.array(v[11:29], float).reshape(2, 3, 3))


class _Imu:
    """The bursts of one IMU in one recording."""

    def __init__(self):
        self.seq: List[int] = []
        self.cyc: List[int] = []
        self.data: List[bytes] = []

    def finish(self, info: Struct, k: int, anchor) -> Optional[Struct]:
        if len(self.seq) < 2:
            return None
        cyc0, t0, dt_hint = anchor
        # cycles run over every 10.7 s: the time of the block says how often
        c = np.array(self.cyc, float)
        near = np.array(dt_hint, float)[: len(c)] * info.cycles_hz
        c = c + 2.0 ** 32 * np.round((near + cyc0 - c) / 2.0 ** 32)
        t = t0 + (c - cyc0) / info.cycles_hz
        miss = (np.diff(np.array(self.seq)) - 1) % 256
        raw = np.frombuffer(b"".join(self.data), np.uint8).reshape(-1, 7)
        tag, cnt = raw[:, 0] >> 3, (raw[:, 0] >> 1) & 3
        xyz = raw[:, 1:].copy().view("<i2").astype(float)
        burst = np.repeat(np.arange(len(self.data)), [len(d) // 7 for d in self.data])
        part = np.r_[0, np.cumsum(miss > 0)]                    # a new part after each read that is missing
        out = Struct(t=t, reads_lost=int(miss.sum()))
        for name, code, scale in (("gyro", TAG_GYRO, np.radians(info.dps[k])), ("acc", TAG_ACC, info.g[k])):
            sel = tag == code
            p, step = part[burst[sel]], (np.diff(cnt[sel].astype(int)) - 1) % 4
            inside = np.diff(p) == 0
            out[name] = xyz[sel] @ info.map[k].T * scale
            out[name + "_part"] = np.r_[0, np.cumsum((step > 0) | ~inside)] if sel.any() else p
            out[name + "_lost"] = int(step[inside].sum())
            out[name + "_clipped"] = int((np.abs(xyz[sel]) >= 32700).any(axis=1).sum())
        n = np.bincount(burst[tag == TAG_GYRO], minlength=len(t))
        whole = max(range(part[-1] + 1), key=lambda i: np.sum(part == i))
        i = np.flatnonzero(part == whole)
        span = t[i[-1]] - t[i[0]]
        out.rate = n[i[1:]].sum() / span if span > 0 else float(info.odr)
        d = np.diff(t)[miss == 0]
        out.jitter_us = np.array([d.std(), np.abs(d - np.median(d)).max()]) * 1e6 if len(d) else np.zeros(2)
        return out


def read(path: str) -> List[Struct]:
    """Recordings in the file, oldest first: ``session``, ``info``, ``t0``, ``dur``, ``lost``, ``bad``, ``imu`` (two, None = absent)."""
    with open(path, "rb") as f:
        blocks, bad = _blocks(f.read())
    out = []
    for s in dict.fromkeys(b[1] for b in blocks):
        info, anchor, imu, hint = None, None, (_Imu(), _Imu()), ([], [])
        mine = [b for b in blocks if b[1] == s]
        for _, _, t_ms, _, p in mine:
            at = 0
            while at + CHUNK.size <= len(p):
                kind, seq, n, cyc = CHUNK.unpack_from(p, at)
                d = p[at + CHUNK.size:at + CHUNK.size + n]
                at += CHUNK.size + n
                if kind == KIND_INFO:
                    if info is None:
                        info = _info(d)
                        anchor = (cyc, info.t_ms / 1000.0)
                elif kind < 2:
                    imu[kind].seq.append(seq)
                    imu[kind].cyc.append(cyc)
                    imu[kind].data.append(d)
                    hint[kind].append(t_ms / 1000.0)
        if info is None:                                         # only the end of a recording is left, without its scales
            continue
        got = [m.finish(info, k, (*anchor, np.array(hint[k]) - anchor[1])) for k, m in enumerate(imu)]
        t = [x for g in got if g for x in (g.t[0], g.t[-1])]
        if t:
            out.append(Struct(session=s, info=info, t0=min(t), dur=max(t) - min(t), lost=mine[-1][3], bad=bad, imu=got))
    return out


def spectrum(x: np.ndarray, part: np.ndarray, rate: float, res: float = 1.0):
    """Welch spectrum over the parts without a gap: f [Hz], power density (n, 3); (None, None) if every part is too short."""
    from scipy.signal import welch
    n = int(rate / res)
    acc, w, f = 0.0, 0, None
    for p in np.unique(part):
        y = x[part == p]
        if len(y) < n:
            continue
        f, pxx = welch(y, rate, nperseg=n, axis=0)
        acc, w = acc + pxx * len(y), w + len(y)
    return (f, acc / w) if w else (None, None)


def lines(f: np.ndarray, p: np.ndarray, count: int = 6, f_min: float = 5.0) -> List[tuple]:
    """Strongest lines (Hz, amplitude) of one axis: peaks at least 6 dB above the median round them."""
    from scipy.ndimage import median_filter
    from scipy.signal import find_peaks
    floor = median_filter(p, size=41, mode="nearest")
    k, _ = find_peaks(p, distance=3)
    k = [i for i in k if f[i] >= f_min and p[i] > max(4.0 * floor[i], 1e-20)]
    k = sorted(k, key=lambda i: -p[i])[:count]
    df = f[1] - f[0]
    return [(float(f[i]), float(np.sqrt(2.0 * p[max(i - 1, 0):i + 2].sum() * df))) for i in k]


def motor_hz(log: Struct, rec: Struct) -> Dict[int, tuple]:
    """Turns per second (5 %, 50 %, 95 %) of each motor of a flight log during the recording."""
    out = {}
    m = log.motor
    if not m.n:
        return out
    sel = (m.t >= rec.t0) & (m.t <= rec.t0 + rec.dur)
    for i in range(int(m.motors[-1])):
        r = m.rpm[i][sel] / 60.0
        r = r[np.isfinite(r) & (r > 5.0)]
        if len(r):
            out[i + 1] = tuple(np.percentile(r, (5, 50, 95)))
    return out


def beside(hz: float, motors: Dict[int, tuple], tol: float = 2.0) -> str:
    """The motors that turn at this frequency, or at half or a third of it."""
    names = []
    for m, (lo, _, hi) in motors.items():
        for h in (1, 2, 3):
            if h * lo - tol <= hz <= h * hi + tol:
                names.append(f"M{m}" + (f"x{h}" if h > 1 else ""))
                break
    return " ".join(names)


def report(rec: Struct, motors: Dict[int, tuple]) -> List[str]:
    i = rec.info
    out = [f"recording {rec.session}: {rec.dur:.1f} s from {rec.t0:.1f} s after power-on, firmware {i.fw}, board {i.hw_rev}, "
           f"filters gyro {i.gy_lpf1} acc {i.xl_lpf2}, reads dropped {rec.lost}, bad blocks {rec.bad}"]
    out += [f"  M{m}: {v[1]:.0f} Hz ({v[0]:.0f} to {v[2]:.0f})" for m, v in motors.items()]
    for k, u in enumerate(rec.imu):
        if u is None:
            out.append(f"  IMU {k + 1}: nothing recorded")
            continue
        out.append(f"  IMU {k + 1}: {u.rate:.1f} Hz (nominal {i.odr}), samples lost gyro {u.gyro_lost} acc {u.acc_lost}, "
                   f"time between reads: deviation {u.jitter_us[0]:.0f} us, worst {u.jitter_us[1]:.0f} us")
        for name, unit in (("gyro", "deg/s"), ("acc", "g")):
            rms = u[name].std(axis=0) * (np.degrees(1.0) if name == "gyro" else 1.0)
            out.append(f"    {name} rms {rms[0]:.3g} {rms[1]:.3g} {rms[2]:.3g} {unit}, at full scale {u[name + '_clipped']} samples")
            f, p = spectrum(u[name], u[name + "_part"], u.rate)
            if f is None:
                out.append(f"    {name}: too short for a spectrum")
                continue
            for ax in range(3):
                q = p[:, ax] * (np.degrees(1.0) ** 2 if name == "gyro" else 1.0)
                txt = ", ".join(f"{hz:.0f} Hz {a:.3g}" + (f" [{b}]" if (b := beside(hz, motors)) else "")
                                for hz, a in lines(f, q))
                out.append(f"    {name} {'xyz'[ax]} [{unit}]: {txt or 'no line'}")
    return out


def save_spectra(rec: Struct, out_dir: str, stem: str) -> List[str]:
    """One CSV per IMU and sensor: f, x, y, z in unit²/Hz (rad/s, g)."""
    os.makedirs(out_dir, exist_ok=True)
    files = []
    for k, u in enumerate(rec.imu):
        for name in ("gyro", "acc") if u else ():
            f, p = spectrum(u[name], u[name + "_part"], u.rate)
            if f is None:
                continue
            path = os.path.join(out_dir, f"{stem}_{rec.session}_imu{k + 1}_{name}.csv")
            with open(path, "w", newline="", encoding="utf-8") as fh:
                w = csv.writer(fh)
                w.writerow(("hz", "x", "y", "z"))
                w.writerows([f"{a:.3f}", *(f"{v:.6g}" for v in row)] for a, row in zip(f, p))
            files.append(path)
    return files


def plot(rec: Struct, motors: Dict[int, tuple], path: Optional[str] = None) -> None:
    """Spectra of both IMUs, the band of each motor shaded; into a file, or on the screen."""
    import matplotlib
    if path:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2, 2, figsize=(12, 7), sharex=True, squeeze=False)
    for k, u in enumerate(rec.imu):
        for r, (name, unit) in enumerate((("gyro", "rad/s"), ("acc", "g"))):
            ax = axs[r][k]
            ax.set_title(f"IMU {k + 1} {name}")
            ax.set_ylabel(f"{unit} / sqrt(Hz)")
            f, p = spectrum(u[name], u[name + "_part"], u.rate) if u else (None, None)
            if f is None:
                continue
            for a in range(3):
                ax.semilogy(f[1:], np.sqrt(p[1:, a]), lw=0.8, label="xyz"[a])
            for m, (lo, _, hi) in motors.items():
                ax.axvspan(lo, max(hi, lo + 0.5), alpha=0.15, color=f"C{m + 2}", label=f"M{m}")
            ax.grid(True, alpha=0.3)
            ax.legend(fontsize=7)
    for ax in axs[1]:
        ax.set_xlabel("Hz")
    fig.tight_layout()
    if path:
        fig.savefig(path, dpi=130)
        plt.close(fig)
    else:
        plt.show()
