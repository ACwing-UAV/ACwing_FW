"""Drift of the barometer with its own temperature, from a flight log of the board while it warms up.

The LPS22DF drifts by up to +-0.45 Pa/degC, and the sign belongs to the single part: the value of `baroTempCo` is measured on each
board. The pressure of the room changes too, so the fit has three unknowns:

    p(t) = p0 + co * (T(t) - T0) + w * t

The two can be told apart because the board warms up fast and then stays warm, while the weather goes on.
"""
from __future__ import annotations

import numpy as np

from .common import Struct

MIN_SPAN_C = 8.0            # less warm-up than this: nothing to measure
MIN_S = 300.0
MAX_SD = 0.05               # Pa/degC, 1 sigma: 1 Pa, 8 cm, over 20 degC
BLOCK_S = 20.0


def fit(L) -> Struct:
    """L: decoded log (flightlog.decode_log). Only the records before the first ARM count. `ok` is False with a `why`."""
    T = L.temp
    use = np.isfinite(T.baro) & np.isfinite(T.raw_pa)
    armed = L.flight.t[L.flight.armed > 0]
    if len(armed):
        use &= T.t < armed[0]
    t, c, p = T.t[use], T.baro[use], T.raw_pa[use]
    out = Struct(n=int(len(t)), ok=False, why="", co=np.nan, sd=np.nan, weather=np.nan, span=0.0, seconds=0.0)
    if len(t) < 2:
        out.why = "no temperatures on the ground in this log: firmware 0.54, logMode 2"
        return out
    out.span, out.seconds = float(np.ptp(c)), float(t[-1] - t[0])
    if out.seconds < MIN_S or out.span < MIN_SPAN_C:
        out.why = f"{out.seconds:.0f} s and {out.span:.1f} degC: it takes {MIN_S:.0f} s and {MIN_SPAN_C:.0f} degC, start with a cold board"
        return out
    # means over blocks: the samples of a room are not independent, one per second would make the error look too small
    k = ((t - t[0]) // BLOCK_S).astype(int)
    t, c, p = (np.array([x[k == i].mean() for i in np.unique(k)]) for x in (t, c, p))
    A = np.column_stack([np.ones_like(t), c - c[0], t - t[0]])
    x, *_ = np.linalg.lstsq(A, p, rcond=None)
    r = p - A @ x
    cov = np.linalg.inv(A.T @ A) * (r @ r) / max(len(t) - 3, 1)
    out.co, out.sd, out.weather = float(x[1]), float(np.sqrt(cov[1, 1])), float(x[2] * 60.0)
    out.ok = out.sd <= MAX_SD and abs(out.co) <= 1.0
    if not out.ok:
        out.why = "the pressure of the room changed too much: again, with doors and windows closed"
    return out


def report(r: Struct) -> list[str]:
    lines = [f"{r.n} samples in {r.seconds:.0f} s, warm-up of {r.span:.1f} degC"]
    if np.isfinite(r.co):
        lines.append(f"drift {r.co:+.3f} Pa/degC (1 sigma {r.sd:.3f}), room {r.weather:+.2f} Pa/min")
    lines.append(f"baroTempCo = {r.co:.2f}: take it only if a second warm-up gives the same within 0.1" if r.ok else f"no value: {r.why}")
    return lines
