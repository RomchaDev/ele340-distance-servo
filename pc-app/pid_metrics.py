"""Metrics of the closed-loop tests of pid_app.py (no GUI). Distances in mm, times in s, e = y - r.

The app passes the real distance (from the LinMot position, target fixed) for steps and moving-target runs,
and the sensor reading for free runs.
Setpoint step (t = 0 at the step): rise time 10-90 %, overshoot [% of the step], settling time into the
band for good, steady-state error (mean e over the last 1 s), IAE = integral of |e| over t >= 0. The band is
+-max(5 % of the step, 3 x the noise), the noise being the std of the smoothed distance over the last 2 s; the
simulated response is judged with the measured run's band, so both use the same criterion.
Moving target (setpoint ramp): max and mean |e| while the setpoint moves, and e 1 s after the first ramp has stopped.
Free run: standard deviation of e and of the speed command.
The step metrics use a centred 5-frame moving average (50 ms, no delay) against the sensor noise.
"""

import numpy as np


def smooth(y, n=5):
    y = np.asarray(y, dtype=float)
    if len(y) < n:
        return y.copy()
    k = np.ones(n) / n
    s = np.convolve(y, k, mode="same")
    w = np.convolve(np.ones_like(y), k, mode="same")
    return s / w


def step_metrics(t, y, r0, r1, band=None):
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    ok = np.isfinite(y) & (t >= 0)
    tt, yy = t[ok], y[ok]
    out = {"rise_s": None, "overshoot_pct": None, "settle_s": None, "sse_mm": None, "iae_mm_s": None,
           "band_mm": None}
    step = r1 - r0
    if len(tt) < 10 or step == 0:
        return out
    ys = smooth(yy)
    frac = (ys - r0) / step
    i10, i90 = np.flatnonzero(frac >= 0.1), np.flatnonzero(frac >= 0.9)
    if len(i10) and len(i90):
        out["rise_s"] = float(tt[i90[0]] - tt[i10[0]])
    out["overshoot_pct"] = float(max(0.0, frac.max() - 1.0) * 100)
    if band is None:
        tail = tt >= tt[-1] - 2.0
        band = max(0.05 * abs(step), 3.0 * float(np.std(ys[tail])))
    out["band_mm"] = float(band)
    outside = np.flatnonzero(np.abs(ys - r1) > band)
    if not len(outside):
        out["settle_s"] = 0.0
    elif outside[-1] + 1 < len(tt):
        out["settle_s"] = float(tt[outside[-1] + 1])
    last = tt >= tt[-1] - 1.0
    out["sse_mm"] = float(np.mean(yy[last] - r1))
    out["iae_mm_s"] = float(np.trapezoid(np.abs(yy - r1), tt))
    return out


def ramp_metrics(t, y, r, ramps, t_check):
    """r: setpoint at each t; ramps: [(t_start, t_end), ...] while the setpoint moves; t_check: time of the
    'error 1 s after the ramp' reading (mean over the 60 ms before it)."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    r = np.asarray(r, dtype=float)
    ok = np.isfinite(y)
    e = y - r
    in_ramp = np.zeros(len(t), bool)
    for a, b in ramps:
        in_ramp |= (t >= a) & (t <= b)
    m = in_ramp & ok
    near = ok & (t >= t_check - 0.06) & (t <= t_check)
    return {"max_abs_e_mm": float(np.max(np.abs(e[m]))) if m.any() else None,
            "mean_abs_e_mm": float(np.mean(np.abs(e[m]))) if m.any() else None,
            "e_after_mm": float(np.mean(e[near])) if near.any() else None}


def free_metrics(y, r, u):
    y = np.asarray(y, dtype=float)
    r = np.asarray(r, dtype=float)
    u = np.asarray(u, dtype=float)
    ok = np.isfinite(y)
    e = (y - r)[ok]
    return {"std_e_mm": float(np.std(e)) if len(e) else None,
            "max_abs_e_mm": float(np.max(np.abs(e))) if len(e) else None,
            "std_u_mm_s": float(np.std(u[ok])) if ok.any() else None}


# key metric per test type: (field, label, unit, scale)
KEY = {"step": ("settle_s", "settle", "s", 1.0), "ramp": ("max_abs_e_mm", "max |e|", "mm", 1.0),
       "free": ("std_e_mm", "std e", "mm", 1.0)}
FIELDS = {"step": [("rise_s", "rise time 10-90 %", "ms", 1000.0), ("overshoot_pct", "overshoot", "%", 1.0),
                   ("settle_s", "settling time", "ms", 1000.0), ("band_mm", "settling band ±", "mm", 1.0),
                   ("sse_mm", "steady-state error", "mm", 1.0),
                   ("iae_mm_s", "IAE", "mm·s", 1.0)],
          "ramp": [("max_abs_e_mm", "max |e| on the ramps", "mm", 1.0), ("mean_abs_e_mm", "mean |e| on the ramps", "mm", 1.0),
                   ("e_after_mm", "e 1 s after the ramp", "mm", 1.0)],
          "free": [("std_e_mm", "std of e", "mm", 1.0), ("max_abs_e_mm", "max |e|", "mm", 1.0),
                   ("std_u_mm_s", "std of the speed command", "mm/s", 1.0)]}
