"""Open-loop step response of the servo plant: model, fit, settle detection and stroke check (no GUI).

Plant (lecture 11-04, docs/control-design-plan.md section 4): speed command u [mm/s] -> measured distance y [mm],

    P(s) = K e^(-tau s) / s

Response to a speed step of size u at t = 0 (positive u moves the sensor towards the target):

    y(t) = y0                       for t < tau
    y(t) = y0 - K u (t - tau)       for t >= tau

K: gain (distance speed per commanded speed), tau: dead time [s] (where the ramp's line crosses y0),
y0: distance before the step [mm]. A short lag of the drive or the sensor is not resolved by the 10 ms frames and the
sensor noise; it ends up in tau.
"""

import math

import numpy as np
from scipy.optimize import curve_fit
from scipy.signal import savgol_filter

FRAME_S = 0.010             # one distance frame every 10 ms (sample counter +1)


def model(t, K, tau, y0, u):
    """The plant's step response: y0 until tau, then falling at K u per second (positive u moves closer)."""
    t = np.asarray(t, dtype=float)
    return y0 - K * u * np.clip(t - tau, 0.0, None)


def frame_times(poll_t, counts):
    """Time of each new distance frame from the polls that saw it.

    poll_t: time of each poll [s]; counts: the sample counter read by it (16 bit, wraps). Returns (index of the
    first poll that saw each frame, frame time). The counter advances exactly every 10 ms, so frame k arrived at
    t0 + k * 10 ms; a poll sees a frame up to one poll period late, so the earliest poll fixes t0."""
    poll_t = np.asarray(poll_t, dtype=float)
    c = np.unwrap(np.asarray(counts, dtype=float), period=65536)
    first = np.flatnonzero(np.diff(c, prepend=c[0] - 1) != 0)
    k = c[first] - c[first[0]]
    t0 = np.min(poll_t[first] - k * FRAME_S)
    return first, t0 + k * FRAME_S


def line(t, y):
    """Least-squares line y = a + s t; returns a, s, standard error of s."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    A = np.vstack([np.ones_like(t), t]).T
    (a, s), *_ = np.linalg.lstsq(A, y, rcond=None)
    n = len(t)
    sxx = np.sum((t - t.mean()) ** 2)
    resid = y - (a + s * t)
    se = math.sqrt(np.sum(resid ** 2) / max(n - 2, 1) / sxx) if sxx > 0 else float("inf")
    return a, s, se


def guess(t, y, u):
    """Starting point: y0 = mean before the step; a line through the last half of the step data gives K and tau
    (its crossing with y0)."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    base = y[t < 0]
    y0 = float(np.mean(base)) if len(base) else float(y[0])
    after = t >= 0
    if after.sum() < 6 or u == 0:
        return {"K": 1.0, "tau": 0.06, "y0": y0}
    ta, ya = t[after], y[after]
    half = ta >= ta[0] + 0.5 * (ta[-1] - ta[0])
    a, s, _ = line(ta[half], ya[half])
    K = -s / u
    tau = (y0 - a) / s if s != 0 else 0.06
    if not 0.2 < K < 5:
        K = 1.0
    return {"K": float(K), "tau": float(min(max(tau, 0.0), 0.4)), "y0": y0}


def fit(t, y, u, p0=None, t_max=None):
    """Least-squares fit of the model to all points with t <= t_max. Returns a dict with K, tau, y0, their 1-sigma
    errors (None if not determined), rms [mm], r2, n and u."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    if t_max is not None:
        keep = t <= t_max
        t, y = t[keep], y[keep]
    if len(t) < 8:
        raise ValueError("too few points to fit")
    g = dict(guess(t, y, u))
    if p0:
        g.update({k: float(v) for k, v in p0.items() if k in g and v is not None})
    y0g = g["y0"]
    f = lambda tt, K, tau, y0: model(tt, K, tau, y0, u)
    lo, hi = [0.2, 0.0, y0g - 100], [5.0, 0.5, y0g + 100]
    p_start = [min(max(v, l + 1e-9), h - 1e-9) for v, l, h in zip([g["K"], g["tau"], g["y0"]], lo, hi)]
    p, cov = curve_fit(f, t, y, p0=p_start, bounds=(lo, hi), maxfev=20000)
    err = np.sqrt(np.diag(cov)) if np.all(np.isfinite(cov)) else [None] * 3
    K, tau, y0 = p
    resid = y - model(t, K, tau, y0, u)
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    fl = lambda v: None if v is None or not np.isfinite(v) else float(v)
    return {"K": float(K), "tau": float(tau), "y0": float(y0),
            "K_err": fl(err[0]), "tau_err": fl(err[1]), "y0_err": fl(err[2]),
            "rms": float(np.sqrt(np.mean(resid ** 2))), "r2": 1.0 - float(np.sum(resid ** 2)) / ss_tot if ss_tot else None,
            "n": int(len(t)), "u": float(u)}


DELAY_GRID_S = np.arange(0.0, 0.2, 0.002)


def delay_fit(t, y, p):
    """Delay after the pulses: the commanded LinMot position p (the pulse count) shifted later by tau and matched
    to the reading y over the whole run (start, ramp, braking, stop), with a free gain and offset; the tau on a
    2 ms grid with the least squared error. Timing comes from the shape of the motion, mainly its two corners, so a
    slope error of the curve goes into K and does not move tau. Returns tau [s], K, y0 [mm] and rms [mm]."""
    t, y, p = (np.asarray(a, dtype=float) for a in (t, y, p))
    ok = np.isfinite(y) & np.isfinite(p)
    t, y, p = t[ok], y[ok], p[ok]
    if len(t) < 8:
        raise ValueError("too few points to fit")
    best = None
    for tau in DELAY_GRID_S:
        pd = np.interp(t - tau, t, p, left=p[0], right=p[-1])     # where the slider was tau ago
        A = np.c_[np.ones_like(pd), pd]
        coef, *_ = np.linalg.lstsq(A, y, rcond=None)              # y = y0 - K p(t - tau)
        sse = float(np.sum((y - A @ coef) ** 2))
        if best is None or sse < best[0]:
            best = (sse, float(tau), float(-coef[1]), float(coef[0]))
    sse, tau, K, y0 = best
    return {"tau": tau, "K": K, "y0": y0, "rms": float(np.sqrt(sse / len(t)))}


def fit_linmot(t, p, u, t_max=None):
    """The same model for the commanded LinMot motion (the firmware's pulse count, K = 1): its tau_p is the
    firmware's acceleration ramp (about u / (2 * a), a = 5000 mm/s^2), which happens before the drive moves."""
    t = np.asarray(t, dtype=float)
    p = np.asarray(p, dtype=float)
    if t_max is not None:
        keep = t <= t_max
        t, p = t[keep], p[keep]
    f = lambda tt, tau: model(tt, 1.0, tau, 0.0, u)
    (tau,), _ = curve_fit(f, t, -p, p0=[max(abs(u) / (2 * 5000.0), 1e-3)], bounds=([0.0], [0.5]), maxfev=20000)
    return {"tau_p": float(tau)}


def corrected(fit_y, fit_p):
    """What happens after the pulses (drive, slider, sensor, filter, ADC, RS-422): tau_drive = tau - tau_p."""
    if not fit_y or not fit_p:
        return {}
    return {"tau_drive": fit_y["tau"] - fit_p["tau_p"]}


HOLD_FACTOR = 2.0           # the Sharp holds its output for ~4 frames (38 ms): residuals are correlated, so the
                            # standard error of a slope from 10 ms points is about sqrt(4) = 2 times too small


def settled_time(t, y, u, hold_s=0.5, rel_tol=0.05, tau_max=0.15, accel=5000.0, min_gain=0.5):
    """First time at which the distance has fallen at a constant speed for hold_s.

    t: time since the speed step [s]; y: distance. Conditions at time t_i: the LinMot's ramp is over and the sensor
    has seen it (t_i - hold_s >= u/accel + tau_max); the lines through the two halves of [t_i - hold_s, t_i] have the
    same slope within max(rel_tol |slope|, 3 sqrt(2) HOLD_FACTOR standard errors); the slope is at least
    min_gain * u (the sensor really moves). Returns None if not settled."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    t_min = abs(u) / accel + tau_max + hold_s
    for i in range(len(t)):
        if t[i] < t_min:
            continue
        m = t >= t[i] - hold_s
        m[i + 1:] = False
        mid = t[i] - hold_s / 2
        a, b = m & (t < mid), m & (t >= mid)
        if a.sum() < 8 or b.sum() < 8:
            continue
        _, s1, se1 = line(t[a], y[a])
        _, s2, se2 = line(t[b], y[b])
        s = (s1 + s2) / 2
        if -s < min_gain * abs(u):
            continue
        tol = max(rel_tol * abs(s), 3.0 * HOLD_FACTOR * math.hypot(se1, se2))
        if abs(s1 - s2) <= tol:
            return float(t[i])
    return None


def needed_travel(v, accel=5000.0, tau_max=0.15, hold_s=0.5, margin_s=0.1):
    """LinMot travel [mm] a run at v [mm/s] needs: ramp up, the dead time and the settle window at full speed,
    and braking."""
    v = abs(v)
    return v * v / (2 * accel) + v * (tau_max + hold_s + margin_s) + v * v / (2 * accel)


def max_speed(travel_mm, accel=5000.0, tau_max=0.15, hold_s=0.5, margin_s=0.1):
    """Largest speed whose run fits into travel_mm (inverse of needed_travel)."""
    tt = tau_max + hold_s + margin_s
    return (-tt + math.sqrt(tt * tt + 4 * travel_mm / accel)) * accel / 2


def speed_of(t, y, window=11):
    """Smoothed numerical derivative dy/dt (Savitzky-Golay, 2nd order) of points 10 ms apart."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    if len(y) < window + 2:
        return np.gradient(y, t) if len(y) > 2 else np.zeros_like(y)
    dt = float(np.median(np.diff(t)))
    return savgol_filter(y, window, 2, deriv=1, delta=dt)
