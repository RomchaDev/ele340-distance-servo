"""Metrics of the closed-loop tests of pid_app.py (no GUI). Distances in mm, times in s, e = y - r.

The app passes the real distance (from the LinMot position, target fixed) for steps and setpoint ramps,
and the sensor reading for free runs.
Setpoint step (t = 0 at the step): rise time 10-90 %, overshoot [% of the step], settling time into the
band for good, steady-state error (mean e over the last 1 s), IAE = integral of |e| over t >= 0. The band is
+-max(5 % of the step, 3 x the noise), the noise being the std of the smoothed distance over the last 2 s; the
simulated response is judged with the measured run's band, so both use the same criterion.
Setpoint ramp: max and mean |e| while the setpoint moves, and e 1 s after the first ramp has stopped (a check of
setpoint tracking; P4, the lag behind a moving target, is measured with a second rig moving the target).
Free run: standard deviation of e and of the speed command.
The step metrics use a centred 5-frame moving average (50 ms, no delay) against the sensor noise.
"""

import numpy as np


def smooth(y, n=5):
    """Centred n-point moving average of y; at the ends, the mean of the points available."""
    y = np.asarray(y, dtype=float)
    if len(y) < n:
        return y.copy()
    k = np.ones(n) / n
    s = np.convolve(y, k, mode="same")
    w = np.convolve(np.ones_like(y), k, mode="same")
    return s / w


def step_metrics(t, y, r0, r1, band=None):
    """Rise, overshoot, settling (band), steady error and IAE of y after a setpoint step r0 -> r1 at t = 0."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    ok = np.isfinite(y) & (t >= 0)
    tt, yy = t[ok], y[ok] # filter out invalid entries
    out = {"rise_s": None, "overshoot_pct": None, "overshoot_mm": None, "settle_s": None, "sse_mm": None, "iae_mm_s": None,
           "band_mm": None}
    step = r1 - r0
    if len(tt) < 10 or step == 0:
        return out
    ys = smooth(yy)
    frac = (ys - r0) / step
    i10, i90 = np.flatnonzero(frac >= 0.1), np.flatnonzero(frac >= 0.9)
    # P1 rise time 10-90 %: from the first sample past 10 % of the step to the first past 90 %
    if len(i10) and len(i90):
        out["rise_s"] = float(tt[i90[0]] - tt[i10[0]])
    # P2 overshoot: largest distance past the new setpoint, in % of the step and in mm
    out["overshoot_pct"] = float(max(0.0, frac.max() - 1.0) * 100)
    out["overshoot_mm"] = out["overshoot_pct"] / 100.0 * abs(step)
    # P3 settling time: from the step until the distance stays inside +-band around the new setpoint for good;
    # band = 5 % of the step, or 3 x the noise of the last 2 s where the noise is larger (coarse far readings)
    if band is None:
        tail = tt >= tt[-1] - 2.0 # Time 2 sec before end of recording
        band = max(0.05 * abs(step), 3.0 * float(np.std(ys[tail]))) # max(0.05 * step, 3sigma)
    out["band_mm"] = float(band)
    outside = np.flatnonzero(np.abs(ys - r1) > band)
    if not len(outside):
        out["settle_s"] = 0.0
    elif outside[-1] + 1 < len(tt):
        out["settle_s"] = float(tt[outside[-1] + 1])
    # Steady error after the step: mean error over the last 1 s of the step test (unsmoothed). Not P5: Measure
    # takes P5 from the 10 s hold before the steps (measurements.measure_results)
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
    """Free run: std and max |e| of the error, and std of the speed command."""
    y = np.asarray(y, dtype=float)
    r = np.asarray(r, dtype=float)
    u = np.asarray(u, dtype=float)
    ok = np.isfinite(y)
    e = (y - r)[ok]
    return {"std_e_mm": float(np.std(e)) if len(e) else None,
            "max_abs_e_mm": float(np.max(np.abs(e))) if len(e) else None,
            # standard deviation of the speed command; Measure's P5 jitter is the same over the 10 s hold
            # (measurements.measure_results)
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


# ---------------------------------------------------------------- quantitative targets (report: P1-P6)
# The single source for Operate, Compare and the measurement files, at a desired distance of 450-550 mm. test: the run type whose metric is rated ("model": computed from the gains by the plant model);
# tip: the one-line definition shown as tooltip.
RATED_MM = (450.0, 550.0)
TARGETS = [
    {"id": "P1", "quantity": "rise time 10-90 %", "key": "rise_s", "cmp": "<=", "limit": 0.3, "unit": "s",
     "test": "step", "tip": "50 mm step: first-order response with Tc = τ after the dead time, 10-90 % in about 2.2·Tc ≈ 0.15 s, + ramp margin"},
    {"id": "P2", "quantity": "overshoot", "key": "overshoot_mm", "cmp": "<=", "limit": 5.0, "unit": "mm",
     "test": "step", "tip": "largest distance past the final value after a 50 mm setpoint step or after a moving "
                            "target stops: blind speed 30 mm/s × blind time 0.13 s (largest delay) ≈ 4 mm"},
    {"id": "P3", "quantity": "settling time", "key": "settle_s", "cmp": "<=", "limit": 1.0, "unit": "s",
     "test": "step", "tip": "50 mm step: until the distance stays within ±max(5 % of the step, 3 × standstill wander)"},
    {"id": "P4", "quantity": "steady lag, target 30 mm/s", "key": "lag30_mm", "cmp": "<=", "limit": 8.0, "unit": "mm",
     "test": "target_rig", "tip": "target moved away at 30 mm/s for 3 s by a second rig: mean error over the last "
                                  "1 s, true distance from both platforms' travel. deadband + (v − v_ff)/(K·Kp) = "
                                  "4 mm, × 2"},
    {"id": "P4", "quantity": "steady lag, target 100 mm/s", "key": "lag100_mm", "cmp": "<=", "limit": 25.0,
     "unit": "mm", "test": "target_rig", "tip": "target moved away at 100 mm/s for 1.8 s by a second rig: mean "
                                                "error over the last 1 s. Same formula = 13 mm, × 2"},
    {"id": "P5", "quantity": "steady-state error", "key": "sse_mm", "cmp": "<=", "limit": 3.0, "unit": "mm",
     "abs": True, "test": "step", "tip": "fixed target: |mean e| over the last 1 s of the step test, real distance"},
    {"id": "P5", "quantity": "speed jitter", "key": "std_u_mm_s", "cmp": "<=", "limit": 10.0, "unit": "mm/s",
     "test": "free", "tip": "fixed target: standard deviation of the speed command (free run, target still)"},
    {"id": "P6", "quantity": "PM, design delay", "key": "pm_deg", "cmp": ">=", "limit": 45.0, "unit": "°",
     "test": "model", "tip": "phase margin at the design dead time (mean + 1σ + Ts/2, 66.6 ms); with the Smith part "
                             "the dead time is out of the loop, so at the residual delay instead (Ts/2 + drive lag, "
                             "7.5 ms)"},
    {"id": "P6", "quantity": "target-motion amplification", "key": "amp_peak", "cmp": "<=", "limit": 1.4,
     "unit": "×", "test": "model", "tip": "the worst amplification of target motion over frequency (distance swing ÷ "
                                          "target swing, at the nominal gain): 1/|1 + L| with the full dead time; "
                                          "with the Smith part |1 − T0 e^(−θs)|, the target being seen θ late. "
                                          "1.4 = 3 dB"},
    {"id": "P6", "quantity": "PM, largest delay", "key": "pm_worst_deg", "cmp": ">=", "limit": 30.0, "unit": "°",
     "test": "model", "tip": "phase margin at the largest dead time (largest raw τ measured + Ts/2, 103 ms); with "
                             "the Smith part at the largest residual delay (+ 20 ms model error, 27.5 ms)"},
]


def fmt_target_value(t, v):
    """The value v as text in the target's unit, or '–' for None."""
    if v is None:
        return "–"
    return {"s": f"{v:.2f} s", "mm": f"{v:.1f} mm", "mm/s": f"{v:.0f} mm/s", "°": f"{v:.1f}°",
            "×": f"{v:.2f}×"}[t["unit"]]


def limit_text(t):
    """The target's limit as text, e.g. '≤ 0.30 s'."""
    return ("≤ " if t["cmp"] == "<=" else "≥ ") + fmt_target_value(t, t["limit"])


def target_value(t, metrics):
    """The target's metric from metrics (its absolute value if the target says abs), or None."""
    v = (metrics or {}).get(t["key"])
    if v is not None and t.get("abs"):
        v = abs(v)
    return v


def applies(t, run_type, params):
    """True if the target rates this run, None if the run's test differs from the target's definition (shown
    without a rating), False if it does not concern this run."""
    if t["test"] != run_type:
        return False
    if t["id"] in ("P1", "P2", "P3") and not 40 <= abs(params.get("r1", 0) - params.get("r0", 0)) <= 60:
        return None
    return True


def why_not(t):
    """Why a step run is shown without a rating: P1-P3 are defined for a 50 mm step."""
    return "target defined at a 50 mm step"


def passes(t, v):
    """True if v meets the target's limit, False if not, None without a value."""
    if v is None:
        return None
    return v <= t["limit"] if t["cmp"] == "<=" else v >= t["limit"]


def rate_run(run_type, params, metrics, margins):
    """[(target, value, verdict)] for the targets that concern this run; verdict True/False, or None if not rated."""
    out = []
    for t in TARGETS:
        if t["test"] == "model":
            v = target_value(t, margins)
            out.append((t, v, passes(t, v)))
            continue
        a = applies(t, run_type, params)
        if a is False:
            continue
        v = target_value(t, metrics)
        out.append((t, v, passes(t, v) if a else None))
    return out
