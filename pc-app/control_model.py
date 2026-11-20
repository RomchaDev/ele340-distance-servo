"""Controller design from the step-test results: plant K e^(-tau s)/s -> SIMC (Skogestad) gains and variants,
stability margins, a pole-placement comparison and a simulation of the loop as the firmware runs it.

    python control_model.py                          newest run folder in data/step/, runs at >= 100 mm/s
    python control_model.py --runs data/step/2026-11-19 --min-speed 100
    python control_model.py --K 1.017 --tau 0.048 --tau-std 0.014     values by hand
    python control_model.py --selftest

Writes control-model.md, variants.json and the figures to data/model/<date>/ (or --out). The procedure that
uses it: docs/control-tuning-procedure.md.
"""
import argparse
import datetime
import glob
import json
import math
import os
import sys

import numpy as np
from scipy.optimize import fsolve

TS = 0.010                  # controller sample time: one PID run per distance frame [s]
U_MAX = 500.0               # firmware speed limit [mm/s] (linmot.h)
A_MAX = 5000.0              # firmware acceleration limit [mm/s^2] (linmot.h)
TF = 0.05                   # D-term measurement filter [s] (Tf > 5 Ts, lecture 10-28)
# Sensor model (from the rig, 2026-11-19): the Sharp sensor takes a new reading every 28.7-47.9 ms (datasheet:
# 38.3 +- 9.6 ms, not synchronised) and holds it, with its own error (held, so it shows as bursts of 3-5 frames);
# each 10 ms frame adds white noise; a slow drift moves the value (std of 0.2 s means 0.6 mm at rest).
SENSOR_PERIOD = (0.0287, 0.0479)        # [s]
READ_NOISE_MM = 2.8                     # error of each sensor reading, held until the next one: closed-loop
                                        # rig runs 2026-11-19 (sensor error std 2.5-3.3 mm while the LinMot moves)
FRAME_NOISE_MM = 0.5                    # white, per frame (ADC, filter)
DRIFT_MM, DRIFT_TC = 0.6, 0.5           # Ornstein-Uhlenbeck drift: std [mm], time constant [s]
# The measured dead time contains the hold's mean age; the simulation models the hold, so its pure delay is
# the measured one minus that age (each frame carries the current held value: no further delay).
HOLD_MEAN = (SENSOR_PERIOD[0] ** 2 + SENSOR_PERIOD[0] * SENSOR_PERIOD[1] + SENSOR_PERIOD[1] ** 2) / (3 * sum(SENSOR_PERIOD))
HERE = os.path.dirname(os.path.abspath(__file__))
# Controller 1 (REG_CONTROLLER = 1): the PID with the predictor of pid_controller.c, its constants and the delays its
# loop still sees: the hold of the output (Ts/2) + the drive's lag (2.5 ms: 0.38 mm at 150 mm/s on the LinMot scope),
# and that + 20 ms (the largest measured deviation of the dead time from its mean) as the largest.
EST = dict(K=1.02, tau=0.048, Tf=0.06, Tv=0.3, ff=True, extrap=True, dead=3.0, vdead=8.0,
           r_rate=400.0, r_acc=3000.0)                     # = pid_controller.c
TAU_RES_DESIGN = TS / 2 + 0.0025
TAU_RES_WORST = TAU_RES_DESIGN + 0.020
COLORS = dict(Fast="#17becf", Calm="#bcbd22", A="#1f77b4", B="#ff7f0e", C="#2ca02c", D="#d62728", E="#9467bd", F="#8c564b", P="#7f7f7f", Pred="#000000")


# ---------------------------------------------------------------- plant from the step runs

def load_runs(folder, min_speed):
    """K and the dead time after the pulses (tau - tau_p) of every run at >= min_speed."""
    rows = []
    for f in sorted(glob.glob(os.path.join(folder, "run-*.json"))):
        d = json.load(open(f))
        fit, cor = d.get("fit"), d.get("corrected")
        if not fit or not cor or "tau_drive" not in cor or d["speed_mm_s"] < min_speed:
            continue
        rows.append({"file": os.path.basename(f), "u": d["speed_mm_s"], "K": fit["K"], "tau": fit["tau"],
                     "tau_p": d["fit_linmot"]["tau_p"], "tau_drive": cor["tau_drive"]})
    if len(rows) < 3:
        sys.exit(f"only {len(rows)} usable runs at >= {min_speed} mm/s in {folder}")
    return rows


def newest_run_folder():
    folders = [f for f in glob.glob(os.path.join(HERE, "data", "step", "*")) if os.path.isdir(f)
               and glob.glob(os.path.join(f, "run-*.json")) and "with-T" not in f]
    if not folders:
        sys.exit("no run folders in data/step/")
    return max(folders, key=os.path.getmtime)


# ---------------------------------------------------------------- controller and loop

def C_of(s, v):
    """Parallel PID as in the firmware: Kp (1 + 1/(Ti s) + Td s/(Tf s + 1)); D on the measurement acts
    like D on the error inside the loop."""
    c = 1.0 + (1.0 / (v["Ti"] * s) if v["Ti"] > 0 else 0.0)
    if v["Td"] > 0:
        c = c + v["Td"] * s / (v.get("Tf", TF) * s + 1.0)
    return v["Kp"] * c


def L_of(w, v, K, tau):
    s = 1j * w
    return C_of(s, v) * K * np.exp(-tau * s) / s


W = np.logspace(-1, 3, 40000)


def margins(v, K, tau):
    """Crossover, phase margin [deg], gain margin, delay margin [s] of L(jw) with dead time tau."""
    l = L_of(W, v, K, tau)
    m, ph = np.abs(l), np.unwrap(np.angle(l))
    i = np.where((m[:-1] >= 1.0) & (m[1:] < 1.0))[0]
    if not len(i):
        return dict(wc=float("nan"), pm=float("nan"), gm=float("nan"), dm=float("nan"))
    i = i[0]
    wc = W[i]
    pm = math.degrees(math.pi + ph[i])
    j = np.where((ph[:-1] > -math.pi) & (ph[1:] <= -math.pi))[0]
    gm = 1.0 / m[j[0]] if len(j) else float("inf")
    return dict(wc=wc, pm=pm, gm=gm, dm=math.radians(pm) / wc if pm > 0 else 0.0)


def pade_poles(v, K, tau):
    """Closed-loop poles with e^(-tau s) ~ (1 - tau s/2)/(1 + tau s/2), PID without its filter."""
    g, Ti, Td = K * v["Kp"], v["Ti"], v["Td"]
    if Ti <= 0:                                     # P (+D): (1 + tau s/2) s + g (1 + Td s)(1 - tau s/2)
        return np.roots([tau / 2 - g * Td * tau / 2, 1 + g * Td - g * tau / 2, g])
    return np.roots([Ti * tau / 2 - g * Ti * Td * tau / 2, Ti + g * Ti * Td - g * Ti * tau / 2,
                     g * Ti - g * tau / 2, g])


def simc(K, tau, Tc_rel=1.0, k1=4.0):
    th = Tc_rel * tau + tau
    return 1.0 / (K * th), k1 * th


def series_to_parallel(Kp, Ti, Td):
    r = Td / Ti
    return Kp * (1 + r), Ti * (1 + r), Td / (1 + r)


def pole_placement(K, tau, a):
    """PID with the three Pade-model closed-loop poles at s = -a; None if no valid solution."""
    def eqs(x):
        Kp, Ti, Td = x
        g = K * Kp
        c3 = Ti * tau / 2 - g * Ti * Td * tau / 2
        c2, c1, c0 = Ti + g * Ti * Td - g * Ti * tau / 2, g * Ti - g * tau / 2, g
        return [c2 / c3 - 3 * a, c1 / c3 - 3 * a * a, c0 / c3 - a ** 3]
    Kp0, Ti0 = simc(K, tau)
    x, _, ier, _ = fsolve(eqs, [Kp0, Ti0, 0.01], full_output=True)
    if ier != 1 or x[0] <= 0 or x[1] <= 0 or x[2] < 0:
        return None
    return dict(Kp=float(x[0]), Ti=float(x[1]), Td=float(x[2]))


def variants(K, tau_d):
    """The candidates of docs/control-design-plan.md 6.2, plus pole placement."""
    v = {}
    Kp, Ti = simc(K, tau_d)
    v["A"] = dict(name="SIMC PI, Tc = tau, k1 = 4 (standard)", Kp=Kp, Ti=Ti, Td=0.0)
    Kp, Ti = simc(K, tau_d, 1.0, 1.44)
    v["B"] = dict(name="SIMC PI, Tc = tau, k1 = 1.44", Kp=Kp, Ti=Ti, Td=0.0)
    Kp, Ti = simc(K, tau_d, 2.0)
    v["C"] = dict(name="SIMC PI, Tc = 2 tau (calm)", Kp=Kp, Ti=Ti, Td=0.0)
    Kp, Ti = simc(K, tau_d, 0.8)
    v["D"] = dict(name="SIMC PI, Tc = 0.8 tau (fastest)", Kp=Kp, Ti=Ti, Td=0.0)
    v["E"] = dict(name="P only, Kp of A", Kp=v["A"]["Kp"], Ti=0.0, Td=0.0)
    Kp, Ti = simc(K, tau_d, 0.6)
    v["Fast"] = dict(name="SIMC PI, Tc = 0.6 tau: faster, small overshoot, more jitter", Kp=Kp, Ti=Ti, Td=0.0)
    Kp, _ = simc(K, tau_d, 3.0)
    v["Calm"] = dict(name="P only, Tc = 3 tau: calm at standstill, no overshoot, lags a moving target",
                     Kp=Kp, Ti=0.0, Td=0.0)
    Kp, Ti, Td = series_to_parallel(v["A"]["Kp"], v["A"]["Ti"], tau_d / 2)
    v["F"] = dict(name="PID: A + Td = tau/2 (series), parallel form", Kp=Kp, Ti=Ti, Td=Td)
    best = None                                     # pole placement: the fastest poles that keep PM >= 40 deg
    for a in np.linspace(0.3 / tau_d, 1.2 / tau_d, 200):
        p = pole_placement(K, tau_d, a)
        if p is None:
            continue
        p.update(Tf=0.0)
        if margins(p, K, tau_d)["pm"] >= 40.0:
            best = (a, p)
    if best:
        a, p = best
        v["P"] = dict(name=f"pole placement PID, triple Pade pole at -{a:.1f} 1/s", Kp=p["Kp"], Ti=p["Ti"],
                      Td=p["Td"], Tf=0.0)
    v["Pred"] = dict(name="PID with predictor, P only (Kp 6)", Kp=6.0, Ti=0.0, Td=0.0, Tf=TF, controller=1)
    for x in v.values():
        x.setdefault("Tf", TF)
        x.setdefault("controller", 0)
    return v


def loop_delays(v, tau_design, tau_worst):
    """The delays for the margins: the plant's for the PID, the residual ones with the predictor (controller 1)."""
    return (TAU_RES_DESIGN, TAU_RES_WORST) if v.get("controller") == 1 else (tau_design, tau_worst)


# ---------------------------------------------------------------- simulation as the firmware runs it

def simulate(K, tau, v, r=lambda t: 650.0, d=lambda t: 0.0, y0=700.0, t_end=3.0, noise=False, seed=0,
             dt=0.001, ts=TS, closed=True, u_open=None, true_distance=False, meas_tc=0.0, est=None):
    """The loop as the firmware runs it. Geometry y = y0 + d - K p; the sensor reads it every 28.7-47.9 ms
    and holds the value; after a pure delay (tau minus the hold's mean age, so that a step test of this model
    gives the measured tau) the control node gets one frame every ts, with frame noise and drift
    if `noise`. The PID (trapezoid integral, conditional integration, D on the filtered
    measurement, output +-U_MAX; docs/control-design-plan.md 3.4) runs on each frame; the LinMot ramps its
    speed at A_MAX. closed=False: open loop with the speed u_open(t) instead of the PID.
    Returns t, measured y (frames, held between them), speed command u; with true_distance the real
    distance y0 + d - K p instead of the measured one."""
    kp, ti, td, tf = v["Kp"], v["Ti"], v["Td"], v.get("Tf", TF) or 1e-9
    if est is None and v.get("controller") == 1:     # the predictor of controller 1
        est = EST
    rng = np.random.default_rng(seed)
    pure = max(0.0, tau - HOLD_MEAN)
    n, nd, nts = int(t_end / dt), int(round(pure / dt)), int(round(ts / dt))
    t = np.arange(n) * dt
    p = np.zeros(n); geo = np.zeros(n); y = np.zeros(n); u_log = np.zeros(n)
    vel = u = ui1 = e1 = ymf1 = 0.0
    reset = True
    yl = y0
    dh = None
    vd = 0.0
    rf = None
    rv = 0.0
    next_read, held = rng.uniform(0, SENSOR_PERIOD[1]), None
    held_log = np.zeros(n)
    drift = rng.normal(0.0, DRIFT_MM) if noise else 0.0
    ym = y0
    for i in range(n):
        geo[i] = y0 + d(t[i]) - K * (p[i - 1] if i else 0.0)
        if held is None or t[i] >= next_read:                  # the Sharp sensor takes a reading
            held = geo[i] + (rng.normal(0.0, READ_NOISE_MM) if noise else 0.0)
            next_read = t[i] + rng.uniform(*SENSOR_PERIOD)
        held_log[i] = held
        if i % nts == 0:                                       # a frame reaches the control node
            if noise:
                drift += -drift * ts / DRIFT_TC + DRIFT_MM * np.sqrt(2 * ts / DRIFT_TC) * rng.normal()
            ym = held_log[i - nd] if i >= nd else held_log[0]
            ym += (drift + rng.normal(0.0, FRAME_NOISE_MM)) if noise else 0.0
        y[i] = ym
        if not closed:                                         # open loop: the PC's speed, applied at once
            u = u_open(t[i])
        elif i % nts == 0:
            if est:                                            # predictor: target estimate from the reading plus
                pn = p[i - 1] if i else 0.0                    # the own (known) motion, smoothed; distance = target - K p now
                kd = int(round(est["tau"] / dt))
                pd = p[i - 1 - kd] if i - 1 - kd >= 0 else 0.0
                draw = ym + est["K"] * pd
                dh_old = draw if dh is None else dh
                dh = draw if dh is None else dh + (draw - dh) * ts / (est["Tf"] + ts)
                if est.get("Tv"):                              # target speed from the estimate, smoothed
                    vd += ((dh - dh_old) / ts - vd) * ts / (est["Tv"] + ts)
                ym_c = dh + (vd * (est["tau"] + est["Tf"]) if est.get("extrap") else 0.0) - est["K"] * pn
            elif meas_tc > 0:                                  # optional low-pass on the measurement (study only)
                yl = ym if i == 0 else yl + (ym - yl) * ts / (meas_tc + ts)
                ym_c = yl
            else:
                ym_c = ym
            rr = r(t[i])
            uff_r = 0.0
            if est and est.get("r_rate"):                     # setpoint profile: moves at r_rate, its speed fed forward
                if rf is None:
                    rf, rv = ym_c, 0.0                         # the profile starts where the distance is
                ar = est.get("r_acc", 1e9)                     # trapezoid: accelerate, cruise, brake in time
                dist = rr - rf
                vmax = min(est["r_rate"], np.sqrt(2 * ar * abs(dist)))
                vwant = np.sign(dist) * vmax
                rv += max(-ar * ts, min(ar * ts, vwant - rv))
                if abs(dist) < abs(rv) * ts:
                    rv = dist / ts
                rf += rv * ts
                uff_r = -rv / est["K"]                         # a smaller setpoint = move towards the target
                rr = rf
            if reset:
                ui1, ymf1, e1, reset = 0.0, ym_c, ym_c - rr, False
            e = ym_c - rr
            sdb = 1.0                                          # deadband scale: 1 = target still, 0 = moving
            if est and est.get("adapt"):
                lo, hi = est["adapt"]
                sdb = min(max((hi - abs(vd)) / (hi - lo), 0.0), 1.0)
            if est and est.get("dead"):                        # no reaction to errors inside the noise
                e = np.sign(e) * max(abs(e) - sdb * est["dead"], 0.0)
            if est and est.get("kp_small"):                   # gentle gain for small errors, full gain beyond e_big
                ks, eb = est["kp_small"], est["e_big"]
                up = ks * e if abs(e) <= eb else np.sign(e) * (ks * eb + kp * (abs(e) - eb))
            else:
                up = kp * e
            a = tf / (tf + ts)
            ymf = a * ymf1 + (1 - a) * ym_c
            ud = kp * td / ts * (ymf - ymf1) if td > 0 else 0.0
            ui = 0.0
            if ti > 0:
                ui = ui1 + kp * ts / ti * (e + e1) / 2
                u_try = up + ui + ud
                if (u_try > U_MAX and e > 0) or (u_try < -U_MAX and e < 0):
                    ui = ui1
                ui = max(-U_MAX, min(U_MAX, ui))
            uff = vd / est["K"] if est and est.get("ff") else 0.0     # follow the target's estimated speed
            if est and est.get("vdead"):                       # study: ignore target speeds inside the noise
                uff = np.sign(uff) * max(abs(uff) - sdb * est["vdead"] / est["K"], 0.0)
            u = max(-U_MAX, min(U_MAX, up + ui + ud + uff + uff_r))
            ui1, e1, ymf1 = ui, e, ymf
        vel += max(-A_MAX * dt, min(A_MAX * dt, u - vel))
        p[i] = (p[i - 1] if i else 0.0) + vel * dt
        u_log[i] = u
    return t, (geo if true_distance else y), u_log


def step_metrics(K, tau, v, step):
    """Setpoint step of `step` mm at t = 0.5 s: overshoot [%], 10-90 % rise [s], settling into the band [s]."""
    t0 = 0.5
    t, y, _ = simulate(K, tau, v, r=lambda t: 700.0 if t < t0 else 700.0 - step, y0=700.0, t_end=4.0)
    m = t >= t0
    t, y = t[m] - t0, y[m]
    frac = (700.0 - y) / step
    band = max(0.05 * step, 1.0)
    out = np.where(np.abs(y - (700.0 - step)) > band)[0]
    i10, i90 = np.argmax(frac >= 0.1), np.argmax(frac >= 0.9)
    return dict(os=100 * max(0.0, frac.max() - 1), rise=t[i90] - t[i10], settle=t[out[-1]] if len(out) else 0.0)


def ramp_error(K, tau, v, vt=100.0):
    """A target moving away at vt mm/s for 1 s, then still."""
    t, y, _ = simulate(K, tau, v, d=lambda t: vt * min(max(t - 0.5, 0.0), 1.0), r=lambda t: 700.0, t_end=3.5)
    return float(np.abs(y - 700.0).max())


def standstill(K, tau, v):
    t, y, u = simulate(K, tau, v, r=lambda t: 700.0, t_end=6.0, noise=True, seed=1)
    m = t > 1.0
    return float(np.std(u[m])), float(np.std(y[m]))


# ---------------------------------------------------------------- report

def design(K, tau_mean, tau_std, tau_max_drive, tau_max_raw, sigma, out):
    tau_d = tau_mean + sigma * tau_std + TS / 2
    V = variants(K, tau_d)
    cases = [("design", tau_d), ("max after pulses", tau_max_drive + TS / 2), ("max raw", tau_max_raw + TS / 2)]
    lines = [f"# Controller design {datetime.date.today()}", "",
             f"Plant K e^(-tau s)/s: K = {K:.3f}; dead time after the pulses {1000 * tau_mean:.1f} ± "
             f"{1000 * tau_std:.1f} ms (mean ± std). Design dead time = mean + {sigma:g} std + Ts/2 = "
             f"**{1000 * tau_d:.1f} ms**. Simulation plant: dead time {1000 * tau_mean:.1f} ms (the hold of the "
             f"controller output is in the simulation itself).", "",
             "| Var | Controller | Kp [1/s] | Ti [s] | Td [ms] | ωc [rad/s] | PM design | GM | DM [ms] | "
             f"PM at {1000 * cases[1][1]:.0f} ms | PM at {1000 * cases[2][1]:.0f} ms |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    res = {}
    for k, v in V.items():
        mg = [margins(v, K, tau) for _, tau in cases] if v.get("controller") != 1 else \
            [margins(v, K, tau) for tau in (TAU_RES_DESIGN, TAU_RES_WORST, TAU_RES_WORST)]
        res[k] = dict(v, margins=mg[0], pm_max_drive=mg[1]["pm"], pm_max_raw=mg[2]["pm"])
        lines.append(f"| {k} | {v['name']} | {v['Kp']:.2f} | {v['Ti']:.3f} | {1000 * v['Td']:.1f} | "
                     f"{mg[0]['wc']:.1f} | {mg[0]['pm']:.1f}° | {mg[0]['gm']:.2f} | {1000 * mg[0]['dm']:.0f} | "
                     f"{mg[1]['pm']:.1f}° | {mg[2]['pm']:.1f}° |")
    lines += ["", f"Simulated (firmware algorithm, speed ±{U_MAX:.0f} mm/s, acceleration {A_MAX:.0f} mm/s², plant dead time = mean):", "",
              "| Var | 10 mm step: overshoot, rise, settling ±1 mm | 50 mm step: overshoot, rise, settling ±5 mm | "
              "target at 100 mm/s: max error | standstill: std of speed cmd, of distance | poles (Padé) |",
              "|---|---|---|---|---|---|"]
    for k, v in V.items():
        s10, s50 = step_metrics(K, tau_mean, v, 10), step_metrics(K, tau_mean, v, 50)
        ru, ry = standstill(K, tau_mean, v)
        poles = pade_poles(v, K, tau_d)
        res[k].update(step10=s10, step50=s50, ramp=ramp_error(K, tau_mean, v), standstill=(ru, ry))
        lines.append(f"| {k} | {s10['os']:.0f} %, {1000 * s10['rise']:.0f} ms, {1000 * s10['settle']:.0f} ms | "
                     f"{s50['os']:.0f} %, {1000 * s50['rise']:.0f} ms, {1000 * s50['settle']:.0f} ms | "
                     f"{res[k]['ramp']:.1f} mm | {ru:.0f} mm/s, {ry:.1f} mm | "
                     + ", ".join(f"{z.real:.1f}{z.imag:+.1f}j" if abs(z.imag) > 1e-6 else f"{z.real:.1f}" for z in poles)
                     + " |")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "control-model.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    json.dump(dict(K=K, tau_mean=tau_mean, tau_std=tau_std, tau_design=tau_d, tau_worst=tau_max_raw + TS / 2,
                   tau_res_design=TAU_RES_DESIGN, tau_res_worst=TAU_RES_WORST,
                   variants={k: {x: v[x] for x in ("name", "Kp", "Ti", "Td", "Tf", "controller")}
                             for k, v in V.items()}),
              open(os.path.join(out, "variants.json"), "w"), indent=1)
    figures(K, tau_d, tau_mean, V, out)
    print("\n".join(lines))
    print(f"\nwritten to {out}")
    return res


def figures(K, tau_d, tau_mean, V, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    w = np.logspace(0, 2.3, 2000)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6.5), sharex=True)
    for k in ("A", "C", "D", "F", "P"):
        if k not in V:
            continue
        l = L_of(w, V[k], K, tau_d)
        a1.semilogx(w, 20 * np.log10(np.abs(l)), label=f"{k}: {V[k]['name']}", color=COLORS[k])
        a2.semilogx(w, np.degrees(np.unwrap(np.angle(l))), color=COLORS[k])
    a1.axhline(0, color="k", lw=0.8); a2.axhline(-180, color="k", lw=0.8)
    a1.set_ylabel("|L| [dB]"); a2.set_ylabel("∠L [°]"); a2.set_xlabel("ω [rad/s]")
    a1.set_ylim(-30, 30); a2.set_ylim(-300, -90)
    a1.legend(fontsize=7); a1.grid(True, which="both", alpha=0.3); a2.grid(True, which="both", alpha=0.3)
    a1.set_title(f"Open loop L(jω), K = {K:.3f}, τ = {1000 * tau_d:.0f} ms")
    fig.tight_layout(); fig.savefig(os.path.join(out, "bode.png"), dpi=150); plt.close(fig)

    fig, axs = plt.subplots(1, 3, figsize=(13, 4))
    for k in V:
        for ax, step in zip(axs[:2], (10, 50)):
            t, y, _ = simulate(K, tau_mean, V[k], r=lambda t, s=step: 700.0 if t < 0.5 else 700.0 - s, t_end=3.0)
            ax.plot(t - 0.5, 700.0 - y, label=k, color=COLORS[k])
        t, y, _ = simulate(K, tau_mean, V[k], r=lambda t: 700.0, d=lambda t: 100.0 * min(max(t - 0.5, 0.0), 1.0),
                           t_end=3.0)
        axs[2].plot(t - 0.5, y - 700.0, label=k, color=COLORS[k])
    axs[0].set_title("setpoint step 10 mm"); axs[1].set_title("setpoint step 50 mm")
    axs[2].set_title("target moving away at 100 mm/s for 1 s: error")
    for ax in axs:
        ax.set_xlabel("t [s]"); ax.grid(alpha=0.3); ax.set_xlim(-0.2, 2.5)
    axs[0].set_ylabel("distance change [mm]"); axs[0].legend(fontsize=7, ncol=2)
    fig.tight_layout(); fig.savefig(os.path.join(out, "simulation.png"), dpi=150); plt.close(fig)


def selftest():
    Kp, Ti = simc(1.0, 0.5)
    assert abs(Kp - 1.0) < 1e-12 and abs(Ti - 4.0) < 1e-12, (Kp, Ti)          # lecture example, k1 = 4
    assert abs(simc(1.0, 0.5, 1.0, 1.44)[1] - 1.44) < 1e-12                   # ... and k1 = 1.44
    Kp, Ti = simc(1.0, 0.06)
    m = margins(dict(Kp=Kp, Ti=Ti, Td=0.0), 1.0, 0.06)
    assert abs(m["pm"] - 46.9) < 0.2 and abs(m["gm"] - 2.96) < 0.03, m       # SIMC standard: 47 deg, 2.96
    m = margins(dict(Kp=Kp, Ti=0.0, Td=0.0), 1.0, 0.06)
    assert abs(m["pm"] - 61.4) < 0.2, m                                       # P only
    t, y, _ = simulate(1.0, 0.06, dict(Kp=Kp, Ti=0.0, Td=0.0), r=lambda t: 700.0,
                       d=lambda t: 100.0 * t, t_end=3.0)
    assert abs((y[-1] - 700.0) - 100.0 / Kp) < 0.5, y[-1]                     # P: ramp lag v/(K Kp)
    print("selftest passed")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", help="folder with run-*.json from step_app.py (default: the newest)")
    ap.add_argument("--min-speed", type=float, default=100.0, help="use runs at >= this speed [mm/s]")
    ap.add_argument("--K", type=float); ap.add_argument("--tau", type=float, help="dead time after the pulses [s]")
    ap.add_argument("--tau-std", type=float, default=0.0); ap.add_argument("--tau-max-raw", type=float)
    ap.add_argument("--sigma", type=float, default=1.0, help="design dead time = mean + sigma * std + Ts/2")
    ap.add_argument("--out", help="output folder (default data/model/<date>)")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        selftest(); sys.exit()
    if a.K and a.tau:
        K, tm, ts_, tmax_d, tmax_r = a.K, a.tau, a.tau_std, a.tau + 2 * a.tau_std, a.tau_max_raw or a.tau + 0.05
    else:
        folder = a.runs or newest_run_folder()
        rows = load_runs(folder, a.min_speed)
        K = float(np.mean([r["K"] for r in rows]))
        d = np.array([r["tau_drive"] for r in rows])
        tm, ts_, tmax_d = float(d.mean()), float(d.std(ddof=1)), float(d.max())
        tmax_r = float(max(r["tau"] for r in rows))
        print(f"{len(rows)} runs from {folder} at >= {a.min_speed:g} mm/s: K {K:.3f} ± "
              f"{np.std([r['K'] for r in rows], ddof=1):.3f}, after the pulses {1000 * tm:.1f} ± {1000 * ts_:.1f} ms "
              f"(max {1000 * tmax_d:.1f}), max raw tau {1000 * tmax_r:.1f} ms\n")
    out = a.out or os.path.join(HERE, "data", "model", str(datetime.date.today()))
    design(K, tm, ts_, tmax_d, tmax_r, a.sigma, out)
