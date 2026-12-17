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
# Controller 1 (REG_CONTROLLER = 1): the PID with the predictor of predictor.c, its constants and the delays its
# loop still sees: the hold of the output (Ts/2) + the drive's lag (2.5 ms: 0.38 mm at 150 mm/s on the LinMot scope),
# and that + 20 ms (the largest measured deviation of the dead time from its mean) as the largest.
EST = dict(K=1.00, tau=0.070, ff=True, dead=3.0, vdead=8.0, r_rate=400.0, r_acc=3000.0,
           kalman=dict(n=7, sigma_a=300.0, r_scale=4.0, gate=3.0, adapt=(1.0, 15.0), vcap=30.0),
           dead_q=0.5, vdead_q=1.0, kp_small=0.5, soft_still=True, e_big=10.0, e_fast=20.0, kp_fast=2.0, c_acc=1000.0,
           c_acc_v=60.0)  # = predictor.c + kalman2_filter.c
# Controller 2 (comparison chain, stage 1): the plain PID on the low-passed reading with the predictor's shaping
# (no speed estimate: half gain at every small error), no predictor, no setpoint profile.
SHAPE = dict(plain=True, dead=3.0, dead_q=0.5, kp_small=0.5, e_big=10.0, e_fast=20.0, kp_fast=2.0, c_acc=1000.0,
             c_acc_v=60.0)
# Controller 3 (stage 2): as 2, on the Kalman filter's estimate instead of the low-pass (no Smith, no projection,
# no feed-forward).
KAL_ONLY = dict({k: v for k, v in SHAPE.items() if k != "plain"}, dead_r=True, K=1.00, tau=0.070, smith=False,
                proj=False)
# Stage 3: + Smith (the own travel the reading does not show yet): controller 4 on the Kalman estimate, 5 on the
# low-passed reading (the delayed own position through the same low-pass).
KAL_SMITH = dict(KAL_ONLY, smith=True)
KAL_SMITH_PROF = dict(KAL_SMITH, r_rate=400.0, r_acc=3000.0)   # controller 7: the flagship without the prediction
LP_SMITH = dict(SHAPE, smith=True, K=1.00, n_delay=7)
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
    """Parallel PID as in the firmware; D on the measurement acts like D on the error inside the loop. Plain PID
    (controller 0): on the reading through the low-pass Tf, Kp (1 + 1/(Ti s) + Td s)/(Tf s + 1). Predictor
    (controller 1): Kp (1 + 1/(Ti s) + Td s/(Tf s + 1)), its distance being smoothed by the filter."""
    c = 1.0 + (1.0 / (v["Ti"] * s) if v["Ti"] > 0 else 0.0)
    if v.get("controller", 0) in (1, 3, 4, 6, 7, 8, 9):  # on the Kalman estimate: no low-pass
        if v["Td"] > 0:
            c = c + v["Td"] * s / (v.get("Tf", TF) * s + 1.0)
        return v["Kp"] * c
    return v["Kp"] * (c + v["Td"] * s) / (v.get("Tf", TF) * s + 1.0)


def L_of(w, v, K, tau):
    """Open-loop frequency response L(jw) = C(jw) P(jw). Plant P = K e^(-tau s)/s: the speed command integrates to
    the platform position (1/s), K converts it to distance, e^(-tau s) is the dead time of the reading."""
    s = 1j * w
    return C_of(s, v) * K * np.exp(-tau * s) / s


W = np.logspace(-1, 3, 40000)                       # frequency grid 0.1-1000 rad/s for margins and peaks


def margins(v, K, tau):
    """Crossover, phase margin [deg], gain margin, delay margin [s] of L(jw) with dead time tau."""
    l = L_of(W, v, K, tau)
    m, ph = np.abs(l), np.unwrap(np.angle(l))         # unwrap: the dead time turns the phase past -180 deg many times
    # crossover wc: the first frequency where |L| falls below 1; the phase margin is how far the phase there is
    # from -180 deg (0 deg = the loop oscillates)
    i = np.where((m[:-1] >= 1.0) & (m[1:] < 1.0))[0]
    if not len(i):
        return dict(wc=float("nan"), pm=float("nan"), gm=float("nan"), dm=float("nan"))
    i = i[0]
    wc = W[i]
    pm = math.degrees(math.pi + ph[i])
    # gain margin: where the phase reaches -180 deg, by how much the gain could grow before |L| = 1 there
    j = np.where((ph[:-1] > -math.pi) & (ph[1:] <= -math.pi))[0]
    gm = 1.0 / m[j[0]] if len(j) else float("inf")
    # delay margin: extra dead time that would use up the phase margin at wc (an extra delay dt costs wc*dt rad)
    return dict(wc=wc, pm=pm, gm=gm, dm=math.radians(pm) / wc if pm > 0 else 0.0)


SMITH = (1, 4, 5, 6, 7, 9)                          # controllers with the Smith part


def target_peak(v, K, tau):
    """P6c: the worst amplification of target motion, max over frequency of |distance error / target motion|, at the
    nominal gain. Plain loop: the sensitivity 1/|1 + L| with the full dead time. With the Smith part the own motion's
    delay is out of the loop but the target's is not: |1 - T0 e^(-tau s)|, T0 = C P0 / (1 + C P0), P0 = K/s."""
    s = 1j * W
    c = C_of(s, v)
    if v.get("controller", 0) in SMITH:
        # with the Smith part the controller acts on the delay-free plant K/s: t0 is how that loop follows a target
        # change; the platform's correction comes tau after the target moved, so the remaining error is 1 - t0 e^(-tau s)
        t0 = c * K / s / (1 + c * K / s)
        return float(np.max(np.abs(1 - t0 * np.exp(-tau * s))))
    return float(np.max(1 / np.abs(1 + L_of(W, v, K, tau))))


def pade_poles(v, K, tau):
    """Closed-loop poles with e^(-tau s) ~ (1 - tau s/2)/(1 + tau s/2), PID without its filter."""
    # characteristic equation 1 + C P = 0 with the Pade delay, multiplied out to a polynomial in s; np.roots gives the
    # poles (all with negative real part = stable; complex pairs = oscillating). g = loop gain K Kp
    g, Ti, Td = K * v["Kp"], v["Ti"], v["Td"]
    if Ti <= 0:                                     # P (+D): (1 + tau s/2) s + g (1 + Td s)(1 - tau s/2)
        return np.roots([tau / 2 - g * Td * tau / 2, 1 + g * Td - g * tau / 2, g])
    return np.roots([Ti * tau / 2 - g * Ti * Td * tau / 2, Ti + g * Ti * Td - g * Ti * tau / 2,
                     g * Ti - g * tau / 2, g])


def simc(K, tau, Tc_rel=1.0, k1=4.0):
    """SIMC (Skogestad) PI for an integrating plant K e^(-tau s)/s: Kp = 1/(K (Tc + tau)), Ti = k1 (Tc + tau).
    Tc = Tc_rel x tau is the desired closed-loop time constant (larger = calmer, smaller = faster, less margin);
    k1 = 4 is the standard integral time, a smaller k1 removes a disturbance faster but overshoots more."""
    th = Tc_rel * tau + tau
    return 1.0 / (K * th), k1 * th


def series_to_parallel(Kp, Ti, Td):
    """SIMC gives the series PID Kp (1 + 1/(Ti s)) (1 + Td s); the firmware runs the parallel form
    Kp (1 + 1/(Ti s) + Td s). Multiplying out gives the parallel gains."""
    r = Td / Ti
    return Kp * (1 + r), Ti * (1 + r), Td / (1 + r)


def pole_placement(K, tau, a):
    """PID with the three Pade-model closed-loop poles at s = -a; None if no valid solution."""
    def eqs(x):
        Kp, Ti, Td = x
        g = K * Kp
        c3 = Ti * tau / 2 - g * Ti * Td * tau / 2
        c2, c1, c0 = Ti + g * Ti * Td - g * Ti * tau / 2, g * Ti - g * tau / 2, g
        # the normalised characteristic polynomial must equal (s + a)^3 = s^3 + 3a s^2 + 3a^2 s + a^3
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
    v["Pred"] = dict(name="PID with predictor, P only (Kp 6)", Kp=6.0, Ti=0.0, Td=0.0, Tf=TF, controller=1,
                     sigma_a=EST["kalman"]["sigma_a"])
    for x in v.values():
        x.setdefault("Tf", TF)
        x.setdefault("controller", 0)
    return v


def loop_delays(v, tau_design, tau_worst):
    """The delays for the margins: the plant's for the PID, the residual ones with the predictor (controller 1)."""
    return (TAU_RES_DESIGN, TAU_RES_WORST) if v.get("controller") == 1 else (tau_design, tau_worst)


# ---------------------------------------------------------------- simulation as the firmware runs it

# Sensor noise for the Kalman filter's R: one standard deviation per reading against the distance (Artem's
# table from the calibration dwells), times a scale for the sensor's hold (one reading spans ~4 frames).
KAL_NOISE_D = (200.0, 400.0, 600.0, 800.0, 1000.0, 1200.0)
KAL_NOISE_S = (0.5, 1.0, 2.5, 6.0, 10.0, 18.0)


def _kal_r(d, kal):
    s = float(np.interp(d, KAL_NOISE_D, KAL_NOISE_S)) * kal["r_scale"]
    return s * s


def sensor_step_mm(d):
    """The sensor's output holds a level until the distance has changed by about this much, then jumps
    (fixed target, rig 2026-11-24: ~7 mm at 450 mm, ~15 mm at 700 mm, ~20 mm at 850 mm; a constant voltage step on
    a curve whose slope falls with d^2)."""
    return 6.0 * (d / 450.0) ** 2



def simulate(K, tau, v, r=lambda t: 650.0, d=lambda t: 0.0, y0=700.0, t_end=3.0, noise=False, seed=0,
             dt=0.001, ts=TS, closed=True, u_open=None, true_distance=False, meas_tc=0.0, est=None, steps=False):
    """The loop as the firmware runs it. Geometry y = y0 + d - K p; the sensor reads it every 28.7-47.9 ms
    and holds the value; after a pure delay (tau minus the hold's mean age, so that a step test of this model
    gives the measured tau) the control node gets one frame every ts, with frame noise and drift
    if `noise`. The PID (trapezoid integral, conditional integration, D on the filtered
    measurement, output +-U_MAX; docs/control-design-plan.md 3.4) runs on each frame; the LinMot ramps its
    speed at A_MAX. closed=False: open loop with the speed u_open(t) instead of the PID.
    Returns t, measured y (frames, held between them), speed command u; with true_distance the real
    distance y0 + d - K p instead of the measured one."""
    kp, ti, td, tf = v["Kp"], v["Ti"], v["Td"], v.get("Tf", TF) or 1e-9
    lp = (est is None and v.get("controller", 0) != 1) or bool(est and est.get("plain"))   # on the low-passed reading
    if lp and meas_tc <= 0:
        meas_tc = tf
    if est is not None:
        est = dict(est)                                  # per-run state (study options keep some)
    if est is None and v.get("controller") == 2:
        est = dict(SHAPE)
    if est is None and v.get("controller") == 7:
        est = dict(KAL_SMITH_PROF, kalman=dict(EST["kalman"], sigma_a=v.get("sigma_a") or EST["kalman"]["sigma_a"]))
    if est is None and v.get("controller") == 4:
        est = dict(KAL_SMITH, kalman=dict(EST["kalman"], sigma_a=v.get("sigma_a") or EST["kalman"]["sigma_a"]))
    if est is None and v.get("controller") == 5:
        est = dict(LP_SMITH)
    if est is None and v.get("controller") == 3:
        est = dict(KAL_ONLY, kalman=dict(EST["kalman"], sigma_a=v.get("sigma_a") or EST["kalman"]["sigma_a"]))
    if est is None and v.get("controller") in (1, 6, 8, 9):   # the predictor of controller 1, with the run's sigmaA
        est = dict(EST, kalman=dict(EST["kalman"], sigma_a=v.get("sigma_a") or EST["kalman"]["sigma_a"]))
        if v.get("controller") == 8:                     # without the Smith part
            est["smith"] = False
        if v.get("controller") == 9:                     # the braking curve instead of the double gain
            est["kp_fast"], est["cap"] = 1.0, (0.103, A_MAX, 5.0)
        if v.get("controller") == 6:                     # stage 4: without the setpoint profile
            est["r_rate"] = 0.0
    rng = np.random.default_rng(seed)
    # the measured tau already contains the mean age of the sensor's held reading; the hold is simulated
    # separately below, so only the rest is a pure delay
    pure = max(0.0, tau - HOLD_MEAN)
    # n: 1 ms simulation steps; nd: the pure delay in steps; nts: steps per 10 ms frame (one controller run)
    n, nd, nts = int(t_end / dt), int(round(pure / dt)), int(round(ts / dt))
    t = np.arange(n) * dt
    p = np.zeros(n); geo = np.zeros(n); y = np.zeros(n); u_log = np.zeros(n)
    vel = u = ui1 = e1 = ymf1 = 0.0
    reset = True
    yl = y0
    dh = None
    vd = 0.0
    hist, pl = [], None                                  # controller 5: own positions per frame, delayed and filtered
    kf = dict(d=None, p_prev=0.0)
    rf = None
    rv = 0.0
    next_read, held = rng.uniform(0, SENSOR_PERIOD[1]), None
    held_log = np.zeros(n)
    drift = rng.normal(0.0, DRIFT_MM) if noise else 0.0
    ym = y0
    # One pass = 1 ms: true distance -> Sharp reading (held) -> frame to the control node (every 10 ms, delayed)
    # -> controller (on each frame) -> LinMot speed ramp -> platform position.
    for i in range(n):
        # true distance: the target's own motion d(t) adds to it, the platform travel p takes K p away
        geo[i] = y0 + d(t[i]) - K * (p[i - 1] if i else 0.0)
        if held is None or t[i] >= next_read:                  # the Sharp sensor takes a reading
            cand = geo[i] + (rng.normal(0.0, READ_NOISE_MM) if noise else 0.0)
            if not steps or held is None or abs(cand - held) > sensor_step_mm(geo[i]):   # steps: the output holds
                held = cand
            next_read = t[i] + rng.uniform(*SENSOR_PERIOD)
        held_log[i] = held
        if i % nts == 0:                                       # a frame reaches the control node
            if noise:
                drift += -drift * ts / DRIFT_TC + DRIFT_MM * np.sqrt(2 * ts / DRIFT_TC) * rng.normal()
            ym = held_log[i - nd] if i >= nd else held_log[0]       # the held reading from `pure` ago
            ym += (drift + rng.normal(0.0, FRAME_NOISE_MM)) if noise else 0.0
        y[i] = ym
        if not closed:                                         # open loop: the PC's speed, applied at once
            u = u_open(t[i])
        elif i % nts == 0:
            if est and est.get("kalman"):                      # two-state Kalman (distance as the sensor sees it,
                kal = est["kalman"]                            # target speed), projected to now
                pn = p[i - 1] if i else 0.0
                travel = pn - kf["p_prev"]; kf["p_prev"] = pn
                N = kal["n"]
                if kf["d"] is None:
                    kf.update(d=ym, v=0.0, p11=_kal_r(ym, kal), p12=0.0, p22=200.0 ** 2, ring=[0.0] * (N + 1), head=0)
                else:
                    kf["ring"][kf["head"]] = travel
                    kf["head"] = (kf["head"] + 1) % (N + 1)
                    shown = kf["ring"][kf["head"]]             # own travel in the frame N frames ago (= now in the reading)
                    s2 = kal["sigma_a"] ** 2                   # sigma_A: how hard the target may accelerate unseen
                    if kal.get("adapt") and abs(kf.get("nu", 0.0)) > kal["adapt"][0]:   # maneuver: the recent
                        s2 *= kal["adapt"][1] ** 2             # innovations stay on one side, so raise sigmaA
                    # Q: what a random target acceleration of std sigma_A does to distance and speed in one frame
                    q11, q12, q22 = s2 * ts ** 4 / 4, s2 * ts ** 3 / 2, s2 * ts ** 2
                    # predict: the target moved by v ts, the platform's travel (as the reading shows it) closed the gap
                    dp = kf["d"] + ts * kf["v"] - est["K"] * shown
                    vp = kf["v"]
                    # P: the uncertainty of the prediction (A P A^T + Q, written out for the 2x2 case)
                    p11 = kf["p11"] + 2 * ts * kf["p12"] + ts * ts * kf["p22"] + q11
                    p12 = kf["p12"] + ts * kf["p22"] + q12
                    p22 = kf["p22"] + q22
                    # Kalman gains: share of the surprise ek = reading - prediction taken into d and into v; a noisy
                    # reading (large R) or a confident prediction (small p11) gives small gains
                    sk = p11 + _kal_r(dp, kal)
                    kd_, kv_ = p11 / sk, p12 / sk
                    ek = ym - dp
                    if kal.get("gate"):                        # clamp the innovation to gate x its std (glitches)
                        g = kal["gate"] * np.sqrt(sk)
                        ek = max(-g, min(g, ek))
                    if kal.get("adapt"):                       # normalised innovation, averaged over ~3 frames
                        al = kal["adapt"][2] if len(kal["adapt"]) > 2 else 0.3
                        kf["nu"] = kf.get("nu", 0.0) + al * (ek / np.sqrt(sk) - kf.get("nu", 0.0))
                    kf.update(d=dp + kd_ * ek, v=vp + kv_ * ek, p11=(1 - kd_) * p11, p12=(1 - kd_) * p12,
                              p22=p22 - kv_ * p12)
                unseen = (sum(kf["ring"]) - kf["ring"][kf["head"]]) if "ring" in kf else 0.0   # = Kalman2_Unseen()
                vd = kf["v"]
                vd = kf["v"]
                if kal.get("vcap"):                            # the target's speed is followed blindly up to vcap
                    vd = max(-kal["vcap"], min(kal["vcap"], vd))
                # the distance the controller acts on = predictor.c and smith.c: the estimate at the reading's time,
                # + the target's travel during the dead time (projection), - the own travel not yet seen (Smith)
                ym_c = (kf["d"] + (vd * est["tau"] if est.get("proj", True) else 0.0)
                        - (est["K"] * unseen if est.get("smith", True) else 0.0))
            elif est and est.get("plain"):                     # controller 2: the low-passed reading, shaped below
                yl = ym if i == 0 else yl + (ym - yl) * ts / (meas_tc + ts)
                ym_c = yl
                if est.get("smith"):                           # controller 5: + the own travel not yet seen, the
                    pn = p[i - 1] if i else 0.0                # delayed position through the same low-pass
                    hist.append(pn)
                    pdl = hist[-1 - est["n_delay"]] if len(hist) > est["n_delay"] else hist[0]
                    pl = pdl if pl is None else pl + (pdl - pl) * ts / (meas_tc + ts)
                    ym_c = yl - est["K"] * (pn - pl)
            elif est:                                          # older predictor (study only, not in the firmware):
                                                               # target estimate from the reading plus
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
            if est and est.get("r_rate"):                     # setpoint profile (= setpoint_profile.c): moves at r_rate, its speed fed forward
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
            e_raw = e
            sdb = 1.0                                          # deadband scale: 1 = target still, 0 = moving
                                                               # (study option; the firmware controllers keep 1)
            if est and est.get("adapt"):
                lo, hi = est["adapt"]
                sdb = min(max((hi - abs(vd)) / (hi - lo), 0.0), 1.0)
            if est and est.get("dead"):                        # no reaction to errors inside the noise
                dz = max(est["dead"], est.get("dead_q", 0.0) *
                         sensor_step_mm(rr if est.get("plain") or est.get("dead_r") else ym_c))   # half a step
                e = np.sign(e) * max(abs(e) - sdb * dz, 0.0)
            # gain shaping (= Pid_Step in pid.c): the pieces join without steps, so the command never jumps
            if est and est.get("kp_small"):                   # kp_small x Kp for small errors, Kp beyond e_big,
                ks, eb = est["kp_small"] * kp, est["e_big"]   # kp_fast x Kp beyond e_fast
                if est.get("soft_still") and abs(vd) > max(est["vdead"], est.get("vdead_q", 0.0) * sensor_step_mm(ym_c)):
                    ks = kp                                    # the target moves: full gain (no extra lag)
                up = ks * e if abs(e) <= eb else np.sign(e) * (ks * eb + kp * (abs(e) - eb))
                if est.get("e_fast") and abs(e) > est["e_fast"]:
                    up += np.sign(e) * (est["kp_fast"] - 1.0) * kp * (abs(e) - est["e_fast"])
            else:
                up = kp * e
            a = tf / (tf + ts)
            ymf = ym_c if lp else a * ymf1 + (1 - a) * ym_c    # plain PID: ym_c is already low-passed
            ud = kp * td / ts * (ymf - ymf1) if td > 0 else 0.0
            ui = 0.0
            if ti > 0:                                         # I part (trapezoid); not in the flagship (Ti = 0)
                ui = ui1 + kp * ts / ti * (e + e1) / 2
                # anti-windup: while the output is saturated in the error's direction, the integral is frozen
                u_try = up + ui + ud
                if (u_try > U_MAX and e > 0) or (u_try < -U_MAX and e < 0):
                    ui = ui1
                ui = max(-U_MAX, min(U_MAX, ui))
            uff = vd / est["K"] if est and est.get("ff") else 0.0     # feedforward (= predictor.c): follow the target's estimated speed
            if est and est.get("vdead"):                       # study: ignore target speeds inside the noise
                vz = max(est["vdead"], est.get("vdead_q", 0.0) * sensor_step_mm(ym_c))   # one step per second
                uff = np.sign(uff) * max(abs(uff) - sdb * vz / est["K"], 0.0)
            if est and est.get("cap"):                         # controller 9: the stop-safe speed (braking curve)
                th, am, ep = est["cap"]
                lim = am * (np.sqrt(th * th + 2 * (abs(e_raw) + ep) / (est["K"] * am)) - th)
                if abs(up + uff) > lim:
                    up = np.sign(up + uff) * lim - uff
            if est and est.get("c_acc"):                       # slew (= Slew_Step in pid.c): a small correction changes speed gently
                cl = est.get("_c", 0.0); c = up + uff
                if abs(c) < est.get("c_acc_v", 1e9):           # a large one: the LinMot's ramp only
                    c = max(cl - est["c_acc"] * ts, min(cl + est["c_acc"] * ts, c))
                est["_c"] = c
                up, uff = c, 0.0
            u = max(-U_MAX, min(U_MAX, up + ui + ud + uff + uff_r))
            ui1, e1, ymf1 = ui, e, ymf
        vel += max(-A_MAX * dt, min(A_MAX * dt, u - vel))      # LinMot_Update: the speed follows u at most A_MAX
        p[i] = (p[i - 1] if i else 0.0) + vel * dt
        u_log[i] = u
    return t, (geo if true_distance else y), u_log


def step_metrics(K, tau, v, step):
    """Setpoint step of `step` mm at t = 0.5 s: overshoot [%], 10-90 % rise [s], settling into the band [s].
    A simpler criterion for the design table (no noise, band = 5 % of the step, at least 1 mm); the rig runs and the
    app are rated by pid_metrics.step_metrics."""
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
    # design dead time: the mean, + sigma standard deviations for the spread, + Ts/2 for the output being held for one
    # sample (a zero-order hold acts like a delay of half a sample)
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
                   variants={k: {x: v[x] for x in ("name", "Kp", "Ti", "Td", "Tf", "controller", "sigma_a") if x in v}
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
    m = margins(dict(Kp=Kp, Ti=Ti, Td=0.0, Tf=1e-9), 1.0, 0.06)                  # the textbook loop: no low-pass
    assert abs(m["pm"] - 46.9) < 0.2 and abs(m["gm"] - 2.96) < 0.03, m       # SIMC standard: 47 deg, 2.96
    m = margins(dict(Kp=Kp, Ti=0.0, Td=0.0, Tf=1e-9), 1.0, 0.06)
    assert abs(m["pm"] - 61.4) < 0.2, m                                       # P only
    t, y, _ = simulate(1.0, 0.06, dict(Kp=Kp, Ti=0.0, Td=0.0), r=lambda t: 700.0,
                       d=lambda t: 100.0 * t, t_end=3.0)
    assert abs((y[-1] - 700.0) - 100.0 / Kp) < 0.5, y[-1]                     # P: ramp lag v/(K Kp)
    print("selftest passed")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", help="folder with run-*.json (pid_app.py, Step response; default: the newest)")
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
