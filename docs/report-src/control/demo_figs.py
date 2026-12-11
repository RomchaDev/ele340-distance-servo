"""The three demonstration controllers, each at its best gain (rig Measure sessions of 2026-12-11 at 500 mm, fixed
target, plus a simulation of a moving target):
    ctrl-demo-steps.png  the 500 -> 450 mm setpoint step (distance from the slider's travel)
    ctrl-demo-track.png  simulated: the target moves away at 30 and 100 mm/s for 3 s; the real error
    ctrl-demo-hand.png   rig hand tests, without Kalman and the flagship: the target and the slider, and the lag
                         behind the target by its speed"""
import csv
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = r"C:/personal/ele340-distance-servo"
sys.path.insert(0, os.path.join(ROOT, "pc-app"))
import control_model as cm                                    # noqa: E402

SRC = os.path.join(ROOT, "pc-app/data/operate/2026-12-11")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
K = 1.08
INK, RD, G, OR, GR = "#15305c", "#c0392b", "#6b6b6b", "#d35400", "#2e8b3e"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 13, "axes.edgecolor": G,
                     "axes.labelcolor": "#222222", "xtick.color": "#222222", "ytick.color": "#222222"})
# (controller, gains, label, colour, line style, Measure session)
PRESETS = [(2, dict(Kp=4.0, Tf=0.02), "Without Kalman: PID with shaping, low-pass 20 ms (Kp 4)", OR, "-",
            "session-15-11-20.csv"),
           (8, dict(Kp=3.0), "Without Smith: Kalman predictor (Kp 3)", RD, "-", "session-15-10-31.csv"),
           (1, dict(Kp=8.0), "Flagship: Kalman + Smith + prediction (Kp 8)", INK, "-", "session-15-11-45.csv")]
EXTRA = (8, dict(Kp=7.0), "Without Smith at Kp 7", RD, ":", "session-15-06-56.csv")


def load(f):
    rows = list(csv.DictReader(open(os.path.join(SRC, f))))
    return np.array([[float(r["t_s"]), float(r["setpoint_mm"]), float(r["distance_mm"]) if r["distance_mm"] else np.nan,
                      float(r["linmot_mm"]), float(r["speed_cmd_mm_s"])] for r in rows])


fig, ax = plt.subplots(figsize=(10, 5.2))
for c, g, label, colour, ls, f in PRESETS + [EXTRA]:
    a = load(f)
    t = a[:, 0]
    k = int(np.flatnonzero(np.diff(a[:, 1]) != 0)[0] + 1)     # the first change: 500 -> 450 mm
    ts = t[k]
    before = a[(t >= ts - 0.5) & (t < ts) & np.isfinite(a[:, 2]), 2]
    w = (t >= ts - 0.3) & (t <= ts + 2.0)
    y = np.median(before) - K * (a[w, 3] - a[k, 3])           # distance from the own travel (fixed target)
    ax.plot(t[w] - ts, y, color=colour, ls=ls, lw=2 if ls == "-" else 1.5, label=label)
ax.axhline(450, color=G, ls="--", lw=1)
ax.axhspan(445, 455, color=GR, alpha=0.12, lw=0)
ax.set_xlabel("time after the setpoint step [s]")
ax.set_ylabel("distance [mm]")
ax.grid(alpha=0.3)
ax.legend(loc="upper right", fontsize=11)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "ctrl-demo-steps.png"), dpi=200)

# moving target, simulated as the app's P4 (control_model.simulate with the sensor's noise and output steps)
TAU = 0.048                                                   # the step test's mean dead time (data/model)
fig, axs = plt.subplots(1, 2, figsize=(11, 5.2), sharey=True)
for axx, vt in zip(axs, (30.0, 100.0)):
    for c, g, label, colour, ls, _ in PRESETS:
        v = {"Kp": g["Kp"], "Ti": 0.0, "Td": 0.0, "Tf": g.get("Tf", 0.05), "controller": c, "sigma_a": 300.0}
        t, y, _ = cm.simulate(K, TAU, v, r=lambda t: 500.0, d=lambda t, vt=vt: vt * min(max(t - 0.5, 0.0), 3.0),
                              y0=500.0, t_end=4.5, noise=True, seed=0, true_distance=True, steps=True)
        axx.plot(t - 0.5, y - 500.0, color=colour, lw=1.6, label=label)
    axx.axvspan(0, 3, color=G, alpha=0.06, lw=0)
    axx.set_title(f"target moving away at {vt:.0f} mm/s for 3 s", fontsize=12, loc="left")
    axx.set_xlabel("time [s]")
    axx.grid(alpha=0.3)
axs[0].set_ylabel("distance minus 500 mm (real) [mm]")
h, l = axs[0].get_legend_handles_labels()
fig.legend(h, l, loc="lower center", ncol=1, fontsize=11, frameon=False)
fig.tight_layout(rect=(0, 0.2, 1, 1))
fig.savefig(os.path.join(OUT, "ctrl-demo-track.png"), dpi=200)

# hand tests (same pattern: still, slow steady moves ~30 mm/s, medium ~100 mm/s, fast stops)
HAND = [("session-15-15-13.csv", "Without Kalman (Kp 4)", OR), ("session-15-17-27.csv", "Flagship (Kp 8)", INK)]
BINS = [(15, 50), (50, 100), (100, 200), (200, 400)]
N = 7                                                         # dead time in samples


def hand(f):
    a = load(f)
    t, r, y, p = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    n = len(t)
    target = np.full(n, np.nan)
    target[:-N] = y[N:] + K * p[:-N]                          # the target's position, from the reading 70 ms later
    ts = np.full(n, np.nan)
    ts[7:-7] = np.nanmedian(np.lib.stride_tricks.sliding_window_view(target, 15), axis=1)
    v = np.full(n, np.nan)
    v[10:-10] = (ts[20:] - ts[:-20]) / (t[20:] - t[:-20])
    slider = r + K * p                                        # the target position the slider follows
    lag = (ts - slider) * np.sign(v)
    ok = (p > 1) & (p < 204) & np.isfinite(lag)
    med = [float(np.median(lag[ok & (np.abs(v) >= lo) & (np.abs(v) < hi)])) for lo, hi in BINS]
    return t, ts, slider, med


fig = plt.figure(figsize=(11, 8.5))
gs = fig.add_gridspec(3, 1, height_ratios=(1, 1, 1.1))
meds = []
for i, (f, label, colour) in enumerate(HAND):
    t, ts, slider, med = hand(f)
    meds.append(med)
    axx = fig.add_subplot(gs[i])
    axx.plot(t, ts, color=G, lw=1, label="target (from the reading)")
    axx.plot(t, slider, color=colour, lw=2, label="slider (target position it follows)")
    axx.set_title(label, fontsize=12, loc="left")
    axx.set_ylabel("position [mm]")
    axx.set_xlim(0, 40)
    axx.grid(alpha=0.3)
    axx.legend(loc="upper right", fontsize=10)
axs = fig.add_subplot(gs[2])
x = np.arange(len(BINS))
for j, ((f, label, colour), med) in enumerate(zip(HAND, meds)):
    bars = axs.bar(x + (j - 0.5) * 0.38, med, 0.36, color=colour, label=label)
    axs.bar_label(bars, fmt="%.0f", fontsize=11)
axs.set_xticks(x, [f"{lo}-{hi}" for lo, hi in BINS])
axs.set_xlabel("target speed [mm/s]")
axs.set_ylabel("median lag [mm]")
axs.grid(alpha=0.3, axis="y")
axs.legend(loc="upper left", fontsize=11)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "ctrl-demo-hand.png"), dpi=200)
print("written")
