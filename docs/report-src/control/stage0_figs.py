"""Comparison chain, stage 0 (SIMC on the plain reading), rig Measure sessions of 2026-11-26 at 500 mm, fixed target:
    ctrl-stage0-steps.png  the 500 -> 450 mm setpoint step of each variant (distance from the slider's travel)
    ctrl-stage0-hold.png   the slider during the 10 s hold at 500 mm (target still)
    ctrl-stage0-hand.png   hand tests at 500 mm: the target (estimated) and the slider, SIMC P and textbook SIMC PI"""
import csv
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

SRC = r"C:/personal/ele340-distance-servo/pc-app/data/operate/2026-11-26"
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
K = 1.08
INK, RD, G, OR, GR = "#15305c", "#c0392b", "#6b6b6b", "#d35400", "#2e8b3e"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 13, "axes.edgecolor": G,
                     "axes.labelcolor": "#222222", "xtick.color": "#222222", "ytick.color": "#222222"})
RUNS = [("session-14-52-47.csv", "SIMC PI, no low-pass (Kp 6.95, Ti 0.53 s)", RD),
        ("session-14-46-54.csv", "SIMC PI, low-pass 50 ms (Kp 3.97, Ti 0.93 s)", OR),
        ("session-15-04-09.csv", "SIMC P, low-pass 60 ms (Kp 3.66): stage 0", INK)]


def load(f):
    rows = list(csv.DictReader(open(os.path.join(SRC, f))))
    return np.array([[float(r["t_s"]), float(r["setpoint_mm"]), float(r["distance_mm"]) if r["distance_mm"] else np.nan,
                      float(r["linmot_mm"]), float(r["speed_cmd_mm_s"])] for r in rows])


fig, ax = plt.subplots(figsize=(10, 5.2))
for f, label, colour in RUNS:
    a = load(f)
    t = a[:, 0]
    k = int(np.flatnonzero(np.diff(a[:, 1]) != 0)[0] + 1)     # the first change: 500 -> 450 mm
    ts = t[k]
    before = a[(t >= ts - 0.5) & (t < ts) & np.isfinite(a[:, 2]), 2]
    w = (t >= ts - 0.3) & (t <= ts + 2.5)
    y = np.median(before) - K * (a[w, 3] - a[k, 3])           # distance from the own travel (fixed target)
    ax.plot(t[w] - ts, y, color=colour, lw=2, label=label)
ax.axhline(450, color=G, ls="--", lw=1)
ax.axhspan(445, 455, color=GR, alpha=0.12, lw=0)
ax.set_xlabel("time after the setpoint step [s]")
ax.set_ylabel("distance [mm]")
ax.grid(alpha=0.3)
ax.legend(loc="upper right")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "ctrl-stage0-steps.png"), dpi=200)

fig, axs = plt.subplots(3, 1, figsize=(10, 6.5), sharex=True, sharey=True)
for axx, (f, label, colour) in zip(axs, RUNS):
    a = load(f)
    t = a[:, 0]
    t_step = t[int(np.flatnonzero(np.diff(a[:, 1]) != 0)[0] + 1)]
    w = (t >= t[0] + 3.0) & (t < t_step - 0.2)                # the hold, from 3 s after the start
    p = a[w, 3]
    axx.plot(t[w] - t[w][0], K * (p - np.median(p)), color=colour, lw=1.5)
    axx.set_title(label, fontsize=12, loc="left")
    axx.grid(alpha=0.3)
axs[1].set_ylabel("slider position, distance units [mm]")
axs[-1].set_xlabel("time [s] (target still, desired distance 500 mm)")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "ctrl-stage0-hold.png"), dpi=200)

# hand tests: the target's position = reading + K x the own travel the reading already shows (70 ms earlier)
HAND = [("session-15-27-37.csv", "SIMC P, low-pass 60 ms (Kp 3.66): stage 0", INK),
        ("session-14-55-46.csv", "SIMC PI, no low-pass (Kp 6.95, Ti 0.53 s)", RD)]
fig, axs = plt.subplots(2, 1, figsize=(10, 7), sharey=True)
for axx, (f, label, colour) in zip(axs, HAND):
    a = load(f)
    t, r, y, p = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    n = 7
    target = np.full(len(t), np.nan)
    target[n:] = y[n:] + K * p[:-n]
    w = t <= 26.0
    axx.plot(t[w], target[w], color=G, lw=0.8, label="target (from the reading)")
    axx.plot(t[w], r[w] + K * p[w], color=colour, lw=2, label="slider (target position it follows)")
    axx.set_title(label, fontsize=12, loc="left")
    axx.set_ylabel("position [mm]")
    axx.grid(alpha=0.3)
    axx.legend(loc="upper left", fontsize=11)
axs[-1].set_xlabel("time [s] (target moved by hand, desired distance 500 mm)")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "ctrl-stage0-hand.png"), dpi=200)
print("written")
