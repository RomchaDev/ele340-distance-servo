"""Rig step-test figures for the control chapter, from pc-app/data/step/2026-11-19 (runs 6-15)."""
import json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

SRC = r"C:/personal/ele340-distance-servo/pc-app/data/step/2026-11-19"
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
INK, RD, G, OR, GR = "#15305c", "#c0392b", "#6b6b6b", "#d35400", "#2e8b3e"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 13, "axes.edgecolor": G,
                     "axes.labelcolor": "#222222", "xtick.color": "#222222", "ytick.color": "#222222"})


def load(n):
    f = [x for x in os.listdir(SRC) if x.startswith(f"run-{n}-")][0]
    return json.load(open(os.path.join(SRC, f)))


def rows(d):
    r = np.array([[np.nan if v is None else v for v in row] for row in d["recording"]["rows"]], float)
    return r[:, 0], r[:, 1], r[:, 3]


# --- one run with fit and residuals
d = load(8)
t, y, p = rows(d)
fit, u = d["fit"], d["speed_mm_s"]
K, tau, y0 = fit["K"], fit["tau"], fit["y0"]
tstop = d["t_stop_s"]
m = (t <= tstop) & ~np.isnan(y)
model = lambda tt: y0 - K * u * np.clip(tt - tau, 0, None)
fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6.2), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
a1.plot(t[m], y[m], ".", color=GR, ms=5, label="measured distance")
a1.plot(t[~m], y[~m], ".", color="#bbbbbb", ms=4, label="after the stop command")
tt = np.linspace(t.min(), tstop, 600)
a1.plot(tt, model(tt), "-", color=INK, lw=2, label=f"fit: K = {K:.3f}, τ = {1000*tau:.0f} ms")
a1.plot(t, y0 - p, "--", color=G, lw=1.5, label="y₀ − LinMot position (pulse count)")
a1.axvline(0, color=G, lw=1, ls=":")
a1.axvline(tau, color=OR, lw=1.2, ls="--")
a1.text(tau + 0.02, y0 - 150, "τ", color=OR, fontsize=15, fontweight="bold")
a1.set_ylabel("distance y [mm]")
a1.legend(loc="upper right", fontsize=12, frameon=False)
a1.grid(alpha=0.3)
r = y[m] - model(t[m])
a2.plot(t[m], r, ".", color=GR, ms=4)
a2.axhline(0, color=G, lw=1)
a2.set_ylabel("residual [mm]")
a2.set_xlabel("time since the speed step t [s]")
a2.set_ylim(-8, 8)
a2.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "ctrl-step-run.png"), dpi=200)

# --- all runs at 100 and 150 mm/s
fig, ax = plt.subplots(figsize=(10, 4.6))
for n in range(6, 16):
    d = load(n)
    t, y, p = rows(d)
    m = (t <= d["t_stop_s"]) & ~np.isnan(y)
    col = INK if d["speed_mm_s"] == 100 else RD
    ax.plot(t[m], y[m] - d["fit"]["y0"], ".", color=col, ms=2.5, alpha=0.6)
ax.plot([], [], ".", color=INK, ms=8, label="5 runs at 100 mm/s")
ax.plot([], [], ".", color=RD, ms=8, label="5 runs at 150 mm/s")
ax.axvline(0, color=G, lw=1, ls=":")
ax.set_xlabel("time since the speed step t [s]")
ax.set_ylabel("y − y₀ [mm]")
ax.legend(loc="upper right", fontsize=12, frameon=False)
ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "ctrl-step-overlay.png"), dpi=200)
print("ok")
