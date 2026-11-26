"""Sensor output-step figures for the control chapter (the distance-scaled deadbands), from
pc-app/data/sensor-steps/2026-11-26: fixed target, slider swept at 5 mm/s over 0-200 mm and back.
    ctrl-sens-staircase.png  voltage against slider travel, sweep B (out and back)
    ctrl-sens-step-law.png   output step against distance (measured, the firmware's 6·(d/450)², the fit) and the
                             voltage step"""
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

SRC = r"C:/personal/ele340-distance-servo/pc-app/data/sensor-steps/2026-11-26"
sys.path.insert(0, SRC)
from levels import levels, load      # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
INK, RD, G, OR, GR = "#15305c", "#c0392b", "#6b6b6b", "#d35400", "#2e8b3e"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 13, "axes.edgecolor": G,
                     "axes.labelcolor": "#222222", "xtick.color": "#222222", "ytick.color": "#222222"})

# --- staircase: sweep B, the first 100 mm of travel (distance about 720 -> 610 mm)
t, d, v, p, u = load(os.path.join(SRC, "sweep-B.csv"))
fig, ax = plt.subplots(figsize=(10, 4.6))
for m, colour, label in ((u > 0, INK, "slider moving towards the target"), (u < 0, OR, "slider moving back")):
    k = m & (p <= 100)
    ax.plot(p[k], 1000 * v[k], ".", color=colour, ms=2.5, label=label)
ax.set_xlabel("slider travel [mm] (distance falls from about 720 to 610 mm)")
ax.set_ylabel("sensor output [mV]")
ax.grid(alpha=0.3)
ax.legend(loc="upper left", markerscale=4)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "ctrl-sens-staircase.png"), dpi=200)

# --- step law over all four placements
pts = []
for f in ("sweep-A.csv", "sweep-B.csv", "sweep-C.csv", "sweep-D.csv"):
    L = levels(os.path.join(SRC, f))
    for i, (a, b) in enumerate(zip(L, L[1:])):
        dv = b[0] - a[0]
        cut = i == 0 or i == len(L) - 2              # the first and last level are cut by the sweep's ends
        if not cut and 15 <= dv <= 25:
            pts.append(((a[2] + b[2]) / 2, dv, abs(b[2] - a[2])))
dm, dv, step = np.array(pts).T
bexp, la = np.polyfit(np.log(dm / 450), np.log(step), 1)
a = np.exp(la)
dd = np.linspace(340, 1150, 300)
fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 4.8), gridspec_kw={"width_ratios": [3, 2]})
a1.plot(dm, step, "o", color=GR, ms=5, label="measured")
a1.plot(dd, 6 * (dd / 450) ** 2, "--", color=INK, lw=2, label="firmware: 6·(d/450)²")
a1.plot(dd, a * (dd / 450) ** bexp, "-", color=OR, lw=2, label=f"fit: {a:.2f}·(d/450)$^{{{bexp:.2f}}}$")
a1.set_xlabel("distance d [mm]")
a1.set_ylabel("output step [mm]")
a1.grid(alpha=0.3)
a1.legend(loc="upper left")
a2.plot(dm, dv, "o", color=GR, ms=5)
a2.axhline(dv.mean(), color=INK, ls="--", lw=2, label=f"mean {dv.mean():.1f} mV")
a2.set_ylim(0, 30)
a2.set_xlabel("distance d [mm]")
a2.set_ylabel("voltage step [mV]")
a2.grid(alpha=0.3)
a2.legend(loc="lower right")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "ctrl-sens-step-law.png"), dpi=200)
print(f"{len(pts)} level pairs; fit {a:.2f}·(d/450)^{bexp:.2f}; voltage step {dv.mean():.1f} ± {dv.std():.1f} mV")
