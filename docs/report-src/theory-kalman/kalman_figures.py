"""Figures for the theory chapter on the Kalman filter (sections/03-theory-kalman.tex).

Run from anywhere: python3 kalman_figures.py
Needs numpy, matplotlib and a C compiler (cc): the simulation figure runs the firmware's own
pid_core.c and kalman_filter.c through firmware/host-tests/controllers_test.c --csv.
Writes the PNG files into figures/ next to this script and prints the numbers used in the text.
"""
import csv
import io
import json
import math
import os
import subprocess
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyBboxPatch

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
OUT = os.path.join(HERE, "figures")
os.makedirs(OUT, exist_ok=True)
BLUE, RED, GREY, INK = "#005B82", "#B03A2E", "#888888", "#222222"
plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3, "savefig.dpi": 200})


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), bbox_inches="tight")
    plt.close(fig)
    print("wrote", name)


# ---------------------------------------------------------------- 1. estimator structure

def box(ax, x, y, w, h, text, colour=INK, dashed=False):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02", fc="white", ec=colour, lw=1.4,
                                ls="--" if dashed else "-"))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=10, color=colour)


def arrow(ax, x1, y1, x2, y2, text=None, tx=0.0, ty=0.0, colour=INK):
    ax.annotate("", (x2, y2), (x1, y1), arrowprops=dict(arrowstyle="-|>", lw=1.2, color=colour))
    if text:
        ax.text((x1 + x2) / 2 + tx, (y1 + y2) / 2 + ty, text, ha="center", va="center", fontsize=9.5, color=colour)


def fig_estimator():
    fig, ax = plt.subplots(figsize=(7.2, 3.6))
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 5)
    ax.axis("off")
    box(ax, 3.0, 3.6, 2.6, 0.9, "Process\n(LinMot + target)")
    box(ax, 2.8, 1.6, 3.0, 0.9, "Model\n$\\bar{x}(t+1)=\\Phi\\hat{x}(t)+\\Gamma u(t)$", BLUE)
    box(ax, 6.6, 1.6, 0.9, 0.9, "$D$", BLUE)
    box(ax, 6.6, 0.2, 0.9, 0.8, "$K$", BLUE)
    ax.add_patch(plt.Circle((8.3, 2.05), 0.22, fc="white", ec=INK, lw=1.2))
    ax.text(8.3, 2.05, "$-$", ha="center", va="center")
    # input
    ax.plot([0.6, 2.2], [4.05, 4.05], color=INK, lw=1.2)
    arrow(ax, 2.2, 4.05, 3.0, 4.05)
    ax.text(0.6, 4.3, "$u$ (speed command,\nLinMot travel)", fontsize=9.5, va="bottom")
    ax.plot([2.2, 2.2], [4.05, 2.05], color=INK, lw=1.2)
    arrow(ax, 2.2, 2.05, 2.8, 2.05)
    # process noise and measurement
    arrow(ax, 4.3, 4.95, 4.3, 4.5, None)
    ax.text(4.45, 4.85, "$v$", fontsize=10)
    ax.plot([5.6, 8.3], [4.05, 4.05], color=INK, lw=1.2)
    arrow(ax, 8.3, 4.05, 8.3, 2.27)
    ax.text(8.45, 3.3, "$y = Dx + w$\n(sensor)", fontsize=9.5, va="center")
    arrow(ax, 5.8, 2.05, 6.6, 2.05, colour=BLUE)
    arrow(ax, 7.5, 2.05, 8.08, 2.05, "$\\bar{y}$", 0, 0.2, BLUE)
    # innovation back through K
    ax.plot([8.3, 8.3], [1.83, 0.6], color=RED, lw=1.2)
    arrow(ax, 8.3, 0.6, 7.5, 0.6, colour=RED)
    ax.text(8.45, 1.2, "innovation\n$e = y-\\bar{y}$", fontsize=9.5, color=RED, va="center")
    ax.plot([6.6, 4.3], [0.6, 0.6], color=RED, lw=1.2)
    arrow(ax, 4.3, 0.6, 4.3, 1.6, colour=RED)
    ax.text(5.45, 0.38, "correction $K e$", fontsize=9.5, color=RED, ha="center")
    ax.text(1.5, 1.0, "$\\hat{x} = \\bar{x} + K e$\n(estimate)", fontsize=10, color=BLUE, ha="center")
    save(fig, "kalman-estimator.png")


# ---------------------------------------------------------------- 2. combining two Gaussians

def gauss(x, m, s):
    return np.exp(-0.5 * ((x - m) / s) ** 2) / (s * math.sqrt(2 * math.pi))


def fig_gaussians():
    x = np.linspace(80, 140, 800)
    m0, s0 = 100.0, 2.0          # a posteriori at t-1
    mp, sp = 110.0, math.sqrt(2.0 ** 2 + 2.0 ** 2)     # predicted after 10 mm travel, variance + V
    my, sy = 116.0, 2.5          # measurement
    k = sp ** 2 / (sp ** 2 + sy ** 2)
    mu, su = mp + k * (my - mp), math.sqrt((1 - k) * sp ** 2)
    fig, ax = plt.subplots(figsize=(7.2, 2.9))
    ax.plot(x, gauss(x, m0, s0), color=GREY, lw=1.4, label="estimate at $t-1$: $\\hat{x}(t-1)$")
    ax.plot(x, gauss(x, mp, sp), color=BLUE, lw=1.4, ls="--", label="prediction (a priori): $\\bar{x}(t)$, $\\bar{X}$")
    ax.plot(x, gauss(x, my, sy), color=RED, lw=1.4, ls=":", label="measurement: $y(t)$, $W$")
    ax.plot(x, gauss(x, mu, su), color=INK, lw=2.0, label="estimate (a posteriori): $\\hat{x}(t)$, $\\hat{X}$")
    ax.annotate("", (mp, 0.21), (m0, 0.21), arrowprops=dict(arrowstyle="-|>", color=BLUE))
    ax.text((m0 + mp) / 2, 0.222, "model: moved 10 mm away", ha="center", fontsize=9, color=BLUE)
    ax.set_xlabel("distance [mm] (illustration)")
    ax.set_ylabel("probability density")
    ax.set_ylim(0, 0.26)
    ax.legend(fontsize=8.5, loc="upper right")
    save(fig, "kalman-gaussians.png")
    print(f"  gaussians: K = {k:.3f}, estimate {mu:.1f} mm, std {su:.2f} mm (prediction {sp:.2f}, sensor {sy:.2f})")


# ---------------------------------------------------------------- 3. sensor noise against distance

NOISE_D = [200, 400, 600, 800, 1000, 1200]          # kalman_filter.c
NOISE_S = [0.5, 1.0, 2.5, 6.0, 10.0, 18.0]


def fig_sensor_noise():
    path = os.path.join(REPO, "pc-app", "calibrations", "calibration-20261117-combined.json")
    data = json.load(open(path))
    pts = sorted(data["points"], key=lambda p: p["distance_mm"])
    ds = np.array([p["distance_mm"] for p in pts])
    vs = np.array([p["voltage_v"] for p in pts])
    d_dw, s_mm = [], []
    for w in data["dwells"]:
        d = w["distance_mm"]
        sel = np.abs(ds - d) <= 15
        if sel.sum() < 5:
            continue
        slope = np.polyfit(ds[sel], vs[sel], 1)[0]          # V per mm
        if abs(slope) < 1e-4 or not (180 <= d <= 1150):     # flat part / outside the curve's valid range
            continue
        d_dw.append(d)
        s_mm.append(abs(w["std_v"] / slope))
    fig, ax = plt.subplots(figsize=(7.2, 2.9))
    ax.semilogy(d_dw, s_mm, "o", color=BLUE, ms=4, label="standstill dwells, 2026-11-17 calibration")
    ax.semilogy(NOISE_D, NOISE_S, "-", color=RED, lw=1.6, label="table in kalman_filter.c")
    ax.set_xlabel("distance [mm]")
    ax.set_ylabel("$\\sigma_w$ [mm]")
    ax.legend(fontsize=8.5)
    save(fig, "kalman-sensor-noise.png")
    print(f"  noise: {len(d_dw)} dwells between 180 and 1150 mm")


# ---------------------------------------------------------------- 4. closed-loop simulation

def run_host_test():
    src = os.path.join(REPO, "firmware", "host-tests", "controllers_test.c")
    ctl = os.path.join(REPO, "firmware", "control-node", "controllers")
    exe = os.path.join(tempfile.mkdtemp(), "controllers_test")
    subprocess.run(["cc", "-std=c11", "-O2", "-I", ctl, src, os.path.join(ctl, "pid_core.c"),
                    os.path.join(ctl, "kalman_filter.c"), "-lm", "-o", exe], check=True)
    out = subprocess.run([exe, "--csv"], check=True, capture_output=True, text=True).stdout
    rows = list(csv.DictReader(io.StringIO(out)))
    return {k: [r for r in rows if r["kalman"] == k] for k in ("0", "1")}


def fig_simulation():
    runs = run_host_test()
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.2, 4.8), sharex=True)
    t = lambda rs: [float(r["t_s"]) for r in rs]
    off, on = runs["0"], runs["1"]
    a1.plot(t(off), [float(r["measured_mm"]) for r in off], color=GREY, lw=0.6, label="measured $y$")
    a1.plot(t(on), [float(r["estimate_mm"]) for r in on], color=BLUE, lw=1.2, label="Kalman estimate $\\hat{x}$ (filter on)")
    a1.plot(t(on), [float(r["true_mm"]) for r in on], color=INK, lw=1.0, ls="--", label="true distance (filter on)")
    a1.plot(t(on), [float(r["setpoint_mm"]) for r in on], color=RED, lw=1.0, ls=":", label="setpoint")
    a1.set_ylabel("distance [mm]")
    a1.set_ylim(680, 930)
    a1.legend(fontsize=8, loc="upper right")
    a2.plot(t(off), [float(r["speed_cmd_mm_s"]) for r in off], color=GREY, lw=0.6, label="filter off")
    a2.plot(t(on), [float(r["speed_cmd_mm_s"]) for r in on], color=BLUE, lw=1.0, label="filter on")
    a2.set_ylabel("speed command [mm/s]")
    a2.set_xlabel("time [s]")
    a2.set_ylim(-220, 220)
    a2.legend(fontsize=8, loc="upper right")
    save(fig, "kalman-simulation.png")


# ---------------------------------------------------------------- numbers for the text

def stationary_gain(v, w):
    """Scalar Kalman filter with Phi = D = 1: a priori variance and gain in steady state."""
    xbar = (v + math.sqrt(v * v + 4 * v * w)) / 2
    return xbar, xbar / (xbar + w)


def print_numbers():
    print("  stationary gain, V = 0.25 mm^2, Ts = 10 ms:")
    for d, s in zip(NOISE_D, NOISE_S):
        xbar, k = stationary_gain(0.25, s * s)
        tau = 10.0 * (1 - k) / k
        print(f"    {d:5d} mm  sigma_w {s:5.1f} mm  K {k:.3f}  equivalent low-pass time constant {tau:6.1f} ms"
              f"  std of estimate {math.sqrt((1 - k) * xbar):.2f} mm")


if __name__ == "__main__":
    fig_estimator()
    fig_gaussians()
    fig_sensor_noise()
    fig_simulation()
    print_numbers()
