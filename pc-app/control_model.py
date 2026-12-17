"""The plant model behind performance target P6 (measurements.py) and the plant file of Step response.

Plant: K e^(-tau s)/s. The speed command integrates to the platform position (1/s), K turns it into distance,
e^(-tau s) is the dead time of the reading. K and tau come from the open-loop step tests (step_screen.py).

- P6: margins() and target_peak(), a frequency analysis of controller x plant.
- design(): writes the plant file data/model/<date>/variants.json that measurements.py and the simulator read.

    python control_model.py --selftest
"""
import argparse
import json
import math
import os

import numpy as np

TS = 0.010                  # controller sample time: one control step per distance frame [s]
TF = 0.05                   # default low-pass / D filter time constant [s]

# Delays the loop still sees with the Smith part: the hold of the output (Ts/2) + the drive's lag (2.5 ms), and that
# + 20 ms (the largest measured deviation of the dead time from its mean) as the largest.
TAU_RES_DESIGN = TS / 2 + 0.0025
TAU_RES_WORST = TAU_RES_DESIGN + 0.020

# Controller kinds, as measurements.py numbers them from the setup flags (kalman, smith)
KALMAN_KINDS = (1, 8)       # 1: Kalman + Smith (flagship), 8: Kalman without Smith; 2, 5: low-passed reading
SMITH = (1, 5)


# ---------------------------------------------------------------- frequency analysis (P6)

def C_of(s, v):
    """Parallel PID as in the firmware. On the Kalman estimate: Kp (1 + 1/(Ti s) + Td s/(Tf s + 1)). On the
    low-passed reading: Kp (1 + 1/(Ti s) + Td s)/(Tf s + 1), the low-pass acting on the whole loop."""
    c = 1.0 + (1.0 / (v["Ti"] * s) if v["Ti"] > 0 else 0.0)
    if v.get("controller", 0) in KALMAN_KINDS:
        if v["Td"] > 0:
            c = c + v["Td"] * s / (v.get("Tf", TF) * s + 1.0)
        return v["Kp"] * c
    return v["Kp"] * (c + v["Td"] * s) / (v.get("Tf", TF) * s + 1.0)


def L_of(w, v, K, tau):
    """Open-loop frequency response L(jw) = C(jw) P(jw), P = K e^(-tau s)/s."""
    s = 1j * w
    return C_of(s, v) * K * np.exp(-tau * s) / s


W = np.logspace(-1, 3, 40000)                       # frequency grid 0.1-1000 rad/s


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


def target_peak(v, K, tau):
    """P6c: the worst amplification of target motion, max over frequency of |distance error / target motion|, at the
    nominal gain. Plain loop: the sensitivity 1/|1 + L| with the full dead time. With the Smith part the own motion's
    delay is out of the loop but the target's is not: |1 - T0 e^(-tau s)|, T0 = C P0 / (1 + C P0), P0 = K/s."""
    s = 1j * W
    c = C_of(s, v)
    if v.get("controller", 0) in SMITH:
        # the controller acts on the delay-free plant K/s: t0 is how that loop follows a target change; the
        # platform's correction comes tau after the target moved, so the remaining error is 1 - t0 e^(-tau s)
        t0 = c * K / s / (1 + c * K / s)
        return float(np.max(np.abs(1 - t0 * np.exp(-tau * s))))
    return float(np.max(1 / np.abs(1 + L_of(W, v, K, tau))))


# ---------------------------------------------------------------- plant file

def design(K, tau_mean, tau_std, tau_max_raw, out, sigma=1.0):
    """Writes out/variants.json: the plant (K, dead times) that measurements.py and the simulator read.
    Design dead time = mean + sigma std + Ts/2 (the output is held for one sample, which acts like half a sample of
    delay); the largest = the largest raw dead time measured + Ts/2."""
    tau_d = tau_mean + sigma * tau_std + TS / 2
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "variants.json"), "w") as f:
        json.dump(dict(K=K, tau_mean=tau_mean, tau_std=tau_std, tau_design=tau_d, tau_worst=tau_max_raw + TS / 2,
                       tau_res_design=TAU_RES_DESIGN, tau_res_worst=TAU_RES_WORST), f, indent=1)
    return tau_d


def selftest():
    """Checks the margins of SIMC PI and P gains against textbook values (K = 1, tau = 60 ms)."""
    th = 2 * 0.06                                    # SIMC for K = 1, tau = 60 ms, Tc = tau: Kp = 1/(K (Tc + tau))
    pi = dict(Kp=1 / th, Ti=4 * th, Td=0.0, Tf=1e-9)
    m = margins(pi, 1.0, 0.06)
    assert abs(m["pm"] - 46.9) < 0.2 and abs(m["gm"] - 2.96) < 0.03, m     # textbook SIMC PI: 47 deg, GM 2.96
    m = margins(dict(pi, Ti=0.0), 1.0, 0.06)
    assert abs(m["pm"] - 61.4) < 0.2, m                                     # P only
    print("selftest passed")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", action="store_true")
    if ap.parse_args().selftest:
        selftest()
