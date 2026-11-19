"""Checks pid_metrics.py with synthetic responses of known metrics: python test_pid_metrics.py"""

import math

import numpy as np

import pid_metrics as pm


def check(name, ok, detail=""):
    print(f"{'ok  ' if ok else 'FAIL'} {name} {detail}")
    assert ok, name


def main():
    t = np.arange(-1.0, 5.0, 0.010)
    tau = 0.1
    r0, r1 = 700.0, 650.0
    y = np.where(t < 0, r0, r1 + (r0 - r1) * np.exp(-np.clip(t, 0, None) / tau))
    m = pm.step_metrics(t, y, r0, r1)
    check("first-order step: rise = tau ln 9", abs(m["rise_s"] - tau * math.log(9)) < 0.015, f"{m['rise_s']:.3f} s")
    check("first-order step: no overshoot", m["overshoot_pct"] < 0.1, f"{m['overshoot_pct']:.2f} %")
    check("first-order step: settling into 2.5 mm = tau ln 20", abs(m["settle_s"] - tau * math.log(20)) < 0.02,
          f"{m['settle_s']:.3f} s")
    check("first-order step: IAE = 50 mm x tau", abs(m["iae_mm_s"] - 50 * tau) < 0.15, f"{m['iae_mm_s']:.2f} mm s")
    check("first-order step: no steady-state error", abs(m["sse_mm"]) < 0.01)

    bump = -0.2 * 50 * np.exp(-((t - 0.6) / 0.08) ** 2)          # 20 % past the new setpoint around 0.6 s
    m = pm.step_metrics(t, y + bump, r0, r1)
    check("overshoot of a 20 % bump", 17 < m["overshoot_pct"] < 21, f"{m['overshoot_pct']:.1f} %")
    m = pm.step_metrics(t, y + 3.0, r0, r1)
    check("steady-state error of a 3 mm offset", abs(m["sse_mm"] - 3.0) < 0.01 and m["settle_s"] is None)

    rng = np.random.default_rng(1)
    m = pm.step_metrics(t, y + rng.normal(0, 1.0, len(t)), r0, r1)
    check("noisy step: rise and settling still close", abs(m["rise_s"] - 0.22) < 0.04 and m["settle_s"] < 0.45,
          f"rise {m['rise_s']:.3f}, settle {m['settle_s']:.3f}")

    # moving setpoint 700 -> 600 at 100 mm/s from 0 to 1 s, hold to 2 s, back from 2 to 3 s; 10 mm lag on the ramps
    r = np.interp(t, [0, 1, 2, 3], [700, 600, 600, 700])
    on = ((t >= 0) & (t <= 1)) | ((t >= 2) & (t <= 3))
    y = r + np.where(on, np.sign(np.gradient(r)) * -10.0, 0.0)
    m = pm.ramp_metrics(t, y, r, [(0, 1), (2, 3)], 2.0)
    check("ramp: max and mean |e| of a 10 mm lag", abs(m["max_abs_e_mm"] - 10) < 1e-9 and abs(m["mean_abs_e_mm"] - 10) < 0.5,
          f"{m['max_abs_e_mm']:.1f} / {m['mean_abs_e_mm']:.2f} mm")
    check("ramp: no error 1 s after the ramp", abs(m["e_after_mm"]) < 1e-9)

    e = rng.normal(0, 2.0, 800)
    m = pm.free_metrics(700 + e, np.full(800, 700.0), 5 * e)
    check("free run: std of e and u", abs(m["std_e_mm"] - 2.0) < 0.2 and abs(m["std_u_mm_s"] - 10.0) < 1.0,
          f"{m['std_e_mm']:.2f} mm, {m['std_u_mm_s']:.1f} mm/s")
    print("all pid_metrics tests passed")


if __name__ == "__main__":
    main()
