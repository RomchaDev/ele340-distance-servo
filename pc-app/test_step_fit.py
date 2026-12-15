"""Checks step_fit.py with synthetic step responses of known K and tau: python test_step_fit.py"""

import numpy as np

import step_fit as sf


def synthetic(K=0.98, tau=0.07, u=100.0, y0=450.0, noise=2.5, t_end=1.2, seed=3, lag=0.0):
    """Lecture model; lag > 0 adds a first-order lag on the speed (the 'true' plant has one)."""
    rng = np.random.default_rng(seed)
    t = np.arange(-1.0, t_end, 0.010)
    s = np.clip(t - tau, 0, None)
    y = y0 - K * u * (s - lag * (1 - np.exp(-s / lag))) if lag > 0 else sf.model(t, K, tau, y0, u)
    return t, y + rng.normal(0, noise, len(t))


def check(name, ok, detail=""):
    print(f"{'ok  ' if ok else 'FAIL'} {name} {detail}")
    assert ok, name


def main():
    for u, K, tau in [(50, 0.98, 0.06), (100, 1.02, 0.08), (150, 0.97, 0.05)]:
        t, y = synthetic(K, tau, u, noise=0.05, t_end=150.0 / u)
        r = sf.fit(t, y, u)
        check(f"fit, low noise, u={u}", abs(r["K"] - K) < 0.005 and abs(r["tau"] - tau) < 0.002 and r["rms"] < 0.1,
              f"K {r['K']:.3f} tau {1000 * r['tau']:.1f} ms rms {r['rms']:.2f}")
        t, y = synthetic(K, tau, u, noise=2.5, t_end=150.0 / u)
        r = sf.fit(t, y, u)
        check(f"fit, 2.5 mm noise, u={u}", abs(r["K"] - K) < 0.03 and abs(r["tau"] - tau) < 0.02
              and r["tau_err"] is not None and r["tau_err"] < 0.02,
              f"K {r['K']:.3f} ± {r['K_err']:.3f}, tau {1000 * r['tau']:.1f} ± {1000 * r['tau_err']:.1f} ms")

    t, y = synthetic(0.98, 0.06, 100, noise=0.05, lag=0.015)
    r = sf.fit(t, y, 100)
    check("a short lag ends up in tau (ramp line crossing)", abs(r["tau"] - 0.075) < 0.005, f"tau {1000 * r['tau']:.1f} ms")

    g = sf.guess(*synthetic(), 100)
    check("starting guess", abs(g["K"] - 0.98) < 0.05 and abs(g["tau"] - 0.07) < 0.04,
          str({k: round(v, 3) for k, v in g.items()}))

    # LinMot commanded motion: ramp at 2000 mm/s^2 to 100 mm/s, starting at t = 0
    t = np.arange(-0.2, 1.0, 0.010)
    tt = np.clip(t, 0, None)
    tr = 100 / 2000
    p = np.where(tt < tr, 0.5 * 2000 * tt ** 2, 0.5 * 2000 * tr ** 2 + 100 * (tt - tr))
    fp = sf.fit_linmot(t, p, 100)
    check("LinMot: tau_p = half the acceleration ramp", abs(fp["tau_p"] - tr / 2) < 0.003, f"tau_p {1000 * fp['tau_p']:.1f} ms")
    c = sf.corrected({"tau": 0.08}, fp)
    check("tau after the pulses", abs(c["tau_drive"] - (0.08 - fp["tau_p"])) < 1e-12)

    t, y = synthetic(t_end=1.5)
    after = t >= 0
    ts = sf.settled_time(t[after], y[after], 100)
    check("settled on a clean ramp", ts is not None and ts < 1.2, f"at {ts}")
    t, y = synthetic(lag=0.3, noise=0.1, t_end=1.0)       # still accelerating: must not count as settled
    after = t >= 0
    check("not settled while accelerating", sf.settled_time(t[after], y[after], 100) is None)

    v = sf.max_speed(195.0)
    check("stroke check: max speed inverts needed travel", abs(sf.needed_travel(v) - 195.0) < 1e-6, f"{v:.1f} mm/s for 195 mm")
    check("stroke check: 150 mm/s does not fit 100 mm", sf.needed_travel(150) > 100 and sf.needed_travel(200) <= 195)

    counts = (np.arange(30) // 2 + 65530) % 65536                # polls every 5 ms, counter wraps
    poll_t = np.arange(30) * 0.005 + 0.0013
    first, tf = sf.frame_times(poll_t, counts)
    check("frame times across the counter wrap", len(first) == 15 and np.allclose(np.diff(tf), 0.010))
    # delay over the whole run: commanded motion with acceleration, ramp, braking and stop; the sensor holds each
    # value for 38 ms; a slope error of the curve (K 0.9) must not move the delay
    rng = np.random.default_rng(5)
    t = np.arange(-1.0, 2.0, 0.010)
    v = np.clip(np.minimum(5000 * t, 100.0), 0, None) * (t < 1.5)            # 100 mm/s, stop at 1.5 s
    p = np.cumsum(v) * 0.010
    for K, tau, noise in [(1.0, 0.034, 0.5), (0.9, 0.066, 3.0), (1.05, 0.120, 8.0)]:
        held = np.floor(t / 0.038) * 0.038                                     # sample and hold
        y = 600.0 - K * np.interp(held - tau, t, p, left=0.0) + rng.normal(0, noise, len(t))
        r = sf.delay_fit(t, y, p)
        check(f"delay fit, K {K}, {noise} mm noise", abs(r["tau"] - tau - 0.019) < 0.008 + 0.001 * noise and abs(r["K"] - K) < 0.02,
              f"tau {1000 * r['tau']:.0f} ms (true {1000 * tau:.0f} + half a hold), K {r['K']:.3f}")
    print("all step_fit tests passed")


if __name__ == "__main__":
    main()
