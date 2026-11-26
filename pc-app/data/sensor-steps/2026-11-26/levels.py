"""Sensor levels in sweeps: python levels.py sweep-*.csv. The output holds discrete voltage levels: find them as peaks
of the voltage histogram, take each level's centre in slider travel (out and back together) and its reported distance;
the step = spacing of neighbouring levels in travel (real mm: the slider moves the sensor 1:1) and in reported mm."""
import csv, sys
import numpy as np

def load(f):
    a = np.array([[float(x) if x not in ("", "nan") else np.nan for x in r] for r in list(csv.reader(open(f)))[1:]])
    return a.T

def levels(f):
    t, d, v, p, u = load(f)
    m = (u != 0) & np.isfinite(v) & np.isfinite(d)
    mv, p, d = 1000 * v[m], p[m], d[m]
    bins = np.arange(np.floor(mv.min()), np.ceil(mv.max()) + 1)
    h, _ = np.histogram(mv, bins)
    hs = np.convolve(h, np.ones(5) / 5, "same")
    peaks = []
    for i in range(len(hs)):
        lo, hi = max(0, i - 12), min(len(hs), i + 13)
        if hs[i] > 0 and hs[i] == hs[lo:hi].max() and hs[i] > 0.15 * hs.max():
            if not peaks or bins[i] - peaks[-1] >= 12:
                peaks.append(bins[i] + 0.5)
    out = []
    for c in peaks:
        k = np.abs(mv - c) < 5
        if k.sum() > 30:
            out.append((c, float(np.median(p[k])), float(np.median(d[k])), int(k.sum())))
    return out

if __name__ == "__main__":
    rows = []
    for f in sys.argv[1:]:
        L = levels(f)
        for a, b in zip(L, L[1:]):
            dmid = (a[2] + b[2]) / 2
            rows.append((f, dmid, b[0] - a[0], abs(b[1] - a[1]), abs(b[2] - a[2])))
    rows.sort(key=lambda r: r[1])
    print(f"{'sweep':12} {'distance':>8} {'dV mV':>6} {'travel':>7} {'reported':>8} {'6(d/450)^2':>10}")
    for f, dm, dv, tr, dd in rows:
        print(f"{f:12} {dm:8.0f} {dv:6.1f} {tr:7.1f} {dd:8.1f} {6 * (dm / 450) ** 2:10.1f}")
