"""Ripple numbers for one test point from the Keysight InfiniiVision scope (pure Python, no numpy).

    python ripple_measure.py [--n 5] [--cursors] [--host NAME]

Takes N single acquisitions (:DIGitize of channels 1 and 2), then prints one JSON line:
  ch1_dc     mean of channel 1 (V)              - only a sanity check, the scope's DC accuracy is ~1-3 %
  ch1_band   P5..P95 spread of channel 1 (V)    - the "band" without the narrow switching spikes
  ch1_pkpk   max-min of channel 1 (V)            - includes every spike
  ch2_dc, ch2_band, ch2_pkpk                     - the same for channel 2 (V5 reference)
  fsw_hz     buck switching frequency from the repeating spikes (autocorrelation, 300-800 kHz window)
All are medians over the N acquisitions. --cursors draws Y1/Y2 at channel 1's band and X1/X2 over one
switching period, like the reference screenshots. The scope is left running afterwards.
Host: --host NAME, or SCOPE_HOST, or the default in scope.py.
"""
import json
import os
import socket
import statistics
import sys

from scope import DEFAULT_HOST

POINTS = 2000


def connect(host):
    s = socket.create_connection((host, 5025), timeout=20)
    return s, s.makefile("rb")


def cmd(s, c):
    s.sendall((c + "\n").encode())


def query(s, f, c):
    cmd(s, c)
    return f.readline().decode().strip()


def read_block(f):
    head = f.read(2)                          # "#n"
    n = int(head[1:2])
    length = int(f.read(n))
    data = f.read(length)
    f.readline()                              # trailing newline
    return data


def waveform(s, f, ch):
    cmd(s, f":WAV:SOUR CHAN{ch}")
    cmd(s, ":WAV:FORM ASC")
    cmd(s, ":WAV:POIN:MODE NORM")
    cmd(s, f":WAV:POIN {POINTS}")
    dt = float(query(s, f, ":WAV:XINC?"))
    t0 = float(query(s, f, ":WAV:XOR?"))
    cmd(s, ":WAV:DATA?")
    vals = [float(v) for v in read_block(f).decode().strip().strip(",").split(",") if v.strip()]
    return vals, dt, t0


def pct(v, p):
    v = sorted(v)
    k = (len(v) - 1) * p
    lo, hi = int(k), min(int(k) + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def stats(v):
    return dict(dc=sum(v) / len(v), band=pct(v, 0.95) - pct(v, 0.05), pkpk=max(v) - min(v),
                lo=pct(v, 0.05), hi=pct(v, 0.95))


def fsw(v, dt):
    """Switching frequency from the repeating spikes: autocorrelation of the high-passed signal."""
    w = 15
    hp = []
    for i in range(len(v)):
        a, b = max(0, i - w), min(len(v), i + w + 1)
        m = sum(v[a:b]) / (b - a)
        hp.append((v[i] - m) ** 2)
    lo, hi = int(1 / 800e3 / dt), int(1 / 300e3 / dt)
    best, lag = -1, None
    for L in range(lo, min(hi, len(hp) // 2)):
        c = sum(hp[i] * hp[i + L] for i in range(len(hp) - L)) / (len(hp) - L)
        if c > best:
            best, lag = c, L
    return 1 / (lag * dt) if lag else None


def main(argv):
    host = os.environ.get("SCOPE_HOST", DEFAULT_HOST)
    if "--host" in argv:
        i = argv.index("--host"); host = argv[i + 1]; argv = argv[:i] + argv[i + 2:]
    n = int(argv[argv.index("--n") + 1]) if "--n" in argv else 5
    s, f = connect(host)
    runs = []
    for _ in range(n):
        cmd(s, ":DIG CHAN1,CHAN2")
        query(s, f, "*OPC?")
        v1, dt, t0 = waveform(s, f, 1)
        v2, _, _ = waveform(s, f, 2)
        runs.append((stats(v1), stats(v2), fsw(v2, dt), dt, t0))
    med = lambda key, ch: statistics.median(r[ch][key] for r in runs)
    fs = [r[2] for r in runs if r[2]]
    out = dict(ch1_dc=med("dc", 0), ch1_band=med("band", 0), ch1_pkpk=med("pkpk", 0),
               ch2_dc=med("dc", 1), ch2_band=med("band", 1), ch2_pkpk=med("pkpk", 1),
               fsw_hz=statistics.median(fs) if fs else None, acquisitions=n)
    if "--cursors" in argv:
        lo, hi = med("lo", 0), med("hi", 0)
        dt, t0 = runs[-1][3], runs[-1][4]
        x1 = t0 + 2e-6
        cmd(s, ":MARK:MODE MAN")
        cmd(s, ":MARK:X1Y1 CHAN1"); cmd(s, ":MARK:X2Y2 CHAN1")
        cmd(s, f":MARK:Y1P {lo}"); cmd(s, f":MARK:Y2P {hi}")
        if out["fsw_hz"]:
            cmd(s, f":MARK:X1P {x1}"); cmd(s, f":MARK:X2P {x1 + 1 / out['fsw_hz']}")
    cmd(s, ":RUN")
    err = query(s, f, ":SYST:ERR?")
    out["scope_error"] = err
    print(json.dumps({k: (round(v, 6) if isinstance(v, float) else v) for k, v in out.items()}))
    s.close()


if __name__ == "__main__":
    main(sys.argv[1:])
