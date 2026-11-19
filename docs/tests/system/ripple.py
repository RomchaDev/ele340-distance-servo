"""Ripple on one rail with the lab scope (MSO-X 3012T), the same way for every rail and node.

    python ripple.py NAME OFFSET_V OUTDIR [sw]   e.g.  python ripple.py sens-V5 4.97 . sw

Channel 1 only: DC, 10 mV/div around OFFSET_V, full bandwidth, 1 us/div, normal acquisition.
Five acquisitions; for each, the 5-95 % spread of the samples ("band", spikes excluded) and the
min-max (spikes included). Prints the medians and saves a screenshot of the last acquisition.
A floor measurement is the same with tip and clip on the same ground pin (OFFSET_V = 0).
With "sw": channel 2 on the node's buck switch node (10 V/div, lower half), and the scope triggers
on it, so this buck's spikes stand still and the other node's buck drifts. The band uses channel 1 only.
"""
import os
import socket
import statistics
import sys

HOST = os.environ.get("SCOPE_HOST", "e468-e-2ch.ux.uis.no")
RUNS = 5


class Scope:
    def __init__(self):
        self.s = socket.create_connection((HOST, 5025), timeout=20)
        self.f = self.s.makefile("rb")

    def w(self, cmd):
        self.s.sendall((cmd + "\n").encode())

    def q(self, cmd):
        self.w(cmd)
        return self.f.readline().decode().strip()

    def block(self, cmd):
        self.w(cmd)
        assert self.f.read(1) == b"#"
        n = int(self.f.read(1))
        length = int(self.f.read(n))
        data = self.f.read(length)
        self.f.readline()
        return data


def main(name, offset, outdir, sw=False):
    sc = Scope()
    for c in [":STOP", ":CHAN2:DISP 0", ":FUNC2:DISP 0", ":MEAS:CLE", ":MARK:MODE OFF",
              ":CHAN1:DISP 1", ":CHAN1:COUP DC", ":CHAN1:PROB 10", ":CHAN1:BWL 0",
              ":CHAN1:SCAL 0.01", f":CHAN1:OFFS {offset}", f":CHAN1:LAB '{name}'", ":DISP:LAB 1",
              ":TIM:SCAL 1e-6", ":TIM:REF CENT", ":TIM:POS 0", ":ACQ:TYPE NORM",
              ":TRIG:MODE EDGE", ":TRIG:EDGE:SOUR CHAN1", ":TRIG:EDGE:SLOP POS",
              f":TRIG:EDGE:LEV {offset},CHAN1", ":TRIG:SWE AUTO",
              ":WAV:SOUR CHAN1", ":WAV:FORM ASC", ":WAV:POIN:MODE MAX", ":WAV:POIN 10000"]:
        sc.w(c)
    if sw:
        for c in [":CHAN2:DISP 1", ":CHAN2:COUP DC", ":CHAN2:PROB 10", ":CHAN2:BWL 0", ":CHAN2:SCAL 10",
                  ":CHAN2:OFFS 30", ":CHAN2:LAB 'SW node'", ":TRIG:EDGE:SOUR CHAN2", ":TRIG:EDGE:LEV 12,CHAN2",
                  ":TRIG:SWE NORM"]:
            sc.w(c)
    bands, pps, means = [], [], []
    for _ in range(RUNS):
        sc.w(":DIG CHAN1,CHAN2" if sw else ":DIG CHAN1")
        sc.q("*OPC?")
        v = [float(x) for x in sc.block(":WAV:DATA?").decode().split(",") if x.strip()]
        means.append(sum(v) / len(v))
        v.sort()
        bands.append((v[int(0.95 * (len(v) - 1))] - v[int(0.05 * (len(v) - 1))]) * 1000)
        pps.append((v[-1] - v[0]) * 1000)
    png = sc.block(":DISP:DATA? PNG, COL")
    path = os.path.join(outdir, name + ".png")
    open(path, "wb").write(png)
    if sw:
        sc.w(":WAV:SOUR CHAN2")
        s = [float(x) for x in sc.block(":WAV:DATA?").decode().split(",") if x.strip()]
        sc.w(":MEAS:FREQ CHAN2")
        print(f"  SW node: {min(s):.1f} .. {max(s):.1f} V, f = {float(sc.q(':MEAS:FREQ? CHAN2'))/1e3:.1f} kHz, "
              f"duty {float(sc.q(':MEAS:DUTY? CHAN2')):.1f} %")
    err = sc.q(":SYST:ERR?")
    sc.w(":TRIG:SWE AUTO")
    sc.w(":RUN")
    if abs(statistics.median(means) - offset) > 0.03 or statistics.median(pps) == 0:
        print(f"WARNING {name}: level {statistics.median(means):.4f} V is not near {offset} V "
              f"(probe not on the rail, or the trace off screen); this measurement is not valid")
    print(f"{name}: band {statistics.median(bands):.2f} mV (runs {', '.join(f'{b:.2f}' for b in bands)}), "
          f"min-max {statistics.median(pps):.1f} mV, mean {statistics.median(means):.4f} V; "
          f"saved {path}; scope: {err}")


if __name__ == "__main__":
    main(sys.argv[1], float(sys.argv[2]), sys.argv[3], len(sys.argv) > 4 and sys.argv[4] == "sw")
