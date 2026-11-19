"""Control chapter figures: ctrl-loop (block diagram) and ctrl-step-sketch (expected step response)."""
import math
import os
import sys

sys.path.insert(0, r"C:/Users/roman/.claude/skills/ele340-report-writing/scripts")
from blockstyle import new, box, solid, tag, legend, INK, RD, GR, G, BODY  # noqa: E402

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
OR = "#d35400"


def sumpt(s, cx, cy, signs):
    """Summation circle; signs: dict side->sign text placed next to the input."""
    s.circle(cx, cy, 26, 2.6, INK, "#ffffff")
    s.line(cx - 12, cy, cx + 12, cy, 2.0, INK)
    s.line(cx, cy - 12, cx, cy + 12, 2.0, INK)
    off = {"left": (-40, -16), "bottom": (16, 52), "top": (16, -34)}
    for side, sg in signs.items():
        dx, dy = off[side]
        s.txt(cx + dx, cy + dy, sg, 30, "middle", INK, "bold")


# ---------------- loop ----------------
s = new(1900, 520)
legend(s, 30, 40, [("box", RD, "control node"), ("box", G, "LinMot drive and motor"),
                   ("box", INK, "geometry (calibration)"), ("box", GR, "measurement chain")])
Y = 260
sumpt(s, 200, Y, {"left": "−", "bottom": "+"})
solid(s, 40, Y, 172, Y)
s.txt(60, Y - 18, "r", 30, "start", INK, "bold")
box(s, 300, Y - 60, 230, 120, "C(s)", ["PI(D)"], RD, center=True, ty=50, tsize=32)
solid(s, 226, Y, 298, Y)
tag(s, 262, Y - 40, "e", INK)
box(s, 660, Y - 60, 250, 120, "1 / (s (Ts+1))", ["speed → position"], G, center=True, ty=50, tsize=28)
solid(s, 532, Y, 658, Y, RD)
tag(s, 595, Y - 40, "u [mm/s]", RD)
box(s, 1030, Y - 60, 140, 120, "K", ["scale"], INK, center=True, ty=50, tsize=32)
solid(s, 912, Y, 1028, Y, G)
tag(s, 970, Y - 40, "p [mm]", G)
box(s, 1290, Y - 60, 230, 120, "e^(−τs)", ["dead time"], GR, center=True, ty=50, tsize=30)
solid(s, 1172, Y, 1288, Y, INK)
sumpt(s, 1640, Y, {"left": "−", "top": "+"})
solid(s, 1522, Y, 1612, Y, GR)
solid(s, 1640, 120, 1640, Y - 28, G)
s.txt(1622, 135, "target movement d [mm]", 24, "end", G)
s.line(1666, Y, 1860, Y, 2.6, INK)
solid(s, 1666, Y, 1860, Y)
s.txt(1800, Y - 18, "y [mm]", 28, "middle", INK, "bold")
s.poly([(1760, Y), (1760, 440), (200, 440), (200, Y + 28)], 2.6, INK)
s.txt(980, 475, "measured distance y, fed back", 24, "middle", G)
for x, t in [(415, "control node, every 10 ms"), (785, "drive + motor"), (1100, "1 for a correct curve"),
             (1405, "sensor, filter, ADC, RS-422")]:
    s.txt(x, Y + 92, t, 22, "middle", G)
s.save(os.path.join(HERE, "ctrl-loop.svg"))

# ---------------- step sketch ----------------
s = new(1500, 1120)
X0, X1 = 260, 1440           # time axis in px
t0, t1 = -0.4, 1.6           # time range [s] of the sketch (illustration)
tau, T = 0.25, 0.20
px = lambda t: X0 + (t - t0) / (t1 - t0) * (X1 - X0)


def axis(ytop, ybot, label1, label2):
    s.line(X0, ybot, X1, ybot, 1.6, G)
    s.line(px(0), ytop, px(0), ybot, 1.4, G, "6,5")
    s.txt(30, (ytop + ybot) / 2 - 6, label1, 26, "start", INK, "bold")
    s.txt(30, (ytop + ybot) / 2 + 26, label2, 22, "start", G)


# panel 1: speed command
axis(70, 260, "speed command", "u")
s.poly([(X0, 250), (px(0), 250), (px(0), 110), (X1, 110)], 3.0, RD, None, False)
s.txt(px(0) + 14, 100, "step to u at t = 0", 22, "start", RD)

# panel 2: speed of the distance
top2, bot2 = 340, 590
axis(top2, bot2, "speed of the", "distance  −dy/dt")
full = 440
pts = []
for i in range(400):
    t = t0 + (t1 - t0) * i / 399
    v = 0 if t < tau else 1 - math.exp(-(t - tau) / T)
    pts.append((px(t), bot2 - 10 - v * (bot2 - 10 - full)))
s.poly(pts, 3.0, INK, None, False)
s.line(px(0), full, X1, full, 1.6, G, "8,6")
s.txt(X1 - 6, full - 12, "K·u", 24, "end", G, "bold")
y63 = bot2 - 10 - 0.632 * (bot2 - 10 - full)
s.line(px(0), y63, px(tau + T), y63, 1.4, OR, "4,4")
s.line(px(tau + T), y63, px(tau + T), bot2, 1.4, OR, "4,4")
s.txt(px(tau + T) + 10, y63 + 30, "63 %", 22, "start", OR, "bold")
s.arrow(px(0), bot2 + 30, px(tau), bot2 + 30, 2.0, G, None, 10, True)
s.txt(px(tau / 2), bot2 + 60, "τ", 26, "middle", G, "bold")
s.arrow(px(tau), bot2 + 30, px(tau + T), bot2 + 30, 2.0, G, None, 10, True)
s.txt(px(tau + T / 2), bot2 + 60, "T", 26, "middle", G, "bold")

# panel 3: distance
top3, bot3 = 700, 1030
axis(top3, bot3, "distance", "y")
y0, slope = 740, 230          # px, px per second
ypx = lambda t: y0 if t < tau else y0 + slope * ((t - tau) - T * (1 - math.exp(-(t - tau) / T)))
s.poly([(px(t0 + (t1 - t0) * i / 399), ypx(t0 + (t1 - t0) * i / 399)) for i in range(400)], 3.0, INK, None, False)
s.line(X0, y0, X1, y0, 1.4, G, "8,6")
s.txt(X0 + 10, y0 - 12, "y₀", 24, "start", G, "bold")
s.line(px(tau + T), y0, px(t1), y0 + slope * (t1 - tau - T), 1.8, OR, "10,7")
s.txt(px(1.15), ypx(1.15) - 40, "slope −K·u", 24, "start", INK, "bold")
s.circle(px(tau + T), y0, 7, 2.0, OR, OR)
s.line(px(tau + T), y0, px(tau + T), bot3, 1.4, OR, "4,4")
s.arrow(px(0), bot3 + 30, px(tau + T), bot3 + 30, 2.0, OR, None, 10, True)
s.txt(px((tau + T) / 2), bot3 + 62, "θ = τ + T", 26, "middle", OR, "bold")
s.txt(px(tau + T) + 16, y0 - 16, "asymptote crosses y₀ at θ", 22, "start", OR)
s.txt((X0 + X1) / 2 + 300, bot3 + 62, "time t", 24, "middle", G)
s.save(os.path.join(HERE, "ctrl-step-sketch.svg"))
