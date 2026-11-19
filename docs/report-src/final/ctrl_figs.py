"""Control chapter figures: ctrl-loop (block diagram) and ctrl-step-sketch (expected step response)."""
import math
import os
import sys

sys.path.insert(0, r"C:/Users/roman/.claude/skills/ele340-report-writing/scripts")
from blockstyle import new, box, solid, tag, legend, INK, RD, GR, G, BODY  # noqa: E402

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
import builtins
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
box(s, 660, Y - 60, 250, 120, "1 / s", ["speed → position"], G, center=True, ty=50, tsize=30)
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

