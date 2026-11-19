"""ctrl-step-sketch: expected response to a speed step, model K e^(-tau s)/s with the firmware's ramp."""
import os, sys
sys.path.insert(0, r"C:/Users/roman/.claude/skills/ele340-report-writing/scripts")
from blockstyle import new, INK, RD, G  # noqa: E402
OR = "#d35400"
HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
s = new(1500, 900)
X0, X1, t0, t1 = 260, 1440, -0.3, 1.2
px = lambda t: X0 + (t - t0) / (t1 - t0) * (X1 - X0)
ramp, dly = 0.12, 0.18          # ramp duration u/a and delay after the pulses (illustration)


def axis(ytop, ybot, l1, l2):
    s.line(X0, ybot, X1, ybot, 1.6, G)
    s.line(px(0), ytop, px(0), ybot, 1.4, G, "6,5")
    s.txt(30, (ytop + ybot) / 2 - 6, l1, 26, "start", INK, "bold")
    s.txt(30, (ytop + ybot) / 2 + 26, l2, 22, "start", G)


axis(60, 300, "speed", "")
s.poly([(X0, 280), (px(0), 280), (px(0), 110), (X1, 110)], 3.0, RD, None, False)
s.poly([(X0, 284), (px(0), 284), (px(ramp), 114), (X1, 114)], 2.4, G, "9,6", False)
s.txt(px(0) + 12, 98, "speed command u", 22, "start", RD)
s.txt(px(ramp) + 14, 160, "LinMot speed, ramped at 2000 mm/s²", 22, "start", G)

top, bot, y0, k = 380, 830, 420, 330     # px per second of slope
def ylin(t):                              # y0 - K p(t) for a ramp of duration `ramp`
    if t < 0: return y0
    if t < ramp: return y0 + k * t * t / (2 * ramp)
    return y0 + k * (t - ramp / 2)
axis(top, bot, "distance", "y")
pts_p = [(px(t0 + (t1 - t0) * i / 399), ylin(t0 + (t1 - t0) * i / 399)) for i in range(400)]
pts_y = [(px(t0 + (t1 - t0) * i / 399), ylin(t0 + (t1 - t0) * i / 399 - dly)) for i in range(400)]
s.poly([p for p in pts_p if p[1] < bot - 5], 2.2, G, "9,6", False)
s.poly([p for p in pts_y if p[1] < bot - 5], 3.0, INK, None, False)
s.line(X0, y0, X1, y0, 1.4, G, "8,6")
s.txt(X0 + 10, y0 - 12, "y₀", 24, "start", G, "bold")
tp, tt = ramp / 2, ramp / 2 + dly
for tc, col in [(tp, G), (tt, OR)]:
    s.circle(px(tc), y0, 7, 2.0, col, col)
    s.line(px(tc), y0, px(tc), bot, 1.3, col, "4,4")
s.line(px(tt), y0, px(1.05), ylin(1.05 - dly), 1.8, OR, "10,7")
s.txt(px(0.62), ylin(0.62 - dly) - 34, "measured distance, slope −K·u", 22, "start", INK, "bold")
s.txt(px(0.62), ylin(0.62) + 75, "y₀ − K·p (pulse count)", 22, "start", G)
s.arrow(px(0), bot + 28, px(tp), bot + 28, 2.0, G, None, 10, True)
s.txt(px(tp / 2), bot + 60, "τ_p", 24, "middle", G, "bold")
s.arrow(px(tp), bot + 28, px(tt), bot + 28, 2.0, OR, None, 10, True)
s.txt(px((tp + tt) / 2) + 40, bot + 60, "τ: delay after the pulses", 24, "start", OR, "bold")
s.save(os.path.join(HERE, "ctrl-step-sketch.svg"))
