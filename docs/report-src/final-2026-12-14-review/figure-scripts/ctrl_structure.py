"""Structure of the flagship controller on the control node (one computation every 10 ms)."""
import os, sys
sys.path.insert(0, r"C:\Users\roman\.claude\skills\ele340-report-writing\scripts")
from blockstyle import new, box, solid, tag, hop, legend, INK, RD, GR, G

s = new(1500, 930)
legend(s, 20, 34, [("box", GR, "sensor node"), ("box", RD, "control node"), ("box", G, "LinMot drive, PC")])

box(s, 20, 90, 270, 110, "Sensor node", ["reading y, 10 ms"], GR, bullets=False)
box(s, 20, 240, 270, 110, "LinMot drive", ["position p (pulses)"], G, bullets=False)
box(s, 20, 600, 270, 110, "PC or panel", ["setpoint r"], G, bullets=False)

box(s, 370, 90, 500, 260, "Kalman filter", [
    "state: distance d, target speed v",
    "input: own travel K·Δp, 70 ms late",
    "output: estimates of d and v"], RD, lh=36)
box(s, 370, 400, 500, 150, "Smith predictor", [
    "own travel not yet in the reading",
    "K·(p − p 70 ms ago)"], RD, lh=36)
box(s, 370, 600, 500, 190, "Setpoint profile", [
    "trapezoid: 400 mm/s, 3000 mm/s²",
    "path rp, its speed vr"], RD, lh=36)

box(s, 950, 90, 530, 260, "Target prediction", [
    "vc = v, deadband, cap 30 mm/s",
    "m = d + vc·τ − Smith",
    "feed-forward ff = vc / K"], RD, lh=36)
box(s, 950, 400, 530, 190, "Shaped P", [
    "e = m − rp, deadband ½ sensor step",
    "½ Kp up to 10 mm (target still)",
    "2 Kp beyond 20 mm"], RD, lh=36)
box(s, 950, 640, 530, 190, "Output", [
    "u = slew(P + ff) − vr / K",
    "slew 1000 mm/s² below 60 mm/s",
    "limit ±500 mm/s"], RD, lh=36)

solid(s, 290, 145, 370, 145, GR)
solid(s, 290, 295, 370, 295, G)
hop(s, [(155, 350), (155, 475), (370, 475)], [], G)
solid(s, 290, 655, 370, 655, G)

solid(s, 870, 220, 950, 220, RD); tag(s, 910, 205, "d, v", RD)
hop(s, [(870, 475), (910, 475), (910, 315), (950, 315)], [], RD)
solid(s, 1215, 350, 1215, 400, RD); tag(s, 1250, 378, "m", RD)
hop(s, [(870, 655), (910, 655), (910, 540), (950, 540)], [], RD); tag(s, 910, 600, "rp", RD)
solid(s, 870, 750, 950, 750, RD); tag(s, 910, 735, "vr", RD)
solid(s, 1215, 590, 1215, 640, RD)
solid(s, 1215, 830, 1215, 900, RD)
s.txt(1195, 885, "speed command u to the LinMot drive", 24, "end", RD, "bold")
s.save("ctrl-structure.svg")
