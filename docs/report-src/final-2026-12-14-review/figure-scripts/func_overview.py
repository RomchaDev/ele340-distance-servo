import sys
sys.path.insert(0, r"C:\Users\roman\.claude\skills\ele340-report-writing\scripts")
from blockstyle import new, box, solid, tag, legend, hop, INK, RD, GR, G, BODY
s = new(1500, 1000)
legend(s, 40, 40, [("box", GR, "sensor node"), ("box", RD, "control node"), ("box", INK, "other modules and parts")])
# movable platform
s.rect(380, 80, 770, 300, 2.4, INK, None, "#ffffff")
s.txt(400, 118, "Movable platform", 26, "start", INK, "bold")
box(s, 410, 145, 300, 200, "Sensor node (M1)", ["A, C, F, H"], GR, center=True, ty=80)
box(s, 810, 145, 300, 200, "Distance sensor", [], INK, center=True, ty=108)
solid(s, 810, 245, 712, 245)
s.txt(761, 232, "analog", 21, "middle", G, "bold")
# target
box(s, 1270, 145, 200, 200, "Target", [], INK, center=True, ty=108)
s.line(1110, 245, 1270, 245, 2.4, G, "10,7")
s.txt(1210, 232, "infrared", 21, "middle", G, "bold")
s.arrow(1290, 115, 1430, 115, 2.4, INK, None, 13, True)
s.txt(1360, 98, "moves", 21, "middle", G, "bold")
# fixed frame and linear motor
s.line(640, 505, 1480, 505, 2.2, G); s.line(640, 545, 1480, 545, 2.2, G)
s.txt(1478, 580, "fixed frame", 21, "end", G, "bold")
box(s, 700, 455, 330, 140, "Linear motor (M4)", ["B"], INK, center=True, ty=55)
solid(s, 865, 455, 865, 382)
s.txt(880, 425, "moves the platform", 21, "start", G, "bold")
# 24 V supply
box(s, 40, 470, 260, 120, "24 V supply", ["H"], INK, center=True, ty=48)
# control node, PC application, LinMot drive
box(s, 380, 690, 380, 160, "Control node (M2)", ["A, B, C, E, F, H"], RD, center=True, ty=62)
box(s, 40, 690, 260, 160, "PC application", ["(M5)", "C, D, F, G"], INK, center=True, ty=50, lh=36)
box(s, 900, 690, 330, 160, "LinMot drive (M3)", ["B"], INK, center=True, ty=62)
s.arrow(300, 770, 380, 770, 2.6, INK, None, 14, True)
s.txt(340, 756, "USB", 21, "middle", G, "bold")
solid(s, 760, 770, 900, 770)
s.txt(830, 756, "step +", 21, "middle", G, "bold"); s.txt(830, 800, "direction", 21, "middle", G, "bold")
solid(s, 1000, 690, 1000, 597)
s.txt(1015, 660, "motor current", 21, "start", G, "bold")
# RS-422 and 24 V through the DA15 cable
s.arrow(560, 690, 560, 347, 2.6, INK, None, 14, True)
s.txt(542, 410, "RS-422 link and 24 V", 21, "end", G, "bold")
s.txt(542, 438, "(DA15 cable)", 21, "end", G, "bold")
# 24 V wiring
s.line(300, 530, 440, 530, 2.6, INK); solid(s, 440, 530, 440, 688)
s.dot(440, 630)
hop(s, [(440, 630), (1180, 630), (1180, 688)], [560, 1000])
s.txt(320, 518, "24 V", 21, "start", G, "bold")
# stop button
s.circle(570, 940, 26, 2.6, RD); s.circle(570, 940, 13, 2.6, RD)
solid(s, 570, 912, 570, 852, RD)
s.txt(610, 950, "Stop button SW1", 24, "start", RD, "bold")
s.save("funksjonsoversikt.svg")
