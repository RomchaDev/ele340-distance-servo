import os, sys
sys.path.insert(0, r'C:/Users/roman/.claude/skills/ele340-report-writing/scripts')
from sym import P, G, INK
GR = "#2e8b3e"; RD = "#c0392b"; CU = "#b35a00"
s = P(1660, 910)
def cur(x, y, t, col=CU): s.txt(x, y, t, 22, "middle", col, "bold")
def arr(x1, y1, x2, y2, col=INK): s.arrow(x1, y1, x2, y2, 2.6, col, None, 14)

# 24 V input and LM22670
s.o.append('<circle cx="30" cy="345" r="10" fill="#fff" stroke="#15305c" stroke-width="2.6"/>')
s.txt(22, 310, "24 V", 28, "start", INK, "bold")
arr(40, 345, 178, 345)
cur(112, 382, "S: 51.9 mA"); cur(112, 408, "C: 65.0 mA")
s.box(180, 290, 220, 110, ["U1", "LM22670"], 26)
arr(400, 345, 558, 345); cur(479, 333, "S: 174.2 mA"); cur(479, 375, "C: 218.2 mA")

# V5 bus
s.line(560, 125, 560, 765, 3.0)
s.dot(560, 345); s.txt(572, 440, "V5", 28, "start", INK, "bold")

# MC33275 and V3.3_D
arr(560, 125, 688, 125); cur(624, 112, "38.8 mA")
s.box(690, 70, 240, 110, ["U2", "MC33275"], 26)
s.line(930, 125, 1010, 125, 2.6); s.line(1010, 125, 1010, 390, 3.0)
s.txt(938, 108, "V3.3_D", 24, "start", INK, "bold")
s.dot(1010, 260); arr(1010, 260, 1108, 260); cur(1059, 247, "38.1 mA")
s.box(1110, 215, 250, 90, ["U3 ADM3488", "RS-422 transceiver"], 22)
arr(1360, 260, 1430, 260); cur(1395, 247, "37 mA")
s.box(1432, 200, 220, 120, ["Line termination", "59.7 Ω (R3 || R1", "|| R_IN, remote)"], 20)
arr(1010, 390, 1108, 390); cur(1059, 377, "0.07 mA*")
s.box(1110, 348, 250, 84, ["Stop button SW1,", "pull-up R6, 47 kΩ"], 22)

# REF2033, V3.3_A and VBIAS
s.dot(560, 525); arr(560, 525, 688, 525); cur(624, 512, "2.46 mA")
s.box(690, 480, 240, 130, ["U4", "REF2033"], 26)
s.line(930, 505, 1010, 505, 2.6); s.line(1010, 505, 1010, 675, 3.0)
s.txt(938, 488, "V3.3_A", 24, "start", INK, "bold")
s.dot(1010, 550); arr(1010, 550, 1108, 550); cur(1059, 537, "2.0 mA")
s.box(1110, 510, 250, 80, ["U5 MAX7407", "filter"], 22)
arr(1010, 675, 1108, 675); cur(1059, 662, "0.07 mA")
s.box(1110, 635, 250, 80, ["U6 LT1789", "amplifier"], 22)
s.line(900, 610, 900, 800, 2.6); arr(900, 800, 1108, 800)
s.txt(912, 786, "VBIAS", 24, "start", INK, "bold"); cur(1040, 787, "0.03 mA")
s.box(1110, 760, 270, 80, ["VBIAS divider", "R11 + RP1 + R12"], 22)

# loads on V5 outside the regulators
s.dot(560, 605); arr(560, 605, 412, 605); cur(486, 592, "100 mA")
s.box(140, 560, 270, 90, ["Discovery board", "and shield"], 22)
s.dot(560, 765); arr(560, 765, 412, 765, GR); cur(486, 752, "33 mA", GR)
s.box(140, 720, 270, 90, ["Distance sensor", "(on J3)"], 22, None, 2.6, GR, GR)
arr(560, 765, 638, 765, RD); cur(599, 752, "77 mA", RD)
s.box(640, 720, 230, 90, ["LinMot card", "(socket MB3)"], 22, None, 2.6, RD, RD)

# legend and notes
s.txt(1650, 36, "Red = control node only", 22, "end", RD, "bold")
s.txt(1650, 66, "Green = sensor node only", 22, "end", GR, "bold")
s.txt(1650, 96, "Orange = typical current", 22, "end", CU, "bold")
s.txt(20, 890, "S = sensor node, C = control node.   * Only while SW1 is pressed.", 20, "start", G)
s.save("cur-rail-loads.svg")
