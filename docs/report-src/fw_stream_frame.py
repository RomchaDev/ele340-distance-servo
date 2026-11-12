"""RS-422 stream frame (top) and the payloads of the three messages (bottom).
Cell width proportional to the number of bits; navy = header, blue = data, grey = checksum."""
import os
import sys

sys.path.insert(0, r"C:\Users\roman\.claude\skills\ele340-report-writing\scripts")
from blockstyle import new, legend, INK, BL, G, BODY, TINT  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
s = new(1500, 560)
U = 12                                      # px per bit
X0 = 290                                    # frame starts here


def cell(x, y, bits, title, sub, col, w=None):
    w = w if w is not None else bits * U
    s.rect(x, y, w, 76, 2.4, col, None, TINT.get(col, "#ffffff"))
    s.txt(x + w / 2, y + 32, title, 24, "middle", col, "bold")
    s.txt(x + w / 2, y + 62, sub, 22, "middle", G)
    return x + w


def label(y, title, sub):
    s.txt(20, y + 32, title, 26, "start", INK, "bold")
    s.txt(20, y + 62, sub, 22, "start", G)


legend(s, 20, 34, [("box", INK, "header"), ("box", BL, "data"), ("box", G, "checksum")], size=23)
s.txt(1480, 37, "cell width = number of bits", 23, "end", G)

# frame
FY = 80
label(FY, "Frame", "6 + LEN bytes")
x = X0
for t in ("START", "TYPE", "SEQ", "LEN"):
    x = cell(x, FY, 8, t, "8 bits", INK)
px = x
x = cell(x, FY, 0, "PAYLOAD", "LEN x 8 bits", BL, w=300)
pe = x
cell(x, FY, 16, "CRC", "16 bits, low first", G, w=230)

# payloads, from the payload's start
rows = [("Voltage", "TYPE 0x01, LEN 2", [(16, "voltage", "uint16, 0.1 mV")]),
        ("Acceleration", "TYPE 0x03, LEN 6", [(16, "x [mg]", "int16, 16 bits"), (16, "y [mg]", "int16, 16 bits"),
                                              (16, "z [mg]", "int16, 16 bits")]),
        ("Sensor status", "TYPE 0x02, LEN 3", [(8, "state", "8 bits"), (16, "accel errors", "uint16, 16 bits")])]
y = 220
widest = px
for title, sub, cells in rows:
    label(y, title, sub)
    x = px
    for bits, t, st in cells:
        x = cell(x, y, bits, t, st, BL)
    widest = max(widest, x)
    y += 100
s.line(px, FY + 76, px, 220, 2.0, G, "8,6")
s.line(pe, FY + 76, widest, 320, 2.0, G, "8,6")
s.txt(20, 540, "Payload values little-endian (low byte first)", 22, "start", G)

s.save(os.path.join(HERE, "fw-stream-frame.svg"))
