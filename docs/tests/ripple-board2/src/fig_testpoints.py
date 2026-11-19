# Test-point map of the second GRSN board (drawn from its production Gerbers), for the ripple test.
# Run from this folder: python fig_testpoints.py  -> ../board2-testpoints.png
import os, sys
here = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, here); os.chdir(here)
from grender import render
from PIL import ImageDraw, ImageFont
A = "gerbers/ELE340_GRSN_Artem-"
img, P, pads, bb = render(dict(F=A + "F_Cu.gbr", B=A + "B_Cu.gbr", edge=A + "Edge_Cuts.gbr", drl=[A + "PTH.drl", A + "NPTH.drl"]), 16)
d = ImageDraw.Draw(img, "RGBA")
B = ImageFont.truetype("C:/Windows/Fonts/segoeuib.ttf", 34); T = ImageFont.truetype("C:/Windows/Fonts/segoeui.ttf", 30)
def c(ref, pin=None):
    ps = pads[ref]; x = sum(p[0] for p in ps) / len(ps); y = sum(p[1] for p in ps) / len(ps); return P((x, y))
def mark(ref, text, col, dx, dy):
    x, y = c(ref); r = 26
    d.ellipse([x - r - 4, y - r - 4, x + r + 4, y + r + 4], outline='white', width=16)
    d.ellipse([x - r, y - r, x + r, y + r], outline=col, width=8)
    tx, ty = x + dx, y + dy; w = d.textlength(text, font=B)
    d.line([(x, y), (tx + w / 2, ty + 22)], fill=col, width=4)
    d.rounded_rectangle([tx - 8, ty - 4, tx + w + 8, ty + 46], radius=8, fill=(255, 255, 255, 240), outline=col, width=3)
    d.text((tx, ty), text, font=B, fill=col)
RAIL = (30, 130, 50); GND = (21, 48, 92); PWR = (211, 84, 0)
mark("TP1", "TP1  V5", RAIL, -420, -130)
mark("TP2", "TP2  V3.3_D", RAIL, -420, -120)
mark("TP10", "TP10  V3.3_A", RAIL, 40, 60)
mark("TP11", "TP11  VBIAS", RAIL, -480, -80)
mark("TP16", "TP16  GND (analog side)", GND, -120, 80)
mark("TG1", "TG1  GND (digital side)", GND, 60, 60)
mark("TG2", "TG2  GND (next to the buck)", GND, -560, 60)
# J1 polarity and JMP1
x1, y1 = P((137.2, -50.6)); x2, y2 = P((133.8, -50.6))
d.text((x1 - 14, y1 - 92), "+", font=B, fill=PWR); d.text((x2 - 10, y2 - 92), "−", font=B, fill=PWR)
xa, ya = P((140.5, -56.0)); xb, yb = P((138.0, -56.0))
d.rounded_rectangle([xb - 22, ya - 20, xa + 22, ya + 20], radius=10, outline=PWR, width=6)
lab = "J1: + on the square pad (24 V)   JMP1: jumper on the middle pin and the pin next to it (2–3)"
img2 = img.crop((0, 0, img.width, img.height))
from PIL import Image
out = Image.new("RGB", (img.width, img.height + 70), "white"); out.paste(img2, (0, 70))
ImageDraw.Draw(out).text((10, 14), lab, font=T, fill=PWR)
out.save(os.path.join(here, "..", "board2-testpoints.png")); print(out.size)
