import sys
from PIL import Image, ImageDraw, ImageFont
from collections import Counter
src, dst = sys.argv[1], sys.argv[2]
F = "C:/Windows/Fonts/"
def font(b, s): return ImageFont.truetype(F + ("segoeuib.ttf" if b else "segoeui.ttf"), s)
NAVY = (21, 48, 92)

# design rules: DR labels, "largest currents"
im = Image.open(src + "/lay-design-rules.png").convert("RGB"); d = ImageDraw.Draw(im)
grey = Counter(im.crop((540, 184, 724, 217)).getdata()).most_common(3)
grey = [c for c, n in grey if c != (255, 255, 255)][0]
for box, base, text in [((30, 26, 990, 66), (33, 60), "DR1\u2013DR3: track widths"),
                        ((1000, 26, 1500, 66), (1003, 60), "DR4: clearance"),
                        ((1540, 26, 2050, 66), (1543, 60), "DR5: via"),
                        ((30, 866, 1100, 912), (33, 900), "DR6: hole sizes (all from the lab's drill list)")]:
    d.rectangle(box, fill="white"); d.text(base, text, fill=NAVY, font=font(True, 39), anchor="ls")
d.rectangle((536, 180, 930, 222), fill="white")
d.text((540, 209), "largest currents", fill=grey, font=font(False, 35), anchor="ls")
im.save(dst + "/lay-design-rules.png")

# placement: P1-P4 -> PL1-PL4
im = Image.open(src + "/lay-stage-placement.png").convert("RGB"); d = ImageDraw.Draw(im)
OR = (255, 170, 0)
def pill(cx, cy, w, h, text, size):
    d.rounded_rectangle((cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2), radius=h / 2, fill=OR, outline="black", width=3)
    d.text((cx, cy + 1), text, fill="black", font=font(True, size), anchor="mm")
for (cx, cy), t in [((829, 148), "PL1"), ((97, 811), "PL2"), ((905, 1294), "PL3"), ((1087, 902), "PL4")]:
    pill(cx, cy, 104, 70, t, 40)
d.rectangle((770, 12, 1320, 82), fill="white")
x = 780
pill(x + 50, 48, 100, 52, "PL1", 34); x += 100
d.text((x + 18, 48), "\u2013", fill="black", font=font(False, 36), anchor="lm"); x += 52
pill(x + 50, 48, 100, 52, "PL4", 34); x += 100
d.text((x + 18, 50), "placement rules", fill="black", font=font(False, 36), anchor="lm")
im.save(dst + "/lay-stage-placement.png")

# board comparison: orange -> green, titles
im = Image.open(src + "/lay-sensor-socket.png").convert("RGB")
px = im.load(); W, H = im.size
GN = (22, 120, 50); ORG = (211, 84, 0)
for y in range(H):
    for x in range(W):
        r, g, b = px[x, y]
        if g - b > 25 and r - g > 25:
            a = min(1.0, (g - b) / 84.0)
            px[x, y] = tuple(int(max(0, min(255, c + a * (n - o)))) for c, n, o in zip((r, g, b), GN, ORG))
d = ImageDraw.Draw(im)
d.rectangle((0, 0, 1300, 75), fill="white"); d.rectangle((1320, 0, W, 75), fill="white")
d.text((12, 50), "(a) Board 1, control node", fill=(30, 30, 30), font=font(True, 48), anchor="ls")
d.text((1332, 50), "(b) Board 2, sensor node", fill=(30, 30, 30), font=font(True, 48), anchor="ls")
im.save(dst + "/lay-sensor-socket.png")
print("done")
