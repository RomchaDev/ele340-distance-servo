"""Crop the triggered capture of the frequency change and annotate it (fw-timer-test-change.png).
Screen coordinates (800 x 480 screenshot, 200 us/div = 64 px): marker spike x = 178, PB4 rising
edges at x = 95 (start of the running 400 us period), 223 (restart), 288 (end of the first 200 us period)."""
import math
from PIL import Image, ImageDraw, ImageFont

K = 2
X0, Y0 = 0, 33
im = Image.open("cap2_change.png").convert("RGB").crop((X0, Y0, 660, 453))
im = im.resize((im.width * K, im.height * K), Image.NEAREST)
d = ImageDraw.Draw(im)
OR = "#ff9f1a"
font = ImageFont.truetype(r"C:\Windows\Fonts\segoeuib.ttf", 26)


def X(x):
    return (x - X0) * K


def Y(y):
    return (y - Y0) * K


def arrow(x1, y1, x2, y2, w=3, head=16):
    d.line([(x1, y1), (x2, y2)], fill=OR, width=w)
    a = math.atan2(y2 - y1, x2 - x1)
    for s in (-1, 1):
        d.line([(x2, y2), (x2 - head * math.cos(a + s * 0.45), y2 - head * math.sin(a + s * 0.45))], fill=OR, width=w)


def span(xa, xb, y, text, above=True):
    arrow(xa + 20, y, xa, y)
    arrow(xb - 20, y, xb, y)
    d.line([(xa, y), (xb, y)], fill=OR, width=3)
    tw = d.textlength(text, font=font)
    ty = y - 38 if above else y + 8
    d.text(((xa + xb - tw) / 2, ty), text, font=font, fill=OR)


xm, xs, xr, xe = X(178), X(95), X(223), X(288)
# the marker: dashed line up to PB4 and a label with an arrow
for yy in range(Y(285), Y(240), -14):
    d.line([(xm, yy), (xm, yy - 7)], fill=OR, width=2)
d.text((xm + 70, Y(300)), "PE9 high for 4.1 \u00b5s:", font=font, fill=OR)
d.text((xm + 70, Y(300) + 32), "new values written", font=font, fill=OR)
arrow(xm + 64, Y(300) + 22, xm + 8, Y(290))
# periods
span(xs, xr, Y(130), "running: 400 \u00b5s")
span(xr, xe, Y(130), "new: 200 \u00b5s", above=False)
span(xm, xr, Y(250), "140 \u00b5s", above=False)
im.save("fw-timer-test-change.png")
print("wrote", im.size)
