"""Stack the three scope screenshots of the timer test into one figure (fw-timer-test-freq.png)."""
from PIL import Image, ImageDraw, ImageFont

K = 2                                           # upscale factor (nearest neighbour keeps the scope pixels)
STRIPS = [("cap1_2k5.png", "2.5 kHz", "2.4999 kHz", "400.02 \u00b5s", "50.00 %"),
          ("cap1_5k.png", "5 kHz", "5.000 kHz", "200.01 \u00b5s", "50.00 %"),
          ("cap1_10k.png", "10 kHz", "9.999 kHz", "100.01 \u00b5s", "50.00 %")]
WAVE = (18, 168, 658, 352)                      # graticule rows around the trace
HEAD = (18, 33, 658, 50)                         # channel scale and time base
AXIS = (18, 437, 658, 453)                      # time labels
LABEL_W = 270
font_b = ImageFont.truetype(r"C:\Windows\Fonts\segoeuib.ttf", 34)
font = ImageFont.truetype(r"C:\Windows\Fonts\segoeui.ttf", 30)


def crop(im, box):
    c = im.crop(box)
    return c.resize((c.width * K, c.height * K), Image.NEAREST)


ims = [Image.open(s[0]).convert("RGB") for s in STRIPS]
head = crop(ims[0], HEAD)
axis = crop(ims[0], AXIS)
waves = [crop(im, WAVE) for im in ims]
gap = 10
W = LABEL_W + waves[0].width
H = head.height + sum(w.height for w in waves) + gap * 2 + axis.height
out = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(out)
d.rectangle([0, 0, LABEL_W - 1, head.height - 1], fill="black")
out.paste(head, (LABEL_W, 0))
y = head.height
for (f, when, freq, per, duty), w in zip(STRIPS, waves):
    out.paste(w, (LABEL_W, y))
    d.rectangle([0, y, LABEL_W - 1, y + w.height - 1], fill="black")
    ty = y + w.height // 2 - 78
    d.text((24, ty), when, font=font_b, fill="#ffffff")
    for i, t in enumerate((freq, per, duty)):
        d.text((24, ty + 48 + i * 36), t, font=font, fill="#f5d300")
    y += w.height + gap
out.paste(axis, (LABEL_W, y - gap))
d.rectangle([0, y - gap, LABEL_W - 1, y - gap + axis.height - 1], fill="black")
out.save("fw-timer-test-freq.png")
print("wrote", out.size)
