"""Report figures for the system integration tests: grids of scope screenshots with a title per panel.

    python make_sys_figs.py IMAGES_DIR OUT_DIR

Each panel is the scope screen without the logo row and the soft-key bar (y 33..455), at its native
800 px width; titles in a 28 px sans font (about 7 pt when the figure is printed at text width).
"""
import os
import sys
from PIL import Image, ImageDraw, ImageFont

IMG, OUT = sys.argv[1], sys.argv[2]
CROP = (0, 33, 800, 455)
TITLE_H = 44
GAP = 16


def font(size, bold=False):
    for n in (["segoeuib.ttf", "arialbd.ttf"] if bold else ["segoeui.ttf", "arial.ttf"]):
        try:
            return ImageFont.truetype("C:/Windows/Fonts/" + n, size)
        except OSError:
            pass
    return ImageFont.load_default()


F = font(28)


def grid(panels, ncols, out_name):
    """panels: list of (relative path under IMG, title)."""
    ims = [Image.open(os.path.join(IMG, p)).convert("RGB").crop(CROP) for p, _ in panels]
    w, h = ims[0].size
    nrows = (len(ims) + ncols - 1) // ncols
    W = ncols * w + (ncols - 1) * GAP
    H = nrows * (TITLE_H + h) + (nrows - 1) * GAP
    out = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(out)
    for i, (im, (_, title)) in enumerate(zip(ims, panels)):
        r, c = divmod(i, ncols)
        x, y = c * (w + GAP), r * (TITLE_H + h + GAP)
        d.text((x + 2, y + 4), title, font=F, fill="black")
        out.paste(im, (x, y + TITLE_H))
    path = os.path.join(OUT, out_name)
    out.save(path)
    print(path, out.size)


os.makedirs(OUT, exist_ok=True)
L = "rs422-link/"
grid([(L + "c2s-frame.png", "(a) Frame, 100 \u00b5s/div"),
      (L + "c2s-delay.png", "(b) DI (control) \u2192 RO (sensor), 2.5 \u00b5s/div"),
      (L + "c2s-edge-fall.png", "(c) Falling edge, 500 ns/div"),
      (L + "c2s-edge-rise.png", "(d) Rising edge, 500 ns/div")], 2, "sys-rs422-c2s.png")
grid([(L + "s2c-frame.png", "(a) Frame, 100 \u00b5s/div"),
      (L + "s2c-delay.png", "(b) DI (sensor) \u2192 RO (control), 2.5 \u00b5s/div"),
      (L + "s2c-edge-fall.png", "(c) Falling edge, 500 ns/div"),
      (L + "s2c-edge-rise.png", "(d) Rising edge, 500 ns/div")], 2, "sys-rs422-s2c.png")
F2 = L + "fault-board2/"
grid([(F2 + "1-ctrl-TX-pair.png", "(a) Control node TX+, TX\u2212 (TP6, TP7)"),
      (F2 + "2-sens-RX-pair.png", "(b) Sensor node RX+, RX\u2212 (TP3, TP4)"),
      (F2 + "3-sens-RX+-and-RO-TP5.png", "(c) Sensor node RX+ and RO (TP5)"),
      (F2 + "4-sens-RX+-and-PD9.png", "(d) Sensor node RX+ and PD9 (USART3 RX)")], 2, "sys-rs422-fault.png")
S = "ripple-system/"
grid([(S + "sens-floor-TG1.png", "(a) Floor TG1\u2013TG1: 12.9 mV"),
      (S + "sens-V5.png", "(b) V5: 12.9 mV"),
      (S + "sens-V3.3D.png", "(c) V3.3_D: 14.5 mV"),
      (S + "sens-floor-TP16.png", "(d) Floor TP16\u2013TP16: 11.3 mV"),
      (S + "sens-V3.3A.png", "(e) V3.3_A: 11.3 mV"),
      (S + "sens-VBIAS.png", "(f) VBIAS: 12.9 mV")], 2, "sys-ripple-sensor.png")
grid([(S + "ctrl-floor-TG2.png", "(a) Floor TG2\u2013TG2: 16.1 mV"),
      (S + "ctrl-V5.png", "(b) V5: 19.3 mV"),
      (S + "ctrl-V3.3D.png", "(c) V3.3_D: 14.5 mV"),
      (S + "ctrl-floor-TP16.png", "(d) Floor TP16\u2013TP16: 14.5 mV"),
      (S + "ctrl-V3.3A.png", "(e) V3.3_A: 16.1 mV"),
      (S + "ctrl-VBIAS.png", "(f) VBIAS: 16.1 mV")], 2, "sys-ripple-control.png")
grid([(S + "sens-V3.3A-usb-standing.png", "(a) V3.3_A, LinMot standing: 9.7 mV"),
      (S + "sens-V3.3A-moving.png", "(b) V3.3_A, LinMot moving: 11.3 mV"),
      (S + "sens-VBIAS-usb-standing.png", "(c) VBIAS, LinMot standing: 12.9 mV"),
      (S + "sens-VBIAS-moving.png", "(d) VBIAS, LinMot moving: 12.9 mV")], 2, "sys-ripple-moving.png")
B = "ripple-bench/"
grid([(B + "b1-floor-TG2.png", "(a) Board 1, floor TG2: 4.8 mV"),
      (B + "b2-floor-TG1.png", "(b) Board 2, floor TG1: 4.8 mV"),
      (B + "b1-V5.png", "(c) Board 1, V5: 6.4 mV"),
      (B + "b2-V5.png", "(d) Board 2, V5: 4.8 mV"),
      (B + "b1-V3.3D.png", "(e) Board 1, V3.3_D: 4.8 mV"),
      (B + "b2-V3.3D.png", "(f) Board 2, V3.3_D: 6.4 mV")], 2, "sys-ripple-bench-digital.png")
grid([(B + "b1-floor-TP16.png", "(a) Board 1, floor TP16: 4.8 mV"),
      (B + "b2-floor-TP16.png", "(b) Board 2, floor TP16: 4.8 mV"),
      (B + "b1-V3.3A.png", "(c) Board 1, V3.3_A: 4.8 mV"),
      (B + "b2-V3.3A.png", "(d) Board 2, V3.3_A: 4.8 mV"),
      (B + "b1-VBIAS.png", "(e) Board 1, VBIAS: 6.4 mV"),
      (B + "b2-VBIAS.png", "(f) Board 2, VBIAS: 4.8 mV")], 2, "sys-ripple-bench-analog.png")
im = Image.open(os.path.join(IMG, S + "sens-swnode.png")).convert("RGB").crop(CROP)
im.save(os.path.join(OUT, "sys-buck-swnode.png"))
print(os.path.join(OUT, "sys-buck-swnode.png"), im.size)
