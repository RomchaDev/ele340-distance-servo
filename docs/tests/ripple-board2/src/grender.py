# Render a 2-layer KiCad Gerber set (F.Cu, B.Cu, edge, drills) to a PIL image, front edge up. Returns image + mm->px mapper + pad centres.
import sys, re, math, collections
sys.path.insert(0, "."); import gbr
from PIL import Image, ImageDraw
def drills(path):
    tools = {}; cur = None; out = []
    for ln in open(path):
        m = re.match(r"T(\d+)C([\d.]+)", ln)
        if m: tools[m.group(1)] = float(m.group(2)); continue
        m = re.match(r"T(\d+)$", ln.strip())
        if m: cur = m.group(1); continue
        m = re.match(r"X(-?[\d.]+)Y(-?[\d.]+)", ln)
        if m and cur: out.append((float(m.group(1)), float(m.group(2)), tools[cur]))
    return out
def render(files, S=20, margin=4):
    e = gbr.parse(files["edge"])
    xs = [p[0] for t in e["tracks"] for p in t[:2]]; ys = [p[1] for t in e["tracks"] for p in t[:2]]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    W, H = int((x1-x0+2*margin)*S), int((y1-y0+2*margin)*S)
    P = lambda p: ((p[0]-x0+margin)*S, (y1-p[1]+margin)*S)
    img = Image.new("RGB", (W, H), "white")
    base = Image.new("RGBA", (W, H), (0, 0, 0, 0)); d0 = ImageDraw.Draw(base)
    d0.rectangle([P((x0, y1)), P((x1, y0))], fill=(250, 248, 242, 255), outline=(60, 60, 60, 255), width=max(2, S//8))
    img.paste(base, (0, 0), base)
    pads = collections.defaultdict(list)
    def layer(g, pour, trk, pad):
        im = Image.new("RGBA", (W, H), (0, 0, 0, 0)); d = ImageDraw.Draw(im)
        for r, n in g["regions"]: d.polygon([P(p) for p in r], fill=pour)
        def flash(p, c, col):
            k, a = g["ap"][c]; cx, cy = P(p)
            if k == "C": r = a[0]/2*S; d.ellipse([cx-r, cy-r, cx+r, cy+r], fill=col)
            elif k in ("R", "O"):
                w, h = a[0]/2*S, a[1]/2*S
                d.rounded_rectangle([cx-w, cy-h, cx+w, cy+h], radius=(min(w, h) if k == "O" else 0), fill=col)
            elif k == "RoundRect":
                rr = a[0]; c4 = a[1:9]; w = max(abs(v) for v in c4[0::2]) + rr; h = max(abs(v) for v in c4[1::2]) + rr
                d.rounded_rectangle([cx-w*S, cy-h*S, cx+w*S, cy+h*S], radius=rr*S, fill=col)
            else: d.ellipse([cx-S, cy-S, cx+S, cy+S], fill=col)
        for a, b, c, n in g["tracks"]:
            k, ap = g["ap"][c]
            if k != "C" or ap[0] <= 0: continue
            w = ap[0]*S; pa, pb = P(a), P(b)
            d.line([pa, pb], fill=trk, width=max(1, int(round(w))))
            for q in (pa, pb): d.ellipse([q[0]-w/2, q[1]-w/2, q[0]+w/2, q[1]+w/2], fill=trk)
        for p, c, n, pd in g["flashes"]:
            flash(p, c, pad)
            if pd: pads[pd[0]].append(p)
        return im
    B = gbr.parse(files["B"]); F = gbr.parse(files["F"])
    ib = layer(B, (150, 180, 230, 70), (60, 105, 200, 200), (60, 105, 200, 200)); img.paste(ib, (0, 0), ib)
    iF = layer(F, (235, 175, 165, 80), (200, 50, 40, 235), (200, 50, 40, 235)); img.paste(iF, (0, 0), iF)
    d = ImageDraw.Draw(img)
    for f in files["drl"]:
        for x, y, dia in drills(f):
            cx, cy = P((x, y)); r = dia/2*S; d.ellipse([cx-r, cy-r, cx+r, cy+r], fill="white", outline=(90, 90, 90))
    return img, P, pads, (x0, x1, y0, y1)
