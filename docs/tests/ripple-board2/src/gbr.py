# Minimal Gerber X2 reader for KiCad output: tracks (D01 lines/arcs), flashes (D03), regions (G36/G37), with TO.N / TO.P attributes.
import re, math
def parse(path):
    txt = open(path).read()
    ap = {}; macros = {}
    for m in re.finditer(r"%AD D(\d+)([A-Za-z_]+),?([^*]*)\*%".replace(" ", ""), txt):
        ap[int(m.group(1))] = (m.group(2), [float(v) for v in m.group(3).split("X") if v])
    toks = re.findall(r"%[^%]*%|[^*%]+\*", txt)
    x = y = 0.0; cur = None; interp = 1; net = None; pad = None; region = None
    out = dict(tracks=[], flashes=[], regions=[], ap=ap)
    for t in toks:
        t = t.strip()
        if t.startswith("%"):
            body = t[1:-1].rstrip("*")
            if body.startswith("TO.N,"): net = body[5:]
            elif body.startswith("TO.P,"): pad = body[5:].split(",")[:2]
            elif body.startswith("TD"):
                if body in ("TD", "TD*"): net = pad = None
                elif "TO.N" in body: net = None
                elif "TO.P" in body: pad = None
            continue
        t = t.rstrip("*")
        if t in ("G36",): region = [[]]; continue
        if t in ("G37",):
            for r in region:
                if len(r) > 2: out["regions"].append((r, net))
            region = None; continue
        m = re.match(r"^(G0?[123])?(?:X(-?\d+))?(?:Y(-?\d+))?(?:I(-?\d+))?(?:J(-?\d+))?(D0?[123])?$", t)
        md = re.match(r"^D(\d+)$", t)
        if md and int(md.group(1)) >= 10: cur = int(md.group(1)); continue
        if t.startswith("G54D"): cur = int(t[4:]); continue
        if not m: continue
        g, X, Y, I, J, D = m.groups()
        if g: interp = int(g[-1])
        if X is None and Y is None and D is None: continue
        nx = int(X)/1e6 if X is not None else x; ny = int(Y)/1e6 if Y is not None else y
        D = int(D[-1]) if D else 1
        if D == 1:
            if interp == 1: pts = [(x, y), (nx, ny)]
            else:
                cx, cy = x + (int(I)/1e6 if I else 0), y + (int(J)/1e6 if J else 0)
                a0 = math.atan2(y-cy, x-cx); a1 = math.atan2(ny-cy, nx-cx); r = math.hypot(x-cx, y-cy)
                if interp == 2:  # CW
                    while a1 >= a0: a1 -= 2*math.pi
                else:
                    while a1 <= a0: a1 += 2*math.pi
                n = max(4, int(abs(a1-a0)*r*4)); pts = [(cx+r*math.cos(a0+(a1-a0)*k/n), cy+r*math.sin(a0+(a1-a0)*k/n)) for k in range(n+1)]
            if region is not None: region[-1].extend(pts if not region[-1] else pts[1:])
            else:
                for a, b2 in zip(pts, pts[1:]): out["tracks"].append((a, b2, cur, net))
        elif D == 2:
            if region is not None and region[-1]: region.append([])
            if region is not None: region[-1] = [(nx, ny)]
        elif D == 3: out["flashes"].append(((nx, ny), cur, net, pad))
        x, y = nx, ny
    return out
