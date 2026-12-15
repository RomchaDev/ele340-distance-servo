"""FT6: reading against the scale. Servo stopped, platform at home, so the true distance is the line."""
import json, sys, time, winsound
import numpy as np
from api import api
P = 8773
SEQ = [200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100,
       1000, 900, 800, 700, 600, 500, 400, 300, 200,
       500, 500, 500]
WIN, STEADY_S, STILL_MM, REC_S = 40, 4.0, 2.0, 3.0   # placed: within 40 mm of the line, still to 2 mm for 4 s
out = open(sys.argv[1], "a", encoding="utf-8")
FIRST = int(sys.argv[2]) if len(sys.argv) > 2 else 1     # resume at this step (1-based)

def read():
    l = api("status", P)["result"]["live"]
    return l.get("distance_mm"), l.get("voltage_v"), l.get("linmot_mm")

def beep(n):
    for _ in range(n):
        winsound.Beep(1500, 150); time.sleep(0.1)

api("op_home", P)                        # platform at 0 mm: the true distance is the line
while abs(read()[2] or 0.0) > 0.2:
    time.sleep(0.2)
res = []
for i, line in enumerate(SEQ):
    if i + 1 < FIRST:
        continue
    print(f"[{i+1}/{len(SEQ)}] waiting for the target on {line} mm", flush=True)
    seen = []
    while True:
        d, v, p = read()
        now = time.time()
        if d is not None and abs(d - line) < WIN:
            seen = [(t, x) for t, x in seen if now - t <= STEADY_S] + [(now, d)]
            xs = [x for _, x in seen]
            if now - seen[0][0] >= STEADY_S - 0.2 and max(xs) - min(xs) <= max(2 * STILL_MM, 12.0 * (line / 450.0) ** 2):   # wider far away: noise and output steps
                break
        else:
            seen = []
        time.sleep(0.1)
    beep(1)                               # placement seen: recording, keep still
    ds, vs, t0 = [], [], time.time()
    while time.time() - t0 < REC_S:
        d, v, p = read(); ds.append(d); vs.append(v); time.sleep(0.05)
    r = dict(i=i + 1, line=line, mean=float(np.mean(ds)), std=float(np.std(ds)), v=float(np.mean(vs)),
             linmot=p, n=len(ds), t=time.strftime("%H:%M:%S"))
    res.append(r); out.write(json.dumps(r) + "\n"); out.flush()
    print(f"   {line} mm: read {r['mean']:.1f} (error {r['mean'] - line:+.1f}, std {r['std']:.1f})", flush=True)
    beep(2)
    if i + 1 < len(SEQ):                  # wait until the target has left this line
        while True:
            d, v, p = read()
            if d is None or abs(d - line) >= WIN or SEQ[i + 1] != line and abs(d - SEQ[i + 1]) < WIN:
                break
            time.sleep(0.1)
beep(5)
print("DONE", flush=True)
