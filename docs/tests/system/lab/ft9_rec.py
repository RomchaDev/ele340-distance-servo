"""FT9 recorder: logs every change of link, state, controller, setpoint and error ids with its time.
Notes are appended with: python ft9_rec.py note "text"."""
import sys, time, datetime
from api import api
LOG = "../logs/ft9-2026-12-15.txt"
def w(line):
    s = f"{datetime.datetime.now():%H:%M:%S.%f}"[:-3] + "  " + line
    open(LOG, "a", encoding="utf-8").write(s + "\n"); print(s, flush=True)
if len(sys.argv) > 2 and sys.argv[1] == "note":
    w("NOTE " + " ".join(sys.argv[2:])); sys.exit()
last = None
while True:
    try:
        s = api("status", 8773)["result"]; l = s.get("live") or {}
        e = api("errors", 8773)["result"]
        act = sorted(x["name"] for x in e["entries"] if x["active"])
        lat = sorted(x["name"] for x in e["entries"] if x.get("latched") and not x["active"])
        k = (s.get("connected"), s.get("zero"), s.get("running"), l.get("state_name"), l.get("controller"),
             l.get("setpoint_mm"), tuple(act), tuple(lat))
        if k != last:
            w(f"link={k[0]} zero={k[1]} running={k[2]} state={k[3]} ctrl={k[4]} sp={k[5]} "
              f"dist={l.get('distance_mm')} pos={l.get('linmot_mm')} active={list(k[6])} latched={list(k[7])}")
            last = k
    except Exception as ex:
        if last != "down": w(f"app not answering: {ex.__class__.__name__}"); last = "down"
    time.sleep(0.2)
