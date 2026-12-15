"""FT8: ten minutes of following a hand. Clears the latched errors, runs the flagship at 500 mm, logs the state and
the error bits every 0.5 s to logs/long-<date>.jsonl, stops after `minutes` and prints the latched errors.
Beeps: 2 = bring the hand, 1 = seen (starts 3 s later), 5 = done, 3 long = the servo stopped by itself."""

import datetime
import json
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from controller_series import beep, call  # noqa: E402

P = 8773
MINUTES = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
LOG = pathlib.Path(__file__).parent.parent / "logs" / f"long-{datetime.date.today():%Y-%m-%d}.jsonl"

call(P, "op_controller", controller=1)
call(P, "op_home")
while abs(call(P, "status")["live"].get("linmot_mm") or 0.0) > 0.5:
    time.sleep(0.2)
print("hold the hand (or target) 40-80 cm in front of the sensor", flush=True)
beep(2)
seen = None
while True:                                       # start only with something 400-800 mm away for 2 s
    d = call(P, "status")["live"].get("distance_mm")
    if d is not None and 400 <= d <= 800:
        seen = seen or time.time()
        if time.time() - seen >= 2.0:
            break
    else:
        seen = None
    time.sleep(0.1)
beep(1)
time.sleep(3.0)
call(P, "errors_clear")
time.sleep(1.0)
before = call(P, "errors")
call(P, "op_start", setpoint=500.0)
beep(1)
t0, stops = time.time(), 0
with LOG.open("a", encoding="utf-8") as f:
    f.write(json.dumps({"event": "start", "when": datetime.datetime.now().isoformat(timespec="seconds"),
                        "errors_before": before}) + "\n")
    while time.time() - t0 < MINUTES * 60:
        l = call(P, "status")["live"]
        f.write(json.dumps({"t": round(time.time() - t0, 1), "state": l.get("state_name"), "errors": l.get("errors"),
                            "d": l.get("distance_mm"), "p": l.get("linmot_mm")}) + "\n")
        if l.get("state_name") != "running":
            stops += 1
            print(f"{time.time() - t0:.0f} s: servo {l.get('state_name')}", flush=True)
            beep(3, long=True)
            break
        time.sleep(0.5)
    call(P, "op_stop")
    time.sleep(1.5)
    after = call(P, "errors")
    f.write(json.dumps({"event": "end", "when": datetime.datetime.now().isoformat(timespec="seconds"),
                        "seconds": round(time.time() - t0), "errors_after": after}) + "\n")
print("latched after:", [(e["name"], e["active"]) for e in after["entries"]], flush=True)
print("DONE", flush=True)
beep(5)
