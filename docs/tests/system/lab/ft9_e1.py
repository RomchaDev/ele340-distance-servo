"""E1 check: control node USER button held 5 s; logs the state every ~50 ms from the press beep to 4 s after release."""
import time, subprocess, sys, winsound
from api import api
P = 8773
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
note("E1 check: hold the control node USER button from the two beeps until the long beep (5 s)")
time.sleep(3.0)
for _ in range(2): winsound.Beep(1500, 150); time.sleep(0.1)
t0 = time.perf_counter(); seen = []; released = False; last = None
while time.perf_counter() - t0 < 9.0:
    if not released and time.perf_counter() - t0 >= 5.0:
        winsound.Beep(1000, 700); released = True; note(f"E1 check: release beep at {time.perf_counter() - t0:.2f} s")
    s = api("status", P)["result"]["live"].get("state_name")
    if s != last:
        seen.append((round(time.perf_counter() - t0, 2), s)); last = s
    time.sleep(0.03)
note(f"E1 check: state changes (s after the press beep): {seen}")
if api("status", P)["result"]["live"].get("state_name") == "running":
    api("stop", P)
print(seen, flush=True)
