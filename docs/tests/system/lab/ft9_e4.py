"""E4 again: control node USER clicked with no zero taken; nothing may start, the controller stays."""
import time, subprocess, sys, winsound
from api import api
P = 8773
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
note("act: E4 again: control node USER clicked with no zero taken")
for _ in range(2): winsound.Beep(1500, 150); time.sleep(0.1)
t0 = time.perf_counter(); seen = []; last = None
while time.perf_counter() - t0 < 8.0:
    s = api("status", P)["result"]; k = (s["live"].get("state_name"), s["live"].get("controller"), s.get("zero"))
    if k != last: seen.append((round(time.perf_counter() - t0, 2),) + k); last = k
    time.sleep(0.05)
note(f"E4: changes (s after the beep; state, controller, zero): {seen}")
for _ in range(5): winsound.Beep(1500, 150); time.sleep(0.1)
