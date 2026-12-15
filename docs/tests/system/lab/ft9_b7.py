"""B7 again: control node USER held 3 s while running (test build: 20 ms stall at the end of the hold)."""
import time, subprocess, sys, winsound
from api import api
P = 8773
IMG = r"C:\personal\ele340-distance-servo\docs\images\final-tests"
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
api("op_start", P, setpoint=500); time.sleep(4.0)
note("act: B7 again: control node USER held 3 s while running")
for _ in range(2): winsound.Beep(1500, 150); time.sleep(0.1)
t0 = time.perf_counter(); seen = []; last = None; shot = False; rel = False
while time.perf_counter() - t0 < 7.0:
    if not rel and time.perf_counter() - t0 >= 3.0:
        winsound.Beep(1000, 700); rel = True
    s = api("status", P)["result"]["live"]; a = api("errors", P)["result"]["active"]
    k = (s.get("state_name"), bool(a & 1024))
    if k != last: seen.append((round(time.perf_counter() - t0, 2),) + k); last = k
    if a & 1024 and not shot:
        api("screenshot", P, path=f"{IMG}\\ft9-b7-missed-deadline.png", part="window"); shot = True
    time.sleep(0.03)
note(f"B7: changes (s after the press beep; state, missed deadline): {seen}")
api("op_stop", P); time.sleep(1.0); api("op_home", P); time.sleep(3.0)
for _ in range(5): winsound.Beep(1500, 150); time.sleep(0.1)
