"""C1: the state indicator with a warning only (short sensor node reset after Clear)."""
import time, subprocess, sys, winsound
from api import api
P = 8773
IMG = r"C:\personal\ele340-distance-servo\docs\images\final-tests"
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
api("errors_clear", P); time.sleep(1.0)
e = api("errors", P)["result"]; note(f"C1: errors cleared: active={e['active']} latched={e['latched']}")
api("screenshot", P, path=f"{IMG}\\ft9-c1-normal-badge.png", part="window")
note("act: C1: short press of the sensor node RESET (stopped)")
for _ in range(2): winsound.Beep(1500, 150); time.sleep(0.1)
while not api("errors", P)["result"]["active"] & 256: time.sleep(0.05)
api("screenshot", P, path=f"{IMG}\\ft9-c1-warning-badge.png", part="window")
e = api("errors", P)["result"]
note(f"C1: warning only: active={e['active']} latched={e['latched']} entries={[x['name'] for x in e['entries']]}")
for _ in range(5): winsound.Beep(1500, 150); time.sleep(0.1)
