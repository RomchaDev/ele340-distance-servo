"""Fault injection with the test builds: C4 sensor node fault, B7 missed deadline while running."""
import time, subprocess, sys, winsound
from api import api
P = 8773
IMG = r"C:\personal\ele340-distance-servo\docs\images\final-tests"
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
def beep(n, ms=150):
    for _ in range(n): winsound.Beep(1500, ms); time.sleep(0.1)
def errs(): return api("errors", P)["result"]
def names(e): return [x["name"] for x in e["entries"] if x["active"]]
note("fault injection: waiting for the zero (re-home, then hold the sensor node USER until all five LEDs light)")
while not api("status", P)["result"].get("zero"): time.sleep(0.3)
time.sleep(4.0); beep(3, 400); time.sleep(2.0)
note("act: C4a: sensor node USER held 2 s (test build: sensor node fault)"); beep(2); time.sleep(2.0); winsound.Beep(1000, 700)
t0 = time.time()
while not errs()["active"] & 2048 and time.time() - t0 < 8: time.sleep(0.1)
e = errs(); note(f"C4a: active={e['active']} {names(e)}")
api("errors_window", P); time.sleep(1.0); api("screenshot", P, path=f"{IMG}\\ft9-c4-sensor-fault.png", part="errors")
time.sleep(4.0)
api("op_start", P, setpoint=500); time.sleep(3.0)
note("act: B7: control node USER held 2 s while running (test build: 20 ms stall)"); beep(2); time.sleep(2.0); winsound.Beep(1000, 700)
t0 = time.time(); seen = False
while time.time() - t0 < 4:
    if errs()["active"] & 1024:
        seen = True; api("screenshot", P, path=f"{IMG}\\ft9-b7-missed-deadline.png", part="window"); break
    time.sleep(0.05)
e = errs(); note(f"B7: missed deadline seen={seen}; active={e['active']} latched={e['latched']} {names(e)}")
api("op_stop", P); time.sleep(1.0); api("op_home", P); time.sleep(3.0)
beep(5); print("DONE FI", flush=True)
