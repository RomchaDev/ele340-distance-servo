"""FT9 batch B step 5: DA15 pulled while running, sensor-node click while the link is lost (H3, H4, B6)."""
import time, subprocess, sys, winsound
from api import api
P = 8773
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
def beep(n, ms=150):
    for _ in range(n): winsound.Beep(1500, ms); time.sleep(0.1)
def act(): return api("errors", P)["result"]["active"]
def st(): return api("status", P)["result"]
def wait(cond, what):
    while not cond(): time.sleep(0.2)
note("extra case: PC cable (USB) pulled three times while running 22:25:51-22:27:14: the servo kept running, the app reconnected each time; the sensor-node click went through with the DA15 link up (controller 1 -> 2)")
api("op_controller", P, controller=1); time.sleep(1.0)
if not st()["running"]:
    api("op_start", P, setpoint=500); time.sleep(3.0)
c0 = st()["live"].get("controller")
note(f"step 5: H3/H4/B6: DA15 pulled while running (controller {c0})"); beep(2)
wait(lambda: act() & 8, "DA15 pulled"); s = st()
note(f"H3: DA15 pulled: running={s['running']} state={s['live'].get('state_name')} active={act()}")
wait(lambda: not act() & 8, "DA15 back"); time.sleep(3.0); s = st()
e = api("errors", P)["result"]
note(f"H4: link back: controller before {c0}, now {s['live'].get('controller')}; running={s['running']} state={s['live'].get('state_name')}; latched={[x['name'] for x in e['entries'] if x.get('latched')]}")
beep(5); print("DONE B5", flush=True)
