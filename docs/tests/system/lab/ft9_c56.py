"""FT9 batch C: controller list and slot LEDs (H1, I1-I6, D3), calibration sweep cancelled (B2, J4), PC link lost
and corrupt bytes (B4, C3), curve from a file (J1, J2), button holds (E1-E3, H2), start with the target out of the
beam and step series refused while running (E5, E6), screenshots for C1, C2, C5."""
import time, subprocess, sys, winsound
from api import api
P = 8773
IMG = r"C:\personal\ele340-distance-servo\docs\images\final-tests"
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
def beep(n, ms=150):
    for _ in range(n): winsound.Beep(1500, ms); time.sleep(0.1)
def act(): return api("errors", P)["result"]["active"]
def st(): return api("status", P)["result"]
def setups(): return [(x["id"], x["Kp"], x["sigma_a"], x["kalman"], x["smith"], x.get("Ti"), x.get("Td"), x.get("Tf"))
                      for x in api("setups", P)["result"]["setups"] if x.get("used")]
def call(name, **kw):
    r = api(name, P, **kw); return r.get("error") or r.get("result")
import os
def gate(n):
    note(f"waiting for go, part {n}")
    while not os.path.exists(f"go_part{n}.flag"): time.sleep(0.3)
def wait(cond):
    while not cond(): time.sleep(0.2)
def shot(name, part="window"): api("screenshot", P, path=f"{IMG}\\{name}.png", part=part)
def watch(t): note("watch: " + t); beep(1, 300); time.sleep(4.0)
def lst(): time.sleep(1.5); return setups()
FLAG = dict(kalman=True, smith=True, Kp=8.0, Ti=0.0, Td=0.0, Tf=0.05, sigma_a=450.0)

# ---- part 5: button holds; two beeps = press and hold, one long beep = release
gate(5)
api("mode", P, name="operate")
def hold(t, secs):
    note("act: " + t); beep(2); time.sleep(secs); winsound.Beep(1000, 700); time.sleep(4.0)
note("part 5"); beep(3, 400); time.sleep(2.0)
hold("E1: control node USER button held 2 s", 2.0)
note(f"E1: state={st()['live'].get('state_name')}")
hold("E2/H2: sensor node USER button held 2 s", 2.0)
note(f"E2: state={st()['live'].get('state_name')} controller={st()['live'].get('controller')}")
hold("H2: sensor node USER button held until all five LEDs light", 4.0)
note(f"H2: zero={st()['zero']} pos={st()['live'].get('linmot_mm')}")
call("op_start", setpoint=500); time.sleep(3.0)
hold("E3: sensor node USER button held 4 s while running", 4.0)
s = st(); note(f"E3: running={s['running']} state={s['live'].get('state_name')}")
shot("ft9-c5-running", "window"); call("op_stop"); time.sleep(1.0)

# ---- part 6: start with the target out of the beam, step series refused while running
gate(6)
note("act: E5: take the target out of the beam"); beep(2)
wait(lambda: act() & (32 | 64 | 128)); time.sleep(1.0)
call("op_start", setpoint=500); time.sleep(3.0); s = st()
note(f"E5: started with the target out: running={s['running']} state={s['live'].get('state_name')} pos={s['live'].get('linmot_mm')}")
shot("ft9-c1-hold-badge")
note(f"E6: step series while running -> {call('step_start', speed=100, travel=150, runs=1)}")
note("act: E5: put the target back on the 60 cm line"); beep(2)
wait(lambda: not act() & (32 | 64 | 128)); time.sleep(3.0); s = st()
note(f"E5: target back: running={s['running']} dist={s['live'].get('distance_mm')}")
call("op_stop"); time.sleep(1.0); call("op_home"); time.sleep(3.0)
note(f"batch C done; list {lst()}"); beep(5); print("DONE C", flush=True)
