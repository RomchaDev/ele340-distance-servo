"""FT9 batch B: A2 USER button with SW1 held, LD3 run/stop, starts and stops from both sides, target out of the
beam while running, DA15 pulled while running with a sensor-node click (B1, B3, B6, D1, D2, H3, H4)."""
import time, subprocess, sys, winsound
from api import api
P = 8773
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
def beep(n, ms=150):
    for _ in range(n): winsound.Beep(1500, ms); time.sleep(0.1)
def act(): return api("errors", P)["result"]["active"]
def st(): return api("status", P)["result"]
def wait(cond, what, t_out=3600):
    t0 = time.time()
    while not cond():
        if time.time() - t0 > t_out: raise SystemExit("timeout: " + what)
        time.sleep(0.2)
def step(n, text): note(f"step {n}: {text}"); print(f"STEP {n}: {text}", flush=True); beep(2)

step(1, "A2: hold SW1, click the control node USER button, release SW1")
wait(lambda: act() & 4, "SW1"); ran = False
while act() & 4:
    ran |= bool(st()["running"]); time.sleep(0.1)
note(f"A2: USER button with SW1 held: servo started = {ran}")
time.sleep(2.0)

note("step 2: B1/D1 start from the PC, LD3 on; stop from the PC, LD3 off"); beep(1, 600)
api("op_start", P, setpoint=500); time.sleep(5.0)
s = st(); note(f"D1: started from the PC: running={s['running']} state={s['live'].get('state_name')}")
api("op_stop", P); time.sleep(2.0)
s = st(); note(f"D1: stopped from the PC: running={s['running']} state={s['live'].get('state_name')}")

step(3, "D2: start with the control node USER button, wait 3 s, stop with it")
wait(lambda: st()["live"].get("state_name") == "running", "button start"); time.sleep(1.0)
o = api("op_state", P)["result"]; note(f"D2: node started by button: app running={o['running']} log={o.get('log_file')}")
wait(lambda: st()["live"].get("state_name") == "stopped", "button stop"); time.sleep(1.0)
o = api("op_state", P)["result"]; note(f"D2: node stopped by button: app running={o['running']} banner={o.get('banner')!r}")

api("op_start", P, setpoint=500); time.sleep(3.0)
step(4, "B3: take the target out of the beam for 5 s, then put it back on the 60 cm line")
wait(lambda: act() & (32 | 64 | 128), "target out"); s = st()
note(f"B3: target out: running={s['running']} state={s['live'].get('state_name')} active={act()}")
wait(lambda: not act() & (32 | 64 | 128), "target back"); time.sleep(2.0); s = st()
note(f"B3: target back: running={s['running']} dist={s['live'].get('distance_mm')}")

c0 = st()["live"].get("controller")
step(5, "H3/H4/B6: pull the DA15 cable, click the sensor node USER button once, plug the cable back after 5 s")
wait(lambda: act() & 8, "DA15 pulled"); s = st()
note(f"H3: DA15 pulled: running={s['running']} state={s['live'].get('state_name')} active={act()}")
wait(lambda: not act() & 8, "DA15 back"); time.sleep(3.0); s = st()
e = api("errors", P)["result"]
note(f"H4: link back: controller before {c0}, now {s['live'].get('controller')}; running={s['running']}; latched={[x['name'] for x in e['entries'] if x.get('latched')]}")
beep(5); print("DONE B", flush=True)
