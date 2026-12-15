"""FT9 cases A1-A3: SW1 while stopped, Start refused with SW1 held, SW1 during a step response."""
import time, subprocess, sys, winsound
from api import api
P = 8773
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
def beep(n, ms=150):
    for _ in range(n): winsound.Beep(1500, ms); time.sleep(0.1)
def estop(): return bool(api("errors", P)["result"]["active"] & 4)
def wait(cond, what, t_out=3600):
    t0 = time.time()
    while not cond():
        if time.time() - t0 > t_out: raise SystemExit("timeout: " + what)
        time.sleep(0.2)

note("A1/A2: waiting for SW1 held while stopped"); print("A1: press and HOLD SW1", flush=True); beep(2)
wait(estop, "SW1 pressed"); note("A1: SW1 seen pressed"); time.sleep(1.0)
r = api("op_start", P, setpoint=500); time.sleep(1.0)
st = api("status", P)["result"]
note(f"A2: op_start from the PC with SW1 held -> {r.get('error') or r.get('result')}; running={st['running']} state={st['live'].get('state_name')}; banner={api('op_state', P)['result'].get('banner')!r}")
print("A2: keep holding SW1 and click the control node USER button", flush=True); beep(1, 400)
time.sleep(6.0)
st = api("status", P)["result"]; note(f"A2: after the USER button click with SW1 held: state={st['live'].get('state_name')} running={st['running']}")
print("A1: release SW1", flush=True); beep(3)
wait(lambda: not estop(), "SW1 released"); time.sleep(0.5)
note(f"A1: SW1 released; active={api('errors', P)['result']['active']}")

# A3: SW1 during a slow step series
api("op_home", P); time.sleep(4.0)
print("A3: place the target on the 60 cm line", flush=True); beep(2)
def placed():
    h = api("status", P)["result"].get("target_home_mm"); return h is not None and abs(h - 600) < 25
wait(placed, "target placed"); time.sleep(4.0); beep(1)
note("A3: target on the 60 cm line; step series 5 runs at 50 mm/s, 150 mm")
api("step_start", P, speed=50, travel=150, runs=5)
print("A3: press SW1 while the platform moves (second or third run)", flush=True)
wait(estop, "SW1 during the step series", 300)
time.sleep(1.0); s = api("step_state", P)["result"]; st = api("status", P)["result"]
note(f"A3: SW1 during the step series: state={st['live'].get('state_name')} pos={st['live'].get('linmot_mm')} step running={s.get('running')} banner={s.get('banner')!r} runs={len(s.get('runs', []))}")
print("A3: release SW1", flush=True); beep(3)
wait(lambda: not estop(), "SW1 released")
time.sleep(1.0); s = api("step_state", P)["result"]; note(f"A3: released; step running={s.get('running')} banner={s.get('banner')!r}")
api("op_home", P); beep(5); print("DONE A", flush=True)
