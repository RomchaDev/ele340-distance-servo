"""After the button fix: zero by a held sensor-node button (H2), control node USER held 5 s (E1), sensor node held 2 s
(E2), control node click starts and stops (D2 short), sensor node held 4 s while running (E3), sensor node click
selects the next controller (one step only), then part 6 (E5, E6, C1, C5)."""
import time, subprocess, sys, winsound
from api import api
P = 8773
IMG = r"C:\personal\ele340-distance-servo\docs\images\final-tests"
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
def beep(n, ms=150):
    for _ in range(n): winsound.Beep(1500, ms); time.sleep(0.1)
def st(): return api("status", P)["result"]
def act(): return api("errors", P)["result"]["active"]
def call(name, **kw):
    r = api(name, P, **kw); return r.get("error") or r.get("result")
def shot(name, part="window"): api("screenshot", P, path=f"{IMG}\\{name}.png", part=part)
def hold(t, secs):
    """two beeps: press and hold; long low beep: release. Returns the state changes during and 3 s after."""
    note("act: " + t); beep(2); t0 = time.perf_counter(); seen = []; last = None; rel = False
    while time.perf_counter() - t0 < secs + 3.0:
        if not rel and time.perf_counter() - t0 >= secs:
            winsound.Beep(1000, 700); rel = True
        s = st(); k = (s["live"].get("state_name"), s.get("zero"), s["live"].get("controller"))
        if k != last: seen.append((round(time.perf_counter() - t0, 2),) + k); last = k
        time.sleep(0.05)
    note(f"   changes (s after the press beep; state, zero, controller): {seen}"); time.sleep(2.0); return seen
api("mode", P, name="operate"); beep(3, 400); time.sleep(2.0)
hold("H2: sensor node USER button held until all five LEDs light (zero)", 4.0)
hold("E1: control node USER button held 5 s", 5.0)
hold("E2: sensor node USER button held 2 s", 2.0)
hold("D2: control node USER button clicked (press and release at once)", 0.3)
hold("E3: sensor node USER button held 4 s while running", 4.0)
hold("D2: control node USER button clicked to stop", 0.3)
hold("H: sensor node USER button clicked once (next controller)", 0.3)
call("op_controller", controller=1); time.sleep(1.0)
note("part 5 redo done; waiting 5 s before part 6"); beep(3, 400); time.sleep(5.0)

note("act: E5: take the target out of the beam"); beep(2)
while not act() & (32 | 64 | 128): time.sleep(0.2)
time.sleep(1.0); call("op_start", setpoint=500); time.sleep(3.0); s = st()
note(f"E5: started with the target out: running={s['running']} state={s['live'].get('state_name')} pos={s['live'].get('linmot_mm')}")
shot("ft9-c1-hold-badge")
note(f"E6: step series while running -> {call('step_start', speed=100, travel=150, runs=1)}")
note("act: E5: put the target back on the 60 cm line"); beep(2)
while act() & (32 | 64 | 128): time.sleep(0.2)
time.sleep(3.0); s = st()
note(f"E5: target back: running={s['running']} dist={s['live'].get('distance_mm')}")
shot("ft9-c5-running"); call("op_stop"); time.sleep(1.0); call("op_home"); time.sleep(3.0)
note("batch C done"); beep(5); print("DONE", flush=True)
