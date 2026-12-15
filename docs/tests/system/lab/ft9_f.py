"""FT9 batch F: without the PC (F1, K1), app closed while running and started while running (F2, F3, X2),
sensor node reset while running (F4), control node reset while running (F5, B5, E4, I7, J3)."""
import os, time, subprocess, sys, winsound
import minimalmodbus
from api import api
P = 8773
APP = r"C:\personal\ele340-distance-servo\pc-app"
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
def beep(n, ms=150):
    for _ in range(n): winsound.Beep(1500, ms); time.sleep(0.1)
def rel(): winsound.Beep(1000, 700)
def gate(n):
    note(f"waiting for go, part {n}")
    while not os.path.exists(f"go_f{n}.flag"): time.sleep(0.3)
    beep(3, 400); time.sleep(2.0)
def st(): return api("status", P)["result"]
def act(): return api("errors", P)["result"]["active"]
def call(name, **kw):
    r = api(name, P, **kw); return r.get("error") or r.get("result")
def app_up():
    try: return bool(api("status", P)["result"].get("connected"))
    except Exception: return False
def app_quit():
    try: api("quit", P)
    except Exception: pass
    while app_up(): time.sleep(0.3)
    time.sleep(2.0)
def app_start():
    subprocess.Popen([sys.executable, "pid_app.py"], cwd=APP, stdout=open("app_ft9f.log", "a"), stderr=subprocess.STDOUT)
    t0 = time.time()
    while not app_up(): time.sleep(0.5)
    time.sleep(1.0); return time.time() - t0
def step(t, secs=None):
    """two beeps: do it; with secs: long low beep = release after secs; then 4 s pause"""
    note("act: " + t); beep(2)
    if secs is not None: time.sleep(secs); rel()
    time.sleep(4.0)

# ---- F1: without the PC
gate(1)
note("F1: PC application closed"); app_quit()
step("F1: sensor node USER held until all five LEDs light (zero)", 4.0)
step("F1: sensor node USER clicked -> LD5")
step("F1: sensor node USER clicked -> LD3")
step("F1: sensor node USER clicked -> LD7")
step("F1: control node USER clicked -> running; move the target slowly by hand until the long beep", 15.0)
step("F1: control node USER clicked -> stopped")
# K1: acceleration registers read directly, servo started and stopped with the button
m = minimalmodbus.Instrument("COM7", 1); m.serial.baudrate = 115200; m.serial.timeout = 0.2
note("K1: reading the acceleration and position registers directly (app closed)")
note("act: K1: control node USER clicked -> running; move the target by hand until the long beep"); beep(2)
ax, ay, az, pos, t0 = [], [], [], [], time.time()
while time.time() - t0 < 12.0:
    try:
        r = m.read_registers(6, 3); p = m.read_register(19, signed=True) / 10.0
        ax.append(r[0] - 65536 if r[0] > 32767 else r[0]); ay.append(r[1] - 65536 if r[1] > 32767 else r[1])
        az.append(r[2] - 65536 if r[2] > 32767 else r[2]); pos.append(p)
    except Exception:
        pass
    time.sleep(0.02)
rel(); time.sleep(1.0)
note(f"K1: {len(ax)} reads; position {min(pos):.1f}..{max(pos):.1f} mm; accel x {min(ax)}..{max(ax)} mg, y {min(ay)}..{max(ay)} mg, z {min(az)}..{max(az)} mg")
step("K1: control node USER clicked -> stopped")
m.serial.close()

# ---- F2, F3, X2: app closed while running, started again while running
gate(2)
note(f"F2/F3: app started, connected after {app_start():.1f} s")
call("op_start", setpoint=500); time.sleep(4.0)
note(f"F3: running from the PC: {st()['running']}; closing the app while running")
app_quit()
mm = minimalmodbus.Instrument("COM7", 1); mm.serial.baudrate = 115200; mm.serial.timeout = 0.2
s1 = mm.read_register(5); mm.serial.close()
note(f"F3: node state 2 s after the app closed: {s1} (0 stopped, 1 running)")
call_t = app_start(); s = st()
note(f"F3: app started again after {call_t:.1f} s: state={s['live'].get('state_name')}")
note("act: F2: control node USER clicked -> running (servo runs without the app)"); app_quit()
beep(2); time.sleep(6.0)
note(f"F2: app started while the servo runs, connected after {app_start():.1f} s"); time.sleep(2.0)
o = api("op_state", P)["result"]; s = st()
note(f"F2: app shows running={o['running']} state={s['live'].get('state_name')} controller={s['live'].get('controller')} sp={s['live'].get('setpoint_mm')}")
call("op_setpoint", mm=450); time.sleep(3.0); s = st()
note(f"X2: setpoint changed in the app while the servo runs from the button: sp={s['live'].get('setpoint_mm')} dist={s['live'].get('distance_mm')}")
call("op_setpoint", mm=500); time.sleep(2.0)
step("F2: control node USER clicked -> stopped")
note(f"F2: app after the button stop: running={api('op_state', P)['result']['running']}")

# ---- F4: sensor node reset while running
gate(4)
call("op_start", setpoint=500); time.sleep(3.0)
note("act: F4: press the sensor node RESET button once"); beep(2)
while not act() & 8: time.sleep(0.1)
s = st(); note(f"F4: sensor node reset: running={s['running']} state={s['live'].get('state_name')} active={act()}")
while act() & 8: time.sleep(0.2)
time.sleep(3.0); s = st()
note(f"F4: sensor node back: running={s['running']} state={s['live'].get('state_name')} zero={s['zero']}")

# ---- F5: control node reset while running
gate(5)
call("setup_write", id=4, kalman=True, smith=True, Kp=6.0, Ti=0.0, Td=0.0, Tf=0.05, sigma_a=300.0, select=False)
time.sleep(1.5)
before = [(x["id"], x["Kp"]) for x in api("setups", P)["result"]["setups"] if x.get("used")]
n0 = st()["live"].get("curve_count"); d0 = st()["live"].get("distance_mm")
note(f"F5: before: list {before}, curve points {n0}, reading {d0} mm")
call("op_start", setpoint=500); time.sleep(3.0)
note("act: F5: press the control node RESET button once"); beep(2)
while st().get("zero"): time.sleep(0.2)
time.sleep(4.0); s = st()
after = [(x["id"], x["Kp"]) for x in api("setups", P)["result"]["setups"] if x.get("used")]
note(f"F5: after the reset: zero={s['zero']} state={s['live'].get('state_name')} active={[e['name'] for e in api('errors', P)['result']['entries'] if e['active']]}; I7 list {after}; J3 curve points {s['live'].get('curve_count')}, {call('cal_state')['node_curve']}; reading {s['live'].get('distance_mm')} mm")
step("E4: control node USER clicked with no zero taken -> no start")
note(f"E4: state={st()['live'].get('state_name')}")
call("setup_delete", id=4); time.sleep(1.5)
note(f"F5: temporary controller 4 deleted: list {[(x['id'], x['Kp']) for x in api('setups', P)['result']['setups'] if x.get('used')]}")
note("batch F done: re-home the drive and take the zero"); beep(5); print("DONE F", flush=True)
