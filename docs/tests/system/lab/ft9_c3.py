"""FT9 batch C: controller list and slot LEDs (H1, I1-I6, D3), calibration sweep cancelled (B2, J4), PC link lost
and corrupt bytes (B4, C3), curve from a file (J1, J2), button holds (E1-E3, H2), start with the target out of the
beam and step series refused while running (E5, E6), screenshots for C1, C2, C5."""
import time, subprocess, sys, winsound
import serial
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

# ---- part 3: PC application closed, corrupt bytes on COM7, application started again (B4, C3, F2 stopped)
gate(3)
note("part 3: B4/C3 PC application closed, corrupt bytes sent on COM7, application started again")
beep(3, 400)
try:
    api("quit", P)
except Exception:
    pass
time.sleep(1.0); note("watch: B4: PC application closed -> LD4 off within about 1 s"); beep(1, 300); time.sleep(4.0)
ser = None
for _ in range(50):
    try:
        ser = serial.Serial("COM7", 115200, timeout=0.5); break
    except serial.SerialException:
        time.sleep(0.2)
with ser:
    for _ in range(5):
        ser.write(bytes([0x01, 0x03, 0x00, 0x05, 0x00, 0x01, 0x12, 0x34])); ser.write(b"\x55\xaa" * 20); time.sleep(0.2)
note("C3: 5 Modbus frames with a wrong CRC and 200 bytes of noise sent on COM7")
subprocess.Popen([sys.executable, "pid_app.py"], cwd=r"C:\personal\ele340-distance-servo\pc-app",
                 stdout=open(r"C:\personal\ele340-distance-servo\docs\tests\system\lab\app_ft9b.log", "w"), stderr=subprocess.STDOUT)
t0 = time.time()
while True:
    try:
        if api("status", P)["result"].get("connected"): break
    except Exception:
        pass
    time.sleep(0.5)
note(f"C3: application started again, connected after {time.time() - t0:.1f} s")
time.sleep(1.0); shot("ft9-c1-warning-badge")
e = api("errors", P)["result"]
note(f"C3: active={e['active']} latched={e['latched']} entries={[(x['name'], x['active']) for x in e['entries']]}")
note("watch: C3: LD4 on again, LD8 blinking"); beep(1, 300); time.sleep(4.0)
api("errors_window", P); time.sleep(1.0); shot("ft9-c2-errors-window", "errors")

# ---- part 4: curve from a file
gate(4)
api("mode", P, name="calibrate")
d0 = st()["live"].get("distance_mm")
call("cal_load", path="calibration-20261214-191850.json"); r = call("cal_write"); time.sleep(2.0)
d1 = st()["live"].get("distance_mm")
note(f"J1: curve of 14.12 (calibration-20261214-191850.json) written -> {r}; {call('cal_state')['node_curve']}; reading on the 60 cm line {d0} -> {d1} mm")
call("op_start", setpoint=500); time.sleep(3.0)
note(f"J2: write while running -> {call('cal_write')}")
call("op_stop"); time.sleep(1.0); call("op_home"); time.sleep(3.0)
call("cal_load", path="calibration-20261215-151239.json"); r = call("cal_write"); time.sleep(2.0)
note(f"J: curve of FT1 (calibration-20261215-151239.json) written back -> {r}; reading on the 60 cm line {st()['live'].get('distance_mm')} mm")

# ---- part 5: button holds (Arthur acts at two beeps)
gate(5)
api("mode", P, name="operate")
def act_step(t): note("act: " + t); beep(2); time.sleep(8.0)
act_step("E1: hold the control node USER button for 2 s, release")
note(f"E1: state={st()['live'].get('state_name')}")
act_step("E2/H2: hold the sensor node USER button for 2 s, release")
note(f"E2: state={st()['live'].get('state_name')} controller={st()['live'].get('controller')}")
act_step("H2: hold the sensor node USER button until all five LEDs light (3 s), release")
note(f"H2: zero={st()['zero']} pos={st()['live'].get('linmot_mm')}")
call("op_start", setpoint=500); time.sleep(3.0)
act_step("E3: while running, hold the sensor node USER button for 4 s, release")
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
