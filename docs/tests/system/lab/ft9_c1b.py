"""C1: state indicator with a warning only: errors cleared, app closed, corrupt bytes on COM7, app started again."""
import time, subprocess, sys
import serial
from api import api
P = 8773
IMG = r"C:\personal\ele340-distance-servo\docs\images\final-tests"
def note(t): subprocess.call([sys.executable, "ft9_rec.py", "note", t])
def up():
    try: return bool(api("status", P)["result"].get("connected"))
    except Exception: return False
api("errors_clear", P); time.sleep(1.0)
e = api("errors", P)["result"]; note(f"C1: cleared: active={e['active']} latched={e['latched']}")
api("screenshot", P, path=f"{IMG}\\ft9-c1-normal-badge.png", part="window")
api("quit", P)
while up(): time.sleep(0.3)
time.sleep(2.0)
for _ in range(50):
    try:
        ser = serial.Serial("COM7", 115200, timeout=0.5); break
    except serial.SerialException:
        time.sleep(0.2)
with ser:
    for _ in range(5):
        ser.write(bytes([0x01, 0x03, 0x00, 0x05, 0x00, 0x01, 0x12, 0x34])); time.sleep(0.2)
subprocess.Popen([sys.executable, "pid_app.py"], cwd=r"C:\personal\ele340-distance-servo\pc-app",
                 stdout=open("app_ft9c1.log", "w"), stderr=subprocess.STDOUT)
while not up(): time.sleep(0.5)
time.sleep(1.5)
api("screenshot", P, path=f"{IMG}\\ft9-c1-warning-badge.png", part="window")
e = api("errors", P)["result"]
note(f"C1: warning only: active={e['active']} latched={e['latched']} entries={[(x['name'], x['severity']) for x in e['entries']]}")
