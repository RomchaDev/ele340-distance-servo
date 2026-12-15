"""Wait until the zero is taken again (drive re-homed, sensor node button held), beep once, then deadline_check.py
(which itself waits for the target to stand on the 60 cm line before anything moves)."""
import subprocess, sys, time, winsound
from api import api
while not api("status", 8773)["result"].get("zero"):
    time.sleep(0.5)
winsound.Beep(1500, 200)
print("zero taken", flush=True)
sys.exit(subprocess.call([sys.executable, "deadline_check.py"]))
