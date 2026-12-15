"""Flagship FT4 (3 lines x 3 Measure runs) with three targets in turn: large white, blue, hand.
Before each new target: 2 long beeps."""
import subprocess, sys
from controller_series import beep
for name, still in (("large white", 2.0), ("blue", 2.0), ("hand", 5.0)):
    print(f"#### target: {name}", flush=True)
    beep(2, long=True)
    rc = subprocess.call([sys.executable, "controller_series.py", "verify", "chosen.json", "--only", "1",
                          "--target", name, "--still-std", str(still)])
    if rc:
        sys.exit(rc)
