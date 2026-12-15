"""Resume: large white at 90 cm (3 runs), then blue and hand at 40/60/90 cm. 2 long beeps before each new target."""
import subprocess, sys
from controller_series import beep
for name, still, lines in (("large white", 2.0, "900"), ("blue", 2.0, ""), ("hand", 5.0, "")):
    print(f"#### target: {name}", flush=True)
    beep(2, long=True)
    args = [sys.executable, "controller_series.py", "verify", "chosen.json", "--only", "1", "--target", name,
            "--still-std", str(still)] + (["--lines", lines] if lines else [])
    rc = subprocess.call(args)
    if rc:
        sys.exit(rc)
