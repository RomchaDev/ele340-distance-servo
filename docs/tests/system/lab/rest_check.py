"""Rest check: flagship (slot 1 as set) holds 500 mm with the target on its stand on the 60 cm line for 40 s; counts the
platform's small corrections. 2 beeps = place, 1 beep = seen, start 3 s later; 1 long = done, platform home."""
import pathlib, sys, time
import numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).parent))
from controller_series import beep, call, wait_placed  # noqa: E402
P = 8773
SA = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
call(P, "setup_write", id=1, select=True, sigma_a=SA, kalman=True, smith=True, Kp=8.0, Ti=0.0, Td=0.0, Tf=0.05)
call(P, "op_home")
while abs(call(P, "status")["live"].get("linmot_mm") or 0.0) > 0.5:
    time.sleep(0.2)
wait_placed(P, 600.0, False)
call(P, "op_start", setpoint=500.0)
time.sleep(5.0)                                   # settle
ps, us, t0 = [], [], time.time()
while time.time() - t0 < 40.0:
    l = call(P, "status")["live"]; ps.append(l["linmot_mm"]); time.sleep(0.05)
call(P, "op_stop"); beep(1, long=True); time.sleep(1.0); call(P, "op_home")
ps = np.array(ps); moves = np.abs(np.diff(ps)) > 0.05
eps = int(np.sum(moves[1:] & ~moves[:-1]) + (1 if moves[0] else 0))
print(f"sigma_a {SA:.0f}: platform range {np.ptp(ps):.1f} mm, correction episodes {eps} in 40 s ({eps * 1.5:.0f}/min)", flush=True)
