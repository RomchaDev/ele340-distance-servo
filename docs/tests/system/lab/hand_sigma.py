"""Hand-stop comparison of sigma_a for the flagship (Kp 8): per value, the large target moved by hand for 60 s with
sharp stops and still pauses. Uses slot 1 and restores sigma_a 150 at the end unless told otherwise.

    python hand_sigma.py 300,600,150
Each round: platform home, then the target on the 60 cm line and still for 5 s (2 beeps = place it, 1 beep =
seen), 3 s later the servo starts; 2 beeps = move the target now; 1 long beep = round over. 5 beeps = done."""
import datetime, json, pathlib, sys, time
sys.path.insert(0, str(pathlib.Path(__file__).parent))
from controller_series import beep, call, wait_placed  # noqa: E402

P = 8773
SIGMAS = [float(x) for x in (sys.argv[1] if len(sys.argv) > 1 else "300,600,150").split(",")]
OPER = pathlib.Path(r"C:\personal\ele340-distance-servo\pc-app\data\operate") / f"{datetime.date.today():%Y-%m-%d}"
LOG = pathlib.Path(__file__).parent.parent / "logs" / f"hand-sigma-{datetime.date.today():%Y-%m-%d}.jsonl"
base = dict(kalman=True, smith=True, Kp=8.0, Ti=0.0, Td=0.0, Tf=0.05)
try:
    for sa in SIGMAS:
        call(P, "setup_write", id=1, select=True, sigma_a=sa, **base)
        time.sleep(1.0)
        call(P, "op_home")
        while abs(call(P, "status")["live"].get("linmot_mm") or 0.0) > 0.5:
            time.sleep(0.2)
        print(f"sigma_a {sa:.0f}: place the target on the 60 cm line", flush=True)
        wait_placed(P, 600.0, False)
        before = set(OPER.glob("session-*.csv"))
        call(P, "op_start", setpoint=500.0)
        print(f"sigma_a {sa:.0f}: move the target now (60 s)", flush=True)
        beep(2)
        time.sleep(60.0)
        call(P, "op_stop")
        beep(1, long=True)
        time.sleep(2.0)
        new = sorted(set(OPER.glob("session-*.csv")) - before)
        with LOG.open("a", encoding="utf-8") as f:
            f.write(json.dumps({"sigma_a": sa, "session": str(new[-1]) if new else None}) + "\n")
        print(f"   session {new[-1].name if new else '?'}", flush=True)
    call(P, "op_home")
    print("DONE", flush=True)
    beep(5)
except Exception as e:  # noqa: BLE001
    try: call(P, "op_stop")
    except RuntimeError: pass
    print(f"FAULT: {e}", flush=True); beep(3, long=True); raise
