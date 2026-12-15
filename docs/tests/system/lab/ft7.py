"""FT7: the distance the servo holds, with the target on a scale line T: real distance d = T - platform position.

    python ft7.py [--lines 500,900] [--port 8773]

Per line: two beeps (place the target), one beep when placed; then the flagship (controller 1) holds T-50, T-100
and T-150 mm, 3 s to settle and 3 s recorded each. Appends to logs/hold-<date>.jsonl; five beeps when done.
"""

import argparse
import datetime
import json
import pathlib
import statistics
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from controller_series import beep, call, wait_placed  # noqa: E402

LOG = pathlib.Path(__file__).parent.parent / "logs" / f"hold-{datetime.date.today():%Y-%m-%d}.jsonl"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lines", default="500,900")
    ap.add_argument("--port", type=int, default=8773)
    a = ap.parse_args()
    print(f"log: {LOG}", flush=True)
    try:
        call(a.port, "op_controller", controller=1)
        for T in (float(x) for x in a.lines.split(",")):
            print(f"== FT7 target on the {T / 10:.0f} cm line", flush=True)
            call(a.port, "op_home")
            time.sleep(3.0)
            wait_placed(a.port, T, False)
            for i, r in enumerate((T - 50, T - 100, T - 150)):
                if i == 0:
                    call(a.port, "op_start", setpoint=r)
                else:
                    call(a.port, "op_setpoint", mm=r)
                time.sleep(3.0)
                ps, ds, t0 = [], [], time.time()
                while time.time() - t0 < 3.0:
                    l = call(a.port, "status")["live"]
                    if l.get("state_name") != "running":
                        raise RuntimeError(f"servo left running: {l.get('state_name')}")
                    ps.append(l["linmot_mm"])
                    if l.get("distance_mm") is not None:
                        ds.append(l["distance_mm"])
                    time.sleep(0.05)
                p = statistics.mean(ps)
                rec = {"when": datetime.datetime.now().isoformat(timespec="seconds"), "line_mm": T, "setpoint_mm": r,
                       "p_mm": p, "p_std": statistics.pstdev(ps), "d_mm": T - p, "error_mm": T - p - r,
                       "reported_mm": statistics.mean(ds) if ds else None, "n": len(ps)}
                with LOG.open("a", encoding="utf-8") as f:
                    f.write(json.dumps(rec) + "\n")
                print(f"  r {r:.0f}: p {p:.1f} mm, d {T - p:.1f}, d - r {T - p - r:+.1f}, reported "
                      f"{rec['reported_mm']:.1f}" if ds else "", flush=True)
            call(a.port, "op_stop")
            time.sleep(1.0)
        call(a.port, "op_home")
        print("DONE", flush=True)
        beep(5)
    except Exception as e:                          # noqa: BLE001 - every fault goes to the operator
        try:
            call(a.port, "op_stop")
        except RuntimeError:
            pass
        print(f"FAULT: {e}", flush=True)
        beep(3, long=True)
        raise


if __name__ == "__main__":
    main()
