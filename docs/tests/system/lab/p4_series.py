"""P4 series with the target rig: every preset, three Measure runs each, at the current placement. Appends each
result to logs/p4-series-<date>.jsonl."""
import datetime, json, sys, time
from api import api

PORT = 8773
LOG = f"../logs/p4-series-{datetime.date.today()}.jsonl"
CONTROLLERS = [(1, "flagship"), (3, "without Smith"), (2, "without Kalman")]
RUNS = int(sys.argv[1]) if len(sys.argv) > 1 else 3
CALL = "op_measure_p4" if "--p4" in sys.argv else "op_measure"      # --p4: P4 only, the rest of the Measure kept
ONLY = [a for a in sys.argv[2:] if a.startswith("--runs=")]
LABEL = next((a[8:] for a in sys.argv[2:] if a.startswith("--label=")), "white card")   # the target on the rig       # e.g. --runs=3:1,2:3  (controller:runs)
if ONLY:
    want = dict(tuple(map(int, x.split(":"))) for x in ONLY[0][7:].split(","))
    CONTROLLERS = [(c, n) for c, n in CONTROLLERS if c in want]

def wait_idle():
    for _ in range(60):
        s = api("op_state", PORT)["result"]
        if not s["measuring"] and not s["running"]:
            return s
        time.sleep(2)
    raise RuntimeError("still measuring")

for cid, name in CONTROLLERS:
    print(api("op_controller", PORT, controller=cid).get("ok"), "controller", cid, name, flush=True)
    time.sleep(2)
    for k in range(want[cid] if ONLY else RUNS):
        r = api(CALL, PORT)
        if not r.get("ok"):
            print("refused:", r.get("error"), flush=True); time.sleep(5); continue
        time.sleep(r["result"]["takes_s"] + 3)
        s = wait_idle()
        res = {x: (round(v, 2) if isinstance(v, float) else v) for x, v in s["results"].items()}
        rec = {"when": datetime.datetime.now().isoformat(timespec="seconds"), "controller": cid, "name": name,
               "run": k + 1, "target": LABEL, "result": s["measure_result"], "gains": s["gains"], "results": res}
        open(LOG, "a", encoding="utf-8").write(json.dumps(rec) + "\n")
        print(name, k + 1, s["measure_result"], "P4", res.get("lag30_mm"), res.get("lag100_mm"),
              "P1", res.get("rise_s"), "P2", res.get("overshoot_mm"), "P3", res.get("settle_s"),
              "P5", res.get("sse_mm"), res.get("std_u_mm_s"), flush=True)
        time.sleep(3)
print("DONE", flush=True)
import winsound
for _ in range(3): winsound.Beep(1500, 250); time.sleep(0.15)
