"""Step series FT2 on the rig: open-loop steps with the target on several lines, through the app's tool API.

    python step_series.py [--lines 400,500,700,900,1000] [--runs 3] [--speed 100] [--travel 150] [--port 8773]

At each line: two beeps (move the target there), one beep when the placement is seen, then `runs` steps of `travel`
towards the target and back. Each line's runs, fits and mean plant are appended to logs/steps-<date>.jsonl.
Five beeps when done, three long beeps on a fault.
"""

import argparse
import datetime
import json
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from api import api  # noqa: E402
from controller_series import beep, call, wait_placed  # noqa: E402

LOG = pathlib.Path(__file__).parent.parent / "logs" / f"steps-{datetime.date.today():%Y-%m-%d}.jsonl"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lines", default="400,500,700,900,1000")
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--speed", type=float, default=100.0)
    ap.add_argument("--travel", type=float, default=150.0)
    ap.add_argument("--port", type=int, default=8773)
    a = ap.parse_args()
    LOG.parent.mkdir(exist_ok=True)
    print(f"log: {LOG}", flush=True)
    try:
        api("mode", a.port, name="step")          # call() takes "name" itself
        for line in (float(x) for x in a.lines.split(",")):
            print(f"== FT2 target on the {line / 10:.0f} cm line", flush=True)
            home = wait_placed(a.port, line, False)
            call(a.port, "step_clear")
            call(a.port, "step_start", speed=a.speed, travel=a.travel, runs=a.runs)
            while True:
                time.sleep(1.0)
                st = call(a.port, "step_state")
                if not st["running"]:
                    break
            rec = {"when": datetime.datetime.now().isoformat(timespec="seconds"), "line_mm": line,
                   "home_reads_mm": home, "runs": st["runs"], "plant": st["plant"], "banner": st["banner"]}
            with LOG.open("a", encoding="utf-8") as f:
                f.write(json.dumps(rec) + "\n")
            print(f"  plant: {json.dumps(st['plant'])[:300]}", flush=True)
        print("DONE: all lines finished", flush=True)
        beep(5)
    except Exception as e:                          # noqa: BLE001 - every fault goes to the operator
        print(f"FAULT: {e}", flush=True)
        beep(3, long=True)
        raise


if __name__ == "__main__":
    main()
