"""Controller test series FT3 (tuning) and FT4 (final comparison) on the rig, through the app's tool API.

    python controller_series.py tune   [--port 8773] [--sim] [--only 1,3,2] [--lines 400,600,900]
    python controller_series.py verify chosen.json [--port 8773] [--sim] [--repeats 3]

tune:   controller by controller (flagship 1, without Smith 3, without Kalman 2), the target on each line in turn
        (9 placements); at each placement 5 values of Kp and 2 other values of the second parameter (sigma_a for
        the Kalman controllers, Tf for the low-pass one), one Measure each.
verify: line by line (3 placements), each controller's chosen settings `repeats` times. chosen.json maps the
        preset id to the settings to use, e.g. {"1": {"Kp": 8, "sigma_a": 300}, ...}; missing keys keep the preset.

Trials that differ from the preset go into a spare slot of the controller list (selected for the run); the presets
are never changed. Every run is appended to logs/series-<date>.jsonl next to this folder. The laptop beeps once when
a run series starts at a placement, twice when the target must be moved, and three long beeps on a fault.
"""

import argparse
import datetime
import json
import pathlib
import statistics
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from api import api  # noqa: E402

try:
    import winsound
except ImportError:          # not on Windows: no beeps
    winsound = None

ORDER = [1, 3, 2]                       # flagship, without Smith, without Kalman
NAMES = {1: "flagship", 2: "without Kalman", 3: "without Smith"}
LINES = [400.0, 600.0, 900.0]           # target on the 40, 60 and 90 cm lines
# Kp around the start value of each (report, series FT3): flagship around the fast-stop bound 1/(K theta) ~ 9;
# without Smith from the SIMC value ~7 down; without Kalman up to the SIMC value with the low-pass, ~5.5
KP = {1: [6.0, 7.0, 8.0, 9.0, 10.0], 3: [2.0, 2.5, 3.0, 4.0, 7.0], 2: [3.5, 4.0, 4.5, 5.0, 5.5]}
SECOND = {1: ("sigma_a", [150.0, 600.0]), 3: ("sigma_a", [150.0, 600.0]), 2: ("Tf", [0.010, 0.040])}
PLACE_TOL_MM, STEADY_STD_MM, STEADY_S = 15.0, 2.0, 5.0
TARGET = {"name": "large white"}                # target used, written into every record (--target)     # target within 15 mm of the line and still for 5 s
SETUP_KEYS = ("kalman", "smith", "Kp", "Ti", "Td", "Tf", "sigma_a")
LOG = pathlib.Path(__file__).parent.parent / "logs" / f"series-{datetime.date.today():%Y-%m-%d}.jsonl"
SPARE = {"slot": None}


def beep(n, long=False):
    for _ in range(n):
        if winsound:
            winsound.Beep(600 if long else 1200, 600 if long else 150)
        time.sleep(0.15)


def call(port, name, **kw):
    r = api(name, port, **kw)
    if not r.get("ok"):
        raise RuntimeError(f"{name}: {r.get('error')}")
    return r["result"]


def setups(port):
    return {s["id"]: s for s in call(port, "setups")["setups"] if s.get("used")}


def same(a, b):
    for k in SETUP_KEYS:
        if isinstance(a[k], bool) or isinstance(b[k], bool):
            if bool(a[k]) != bool(b[k]):
                return False
        elif abs(float(a[k]) - float(b[k])) > 1e-6:
            return False
    return True


def select(port, settings, presets):
    """Select the preset with these settings, or write them into the spare slot and select that."""
    for cid, s in presets.items():
        if same(s, settings):
            call(port, "op_controller", controller=cid)
            time.sleep(0.5)
            return cid
    if SPARE["slot"] is None:
        used = setups(port)
        SPARE["slot"] = next((i for i in (5, 4) if i not in used), None)
        if SPARE["slot"] is None:
            raise RuntimeError("no free slot (4 or 5) in the controller list: delete one first")
    call(port, "setup_write", id=SPARE["slot"], select=True, **{k: settings[k] for k in SETUP_KEYS})
    time.sleep(1.0)
    return SPARE["slot"]


def wait_placed(port, line, sim):
    if sim:
        call(port, "sim_target", mm=line)
        time.sleep(3.0)
        return call(port, "status").get("target_home_mm")
    print(f"MOVE the target exactly onto the {line / 10:.0f} cm line", flush=True)
    beep(2)
    seen = []
    while True:
        home = call(port, "status").get("target_home_mm")
        now = time.monotonic()
        if home is not None and abs(home - line) <= PLACE_TOL_MM:
            seen = [(t, h) for t, h in seen if now - t <= STEADY_S] + [(now, home)]
            hs = [h for _, h in seen]
            if len(hs) >= 10 and now - seen[0][0] >= STEADY_S - 0.3 and statistics.pstdev(hs) < STEADY_STD_MM:
                print(f"  placed: reads {statistics.mean(hs):.0f} mm", flush=True)
                beep(1)
                time.sleep(3.0)                 # hands out of the beam
                return statistics.mean(hs)
        else:
            seen = []
        time.sleep(0.25)


def measure(port, tries=3):
    for attempt in range(tries):
        if call(port, "status")["live"].get("state_name") != "stopped":
            call(port, "op_stop")
            time.sleep(1.0)
        try:
            call(port, "op_measure")
        except RuntimeError as e:
            if attempt + 1 == tries:
                raise
            print(f"  retry: {e}", flush=True)
            time.sleep(3.0)
            continue
        while True:
            time.sleep(1.0)
            o = call(port, "op_state")
            if o.get("measuring") is None and o.get("measure_result"):
                break
        if o["measure_result"] == "ok":
            return o
        print(f"  measure failed: {o['measure_result']}", flush=True)
        if attempt + 1 == tries:
            raise RuntimeError(f"Measure failed {tries} times: {o['measure_result']}")
        time.sleep(3.0)


def run(port, series, cid, label, settings, line, home, presets):
    used = select(port, settings, presets)
    o = measure(port)
    rec = {"when": datetime.datetime.now().isoformat(timespec="seconds"), "series": series, "target": TARGET["name"],
           "controller": cid,
           "name": NAMES[cid], "trial": label, "line_mm": line, "home_mm": home, "slot": used,
           "settings": {k: settings[k] for k in SETUP_KEYS}, "results": o.get("results"), "file": o.get("file")}
    LOG.parent.mkdir(parents=True, exist_ok=True)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(json.dumps(rec) + "\n")
    r = o.get("results") or {}

    def fmt(k, d=2):
        return "-" if r.get(k) is None else f"{r[k]:.{d}f}"
    print(f"  {label:22s} P1 {fmt('rise_s')} s  P2 {fmt('overshoot_mm', 1)} mm  P3 {fmt('settle_s')} s  "
          f"P5 {fmt('sse_mm', 1)} mm / {fmt('std_u_mm_s', 1)} mm/s  P4 {fmt('lag30_mm', 1)}/{fmt('lag100_mm', 1)} mm  "
          f"P6 {fmt('pm_deg', 0)} deg", flush=True)


def trials(cid, preset):
    out = [(f"Kp {kp:g}", dict(preset, Kp=kp)) for kp in KP[cid]]
    key, values = SECOND[cid]
    return out + [(f"{key} {v:g}", dict(preset, **{key: v})) for v in values]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("phase", choices=["tune", "verify"])
    ap.add_argument("chosen", nargs="?")
    ap.add_argument("--port", type=int, default=8773)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--only", default="")
    ap.add_argument("--lines", default="")
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--target", default="large white")
    ap.add_argument("--still-std", type=float, default=STEADY_STD_MM)
    ap.add_argument("--tol", type=float, default=PLACE_TOL_MM)
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    TARGET["name"] = a.target
    globals()["STEADY_STD_MM"] = a.still_std
    globals()["PLACE_TOL_MM"] = a.tol
    if a.sim:                                       # simulator runs never mix with the rig's log
        global LOG
        LOG = LOG.with_name(LOG.stem + "-sim.jsonl")
    order = [int(x) for x in a.only.split(",")] if a.only else ORDER
    lines = [float(x) for x in a.lines.split(",")] if a.lines else LINES
    presets = {cid: s for cid, s in setups(a.port).items() if cid in (1, 2, 3)}
    if set(presets) != {1, 2, 3}:
        raise SystemExit("the presets 1-3 are not all in the controller list")
    print(f"log: {LOG}", flush=True)
    try:
        if a.phase == "tune":
            for cid in order:
                for line in lines:
                    print(f"== FT3 {NAMES[cid]}, target on the {line / 10:.0f} cm line", flush=True)
                    home = wait_placed(a.port, line, a.sim)
                    for label, s in trials(cid, presets[cid]):
                        run(a.port, "FT3", cid, label, s, line, home, presets)
        else:
            chosen = json.loads(pathlib.Path(a.chosen).read_text(encoding="utf-8")) if a.chosen else {}
            final = {cid: dict(presets[cid], **chosen.get(str(cid), {})) for cid in order}
            for line in lines:
                print(f"== FT4 target on the {line / 10:.0f} cm line", flush=True)
                home = wait_placed(a.port, line, a.sim)
                for cid in order:
                    for i in range(a.repeats):
                        run(a.port, "FT4", cid, f"{NAMES[cid]} run {i + 1}", final[cid], line, home, presets)
        print("DONE: all runs of this phase finished", flush=True)
        beep(5)
    except Exception as e:                          # noqa: BLE001 - every fault goes to the operator
        print(f"FAULT: {e}", flush=True)
        beep(3, long=True)
        raise
    finally:
        try:
            call(a.port, "op_stop")
            call(a.port, "op_controller", controller=1)
            if SPARE["slot"]:
                time.sleep(1.0)
                call(a.port, "setup_delete", id=SPARE["slot"])
        except RuntimeError:
            pass


if __name__ == "__main__":
    main()
