"""The data both Operate and Compare show: the plant model and, per controller, the targets P1-P6. P1-P5 come
from the controller's latest Measure (one JSON file per controller, named after its settings; P4 only when a second
rig moved the target); P6 from the model with its gains."""

import datetime
import json
import math

import numpy as np
from PySide6 import QtCore
from PySide6.QtCore import Signal

import control_model as cm
import pid_metrics as pm

SETUP_KEYS = ("kalman", "smith", "Kp", "Ti", "Td", "Tf", "sigma_a")
TF_DEFAULT = 0.05
# (key, name, how Measure gets it)
TARGET_ROWS = [("rise_s", "P1 rise time", "the slower of the two steps"),
               ("overshoot_mm", "P2 overshoot", "the larger of the two steps"),
               ("settle_s", "P3 settling", "the slower of the two steps"),
               ("lag30_mm", "P4 lag at 30 mm/s", "second rig moves the target at 30 mm/s for 3 s"),
               ("lag100_mm", "P4 lag at 100 mm/s", "second rig moves the target at 100 mm/s for 1.8 s"),
               ("sse_mm", "P5 steady error", "10 s at the hold distance, target still"),
               ("std_u_mm_s", "P5 speed jitter", "10 s at the hold distance, target still"),
               ("pm_deg", "P6 PM, design delay", "model: margins of the gains"),
               ("pm_worst_deg", "P6 PM, largest delay", "model: margins of the gains"),
               ("amp_peak", "P6 target amplification", "model: the gains")]

MEASURE_TIMES = (0.0, 13.0, 17.0, 21.0)   # hold, step closer, step back, stop [s from start]
# Measure sequence: 3 s to settle, then 10 s of hold for P5 (1000 frames: the sensor is noisy), then two 50 mm
# steps (closer, back) with 4 s each: P1-P3 judge a step over its next 3 s (P3 limit 1 s), plus 1 s margin.
MEASURE_SETTLE_S = 3.0      # P5 from here to the first step
MEASURE_HOLD_MM, MEASURE_STEP_MM = 50.0, 50.0   # hold with the platform 50 mm out, step it to 100 mm
MEASURE_TARGET_MM = (380.0, 1050.0)  # the target at the zero: both setpoints within 300-1000 mm
MEASURE_TARGET_P4_MM = (500.0, 1150.0)  # P4 only: setpoint (200 mm closer) >= 300 mm, the target within the curve


# P4 with a second rig (the target rig): the target sits on its platform, which the PC drives open loop at a known
# speed. Without it, P4 is not measured. The target rig faces the sensor: its zero is its far end and a positive
# speed brings the target closer; with both platforms at their zero the target is ~700-750 mm from the sensor.
# (s after the steps, target speed [mm/s]): bring the target 190 mm closer (the own platform backs off from ~200 mm
# to ~10 mm), away at 30 mm/s for 3 s, closer again, away at 100 mm/s for 1.8 s, back to its zero. Both platforms
# have ~200 mm of travel, so the moves away happen around the setpoint, inside the rated 450-550 mm.
TARGET_RIG_SETPOINT_OFFSET = 200.0      # the setpoint during P4: target distance at the zeros minus this
# Each pair: (seconds after the P4 part starts, target rig speed [mm/s]); + = target closer, - = away, 0 = stand:
#  2.5 s +50 for 3.8 s (190 mm closer) | 6.3 stand | 7.8 -30 for 3 s (away: P4a) | 10.8 stand | 11.8 +100 for 0.9 s
#  (90 mm closer) | 12.7 stand | 14.2 -100 for 1.8 s (away: P4b) | 16.0 stand | 16.8 -50 back to its zero
TARGET_RIG_PLAN = ((2.5, 50.0), (6.3, 0.0), (7.8, -30.0), (10.8, 0.0), (11.8, 100.0), (12.7, 0.0),
                   (14.2, -100.0), (16.0, 0.0), (16.8, -50.0))
TARGET_RIG_END_S = 18.5     # the P4 part ends (stop) 18.5 s after it starts
LAG_WINDOW_S = 1.0          # P4 = mean error over the last 1 s of each move
DEAD_TIME_S = 0.070         # the reading's delay (firmware KALMAN2_DELAY_SAMPLES x Ts)


def measure_plan(home, target_rig=False, p4_only=False):
    """(s from start, setpoint; None: stop; ("target", speed): the target rig's speed) for the target `home` mm
    from the sensor at the zero: hold home - 50 mm, step to home - 100 mm and back, so the platform works over the
    same 50-100 mm at every distance (on the 60 cm line: 550 and 500 mm). With the target rig, then the setpoint
    home - 200 mm and the target rig's moves of TARGET_RIG_PLAN (P4)."""
    # The plan is a list of (time [s from the start], what). "what" is one of: a number = new setpoint for OUR node;
    # ("target", speed) = new speed for the target rig; None = stop. 5.0 * round(x / 5.0) rounds to 5 mm.
    if p4_only:                                 # only the target rig's moves (P4); needs the target rig
        rig = [(0.0, 5.0 * round((home - TARGET_RIG_SETPOINT_OFFSET) / 5.0))]   # our setpoint: home - 200 mm
        # [(dt, ("target", v)) for dt, v in TARGET_RIG_PLAN] turns every (time, speed) pair into a plan entry
        return rig + [(dt, ("target", v)) for dt, v in TARGET_RIG_PLAN] + [(TARGET_RIG_END_S, None)]
    h = max(5.0 * round((home - MEASURE_HOLD_MM) / 5.0), 300.0 + MEASURE_STEP_MM)   # the step stays >= 300 mm
    t0, t1, t2, t3 = MEASURE_TIMES              # 0, 13, 17, 21 s: hold, step closer, step back, end of the steps
    plan = [(t0, h), (t1, h - MEASURE_STEP_MM), (t2, h)]   # hold at h (P5), step 50 mm closer and back (P1-P3)
    if target_rig:                              # a second rig is connected: append the P4 part after the steps
        plan.append((t3, 5.0 * round((home - TARGET_RIG_SETPOINT_OFFSET) / 5.0)))   # our setpoint: home - 200 mm
        plan += [(t3 + dt, ("target", v)) for dt, v in TARGET_RIG_PLAN]     # the target rig's speeds, from 21 s on
        t3 += TARGET_RIG_END_S                  # the stop moves to 21 + 18.5 s
    return plan + [(t3, None)]                  # last entry: stop


def setup_key(s):
    """A controller's settings as a file name; the unused one of Tf and σA is left out."""
    parts = ("kalman" if s["kalman"] else "lowpass") + ("-smith" if s["smith"] else "")
    tail = f"sa{s['sigma_a']:g}" if s["kalman"] else f"tf{1000 * s['Tf']:g}"
    return f"{parts}_kp{s['Kp']:g}_ti{s['Ti']:g}_td{1000 * s['Td']:g}_{tail}"


def same_setup(a, b):
    """True if both setups are given and have the same settings (the same setup_key)."""
    return bool(a) and bool(b) and setup_key(a) == setup_key(b)


class Model:
    """The plant K, τ from the newest <data>/model/<date>/variants.json (control_model.py), and P6 of gains."""

    def __init__(self, folders):
        """Keeps the folders to search for variants.json and loads the newest model."""
        self.folders = folders
        self.load()

    def load(self):
        """Reads K and the dead times from the newest variants.json (defaults if none) and empties the cache."""
        files = sorted((f for d in self.folders for f in d.glob("*/variants.json")), key=lambda f: f.parent.name)
        d = json.loads(files[-1].read_text(encoding="utf-8")) if files else {}
        self.path = files[-1] if files else None
        self.K, self.tau_mean, self.tau_design = d.get("K", 1.08), d.get("tau_mean", 0.048), d.get("tau_design", 0.067)
        self.tau_std, self.tau_worst = d.get("tau_std", 0.014), d.get("tau_worst", 0.103)
        self._cache = {}

    def targets(self, g):
        """P6 of the gains g (P4 is measured with the target rig)."""
        key = setup_key(g)
        if key not in self._cache:
            v = {"Kp": g["Kp"], "Ti": g["Ti"], "Td": g["Td"], "Tf": g.get("Tf", TF_DEFAULT),
                 "controller": {(1, 1): 1, (1, 0): 8, (0, 1): 5, (0, 0): 2}[(int(g["kalman"]), int(g["smith"]))],
                 "sigma_a": g.get("sigma_a")}
            delays = (cm.TAU_RES_DESIGN, cm.TAU_RES_WORST) if g["smith"] else (self.tau_design, self.tau_worst)
            fin = lambda x: float(x) if x is not None and math.isfinite(x) else None
            self._cache[key] = {
                                # P6 phase margin at the design delay (Smith: at the residual delay)
                                "pm_deg": fin(cm.margins(v, self.K, delays[0])["pm"]),
                                # P6 phase margin at the largest delay (Smith: largest residual delay)
                                "pm_worst_deg": fin(cm.margins(v, self.K, delays[1])["pm"]),
                                # P6 target-motion amplification: peak of distance swing / target swing over frequency
                                "amp_peak": fin(cm.target_peak(v, self.K, self.tau_design))}
        return self._cache[key]


class Measurements(QtCore.QObject):
    """The latest Measure of each controller, kept in <folder>/<setup_key>.json."""
    changed = Signal()

    def __init__(self, model):
        """Keeps the model; no folder is open and no measurement is loaded until open()."""
        super().__init__()
        self.model, self.folder, self.items = model, None, {}

    def open(self, folder):
        """The rig's and the simulator's measurements are kept in different folders."""
        if folder == self.folder:
            return
        self.folder, self.items = folder, {}
        for f in sorted(folder.glob("*.json")):
            try:
                m = json.loads(f.read_text(encoding="utf-8"))
                self.items[setup_key(m["setup"])] = m
            except (OSError, ValueError, KeyError):
                pass
        self.changed.emit()

    def clear(self):
        """Deletes each measurement's <setup_key>.json in the folder (runs.jsonl stays) and empties the list."""
        for key in self.items:
            (self.folder / f"{key}.json").unlink(missing_ok=True)
        self.items = {}
        self.changed.emit()

    def get(self, setup):
        """The latest Measure of this setup, or None."""
        return self.items.get(setup_key(setup)) if setup else None

    def results(self, setup):
        """P1-P6 of a controller: the measured part if measured, the model part always."""
        if not setup or setup["Kp"] <= 0:
            return {}
        m = self.get(setup)
        return dict(m["results"] if m else {}, **self.model.targets(setup))

    def add(self, setup, rows, source, target=None):
        """A finished Measure; rows: (t, setpoint, distance, LinMot, speed command); target: the target rig's
        speed changes and positions, or None. Saved at once: the latest per controller as <setup_key>.json, and
        every run appended to runs.jsonl (test series)."""
        a = np.asarray(rows, dtype=float)
        t = a[:, 0] - a[0, 0]
        d = travel_distance(t, a[:, 2], a[:, 3], self.model.K)
        k = slice(None, None, 2)                    # 20 ms is enough for the chart
        s = {x: setup[x] for x in SETUP_KEYS}
        m = {"setup": s, "when": datetime.datetime.now().isoformat(timespec="minutes"), "source": source,
             "results": dict(measure_results(a, self.model.K), **target_lags(a, target, self.model.K)),
             "t": t[k].round(3).tolist(), "r": a[k, 1].tolist(),
             "d": np.round(d[k], 2).tolist(), "u": np.round(a[k, 4], 1).tolist()}
        self.items[setup_key(s)] = m
        self.folder.mkdir(parents=True, exist_ok=True)
        (self.folder / f"{setup_key(s)}.json").write_text(json.dumps(m), encoding="utf-8")
        run = {"when": m["when"], "source": source, "setup": s, "hold_mm": float(a[0, 1]),
               "results": m["results"], "model": self.model.targets(s), "target": target}
        with open(self.folder / "runs.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps(run) + "\n")
        self.changed.emit()
        return m


def _p4_only_add(self, setup, rows, source, target):
    """A P4-only run: P4 of the stored Measure replaced, everything else kept."""
    a = np.asarray(rows, dtype=float)
    s = {x: setup[x] for x in SETUP_KEYS}
    lags = target_lags(a, target, self.model.K)
    m = dict(self.items.get(setup_key(s)) or {"setup": s, "t": [], "r": [], "d": [], "u": [], "results": {}})
    m["results"] = dict(m["results"], **{k: lags.get(k) for k in ("lag30_mm", "lag100_mm")})
    m["when"], m["source"] = datetime.datetime.now().isoformat(timespec="minutes"), source
    self.items[setup_key(s)] = m
    self.folder.mkdir(parents=True, exist_ok=True)
    (self.folder / f"{setup_key(s)}.json").write_text(json.dumps(m), encoding="utf-8")
    with open(self.folder / "runs.jsonl", "a", encoding="utf-8") as f:
        f.write(json.dumps({"when": m["when"], "source": source, "setup": s, "p4_only": True, "results": lags,
                            "target": target}) + "\n")
    self.changed.emit()
    return m


Measurements.add_p4 = _p4_only_add


def travel_distance(t, y, lin, K, hold=(3.0, 12.8)):
    """The distance from the own travel, D0 − K × LinMot: exact for a fixed target, free of the sensor's noise and
    steps; D0 from the reading over the hold."""
    w = (t >= hold[0]) & (t <= hold[1]) & np.isfinite(y)
    return float(np.median(y[w] + K * lin[w])) - K * lin if w.sum() >= 20 else y


def step_from_travel(a, k, K):
    """P1-P3 of the setpoint change at row k over its next 3 s, from the own travel. Rated against where the
    distance comes to rest, not the setpoint: resting inside the deadband is P5's error, not an overshoot."""
    t, ts = a[:, 0], a[k, 0]
    before = a[(t >= ts - 0.5) & (t < ts) & np.isfinite(a[:, 2]), 2]
    w = (t >= ts - 0.2) & (t <= ts + 3.0)
    y0 = float(np.median(before)) if len(before) else a[k - 1, 1]
    y = y0 - K * (a[w, 3] - a[k, 3])
    y_end = float(np.mean(y[t[w] >= ts + 2.5]))
    band = max(0.05 * abs(a[k, 1] - a[k - 1, 1]), 3.0 * float(np.std(before))) if len(before) > 5 else None
    return pm.step_metrics(t[w] - ts, y, y0, y_end, band=band)


def target_lags(a, target, K):
    """P4: the lag behind the target rig's moves away, from the own reading: the reading shows the distance one dead
    time (70 ms) late, so the distance now is the reading 70 ms later; over the last LAG_WINDOW_S of a move it
    averages across many of the sensor's output steps. Lag = mean (distance - setpoint) there, at 30 and at
    100 mm/s. The target rig's resolution does not enter: its position (its pulse count) only checks that the own
    platform followed, since a drive fault leaves the pulses counting while nothing moves."""
    # target: what the worker logged about the target rig: "events" = [(time, speed), ...] every speed command,
    # "pos" = [(time, position), ...] every 0.1 s. Nothing logged (no target rig) -> {} = no P4 (shown as "-").
    if not target or not target.get("pos") or not target.get("events"):
        return {}
    # a: our recording, one row per 10 ms: columns 0 time, 1 setpoint, 2 distance reading, 3 our LinMot position
    t, r, y, lin = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    # zip(*list) splits the (time, position) pairs into two lists: pt = times, px = target rig positions
    pt, px = (np.array(v, dtype=float) for v in zip(*target["pos"]))
    x_t = np.interp(t, pt, px)                  # the target rig's position at each of our row times
    # k: the dead time in rows: 0.070 s / 0.010 s per row = 7
    k = int(round(DEAD_TIME_S / max(float(np.median(np.diff(t))), 1e-3)))
    D = np.full_like(y, np.nan)                 # D: the distance now, same length as y, first all NaN (unknown)
    D[:-k] = y[k:]                              # the distance now = the reading one dead time later (k rows on)
    ev = target["events"]
    out = {}
    # zip(ev, ev[1:]) pairs each speed command with the next one: (t_on, v) starts a move at speed v, t_off is when
    # the next command ends it
    for (t_on, v), (t_off, _) in zip(ev, ev[1:]):
        key = {-30.0: "lag30_mm", -100.0: "lag100_mm"}.get(round(v, 1))   # only the moves away count: P4a, P4b
        m = (t >= t_off - LAG_WINDOW_S) & (t < t_off) & np.isfinite(D)     # window: the move's last 1 s
        if not key or m.sum() < 20:             # another move, or fewer than 20 rows in the window: skip
            continue
        whole = (t >= t_on) & (t < t_off)       # all rows of this move
        # check 1: our platform's travel (np.ptp = max - min) at least half the target's: else the target rig did
        # not really move (a drive fault keeps its pulse count going) and our platform had nothing to chase
        if np.ptp(lin[whole]) < 0.5 * np.ptp(x_t[whole]):      # the own platform did not follow: no P4
            continue
        # inside the window the own platform must chase (at least 30 % of the target's speed); a window where it
        # stands still (e.g. a recording offset) gives no P4. A slow controller still chasing at the end of the
        # move passes: its lag is then a lower bound
        # check 2: np.polyfit(..., 1)[0] = slope of a straight line through our position in the window = our speed
        # (positive = towards the target, which is the chase while the target moves away)
        if np.polyfit(t[m], lin[m], 1)[0] < 0.3 * abs(v):
            continue
        out[key] = float(np.mean(D[m] - r[m]))  # P4 = mean (distance now - setpoint) in the window = the lag
    return out                                  # e.g. {"lag30_mm": 7.4, "lag100_mm": 20.9}


def measure_results(a, K):
    """P5 over the hold before the first step, P1-P3 the worse of the two steps.
    a: the recording, one row per 10 ms frame, 5 columns: 0 time [s], 1 setpoint [mm], 2 distance reading [mm],
    3 LinMot position [mm], 4 speed command [mm/s]. a[:, 1] = all rows of column 1 (the whole setpoint column);
    a[w, 2] = only the rows where the true/false list w is true, column 2."""
    t = a[:, 0]                                 # the time column
    out = {}                                    # the results, filled below: out["sse_mm"] = ...

    # ch: the row numbers where the setpoint changes, i.e. the two steps (e.g. [1300, 1700] for 13 s and 17 s).
    # np.diff = each setpoint minus the one before (0 except at a step); != 0 -> true/false per row;
    # np.flatnonzero -> the positions of the trues; + 1 because diff compares row i+1 with row i
    ch = np.flatnonzero(np.diff(a[:, 1]) != 0) + 1
    ch = ch[:2]                                 # only the first two: a target-rig phase (P4) adds a third change
    t_step = t[ch[0]] if len(ch) else t[-1]     # time of the first step; no step -> the last time (t[-1])

    # P5 window: the 10 s hold with the target still. w is a true/false list, one entry per row; 
    # at least 3 s after the start (time to settle) and until 0.2 s before the first step and the row has a
    # distance
    w = (t >= t[0] + MEASURE_SETTLE_S) & (t < t_step - 0.2) & np.isfinite(a[:, 2])
    if w.sum() > 100:                           # w.sum() counts the trues: at least 100 rows (1 s), or no P5
        # P5 steady error: distance - setpoint in every window row, averaged (np.mean), sign removed (abs); the
        # sensor's noise averages out over ~1000 frames
        out["sse_mm"] = abs(float(np.mean(a[w, 2] - a[w, 1])))
        # P5 speed jitter: standard deviation (np.std) of the speed command over the window. The ideal command is
        # 0 for a still target, so the scatter is the controller reacting to the sensor's noise and output steps
        out["std_u_mm_s"] = float(np.std(a[w, 4]))

    # P1-P3 of each step over the 3 s after it (step_from_travel). [... for k in ch if ...] builds a list: for
    # every step row k, the results of that step, skipping a step with less than 3 s of recording after it
    steps = [step_from_travel(a, k, K) for k in ch if t[-1] - t[k] >= 3.0]
    for key in ("rise_s", "overshoot_mm", "settle_s"):     # P1 rise time, P2 overshoot, P3 settling time
        vals = [m[key] for m in steps if m.get(key) is not None]   # this value from each step that has one
        out[key] = max(vals) if vals else None  # the worse (larger) of the two steps; none -> None (shown as "-")
    return out                                  # P4 is added by the caller (target_lags), P6 comes from the model
