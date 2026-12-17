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
TARGET_RIG_PLAN = ((2.5, 50.0), (6.3, 0.0), (7.8, -30.0), (10.8, 0.0), (11.8, 100.0), (12.7, 0.0),
                   (14.2, -100.0), (16.0, 0.0), (16.8, -50.0))
TARGET_RIG_END_S = 18.5
LAG_WINDOW_S = 1.0          # P4 = mean error over the last 1 s of each move
DEAD_TIME_S = 0.070         # the reading's delay (firmware KALMAN2_DELAY_SAMPLES x Ts)


def measure_plan(home, target_rig=False, p4_only=False):
    """(s from start, setpoint; None: stop; ("target", speed): the target rig's speed) for the target `home` mm
    from the sensor at the zero: hold home - 50 mm, step to home - 100 mm and back, so the platform works over the
    same 50-100 mm at every distance (on the 60 cm line: 550 and 500 mm). With the target rig, then the setpoint
    home - 200 mm and the target rig's moves of TARGET_RIG_PLAN (P4)."""
    if p4_only:                                 # only the target rig's moves (P4); needs the target rig
        rig = [(0.0, 5.0 * round((home - TARGET_RIG_SETPOINT_OFFSET) / 5.0))]
        return rig + [(dt, ("target", v)) for dt, v in TARGET_RIG_PLAN] + [(TARGET_RIG_END_S, None)]
    h = max(5.0 * round((home - MEASURE_HOLD_MM) / 5.0), 300.0 + MEASURE_STEP_MM)   # the step stays >= 300 mm
    t0, t1, t2, t3 = MEASURE_TIMES
    plan = [(t0, h), (t1, h - MEASURE_STEP_MM), (t2, h)]
    if target_rig:
        plan.append((t3, 5.0 * round((home - TARGET_RIG_SETPOINT_OFFSET) / 5.0)))
        plan += [(t3 + dt, ("target", v)) for dt, v in TARGET_RIG_PLAN]
        t3 += TARGET_RIG_END_S
    return plan + [(t3, None)]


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
    if not target or not target.get("pos") or not target.get("events"):
        return {}
    t, r, y, lin = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    pt, px = (np.array(v, dtype=float) for v in zip(*target["pos"]))
    x_t = np.interp(t, pt, px)
    k = int(round(DEAD_TIME_S / max(float(np.median(np.diff(t))), 1e-3)))
    D = np.full_like(y, np.nan)
    D[:-k] = y[k:]                              # the distance now = the reading one dead time later
    ev = target["events"]
    out = {}
    for (t_on, v), (t_off, _) in zip(ev, ev[1:]):
        key = {-30.0: "lag30_mm", -100.0: "lag100_mm"}.get(round(v, 1))
        m = (t >= t_off - LAG_WINDOW_S) & (t < t_off) & np.isfinite(D)
        if not key or m.sum() < 20:
            continue
        whole = (t >= t_on) & (t < t_off)
        if np.ptp(lin[whole]) < 0.5 * np.ptp(x_t[whole]):      # the own platform did not follow: no P4
            continue
        # inside the window the own platform must chase (at least 30 % of the target's speed); a window where it
        # stands still (e.g. a recording offset) gives no P4. A slow controller still chasing at the end of the
        # move passes: its lag is then a lower bound
        if np.polyfit(t[m], lin[m], 1)[0] < 0.3 * abs(v):
            continue
        out[key] = float(np.mean(D[m] - r[m]))
    return out


def measure_results(a, K):
    """P5 over the hold before the first step, P1-P3 the worse of the two steps."""
    t = a[:, 0]
    out = {}
    ch = np.flatnonzero(np.diff(a[:, 1]) != 0) + 1
    ch = ch[:2]                                 # the two steps (a target-rig phase adds a third change)
    t_step = t[ch[0]] if len(ch) else t[-1]
    w = (t >= t[0] + MEASURE_SETTLE_S) & (t < t_step - 0.2) & np.isfinite(a[:, 2])
    if w.sum() > 100:
        out["sse_mm"] = abs(float(np.mean(a[w, 2] - a[w, 1])))
        out["std_u_mm_s"] = float(np.std(a[w, 4]))
    steps = [step_from_travel(a, k, K) for k in ch if t[-1] - t[k] >= 3.0]
    for key in ("rise_s", "overshoot_mm", "settle_s"):
        vals = [m[key] for m in steps if m.get(key) is not None]
        out[key] = max(vals) if vals else None
    return out
