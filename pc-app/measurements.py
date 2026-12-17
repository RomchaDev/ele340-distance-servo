"""The data both Operate and Compare show: the plant model and, per controller, the targets P1-P6. P1-P3 and P5 come
from the controller's latest Measure (one JSON file per controller, named after its settings); P4 and P6 from the
model with its gains."""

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
               ("lag30_mm", "P4 lag at 30 mm/s", "model: simulation of the gains"),
               ("lag100_mm", "P4 lag at 100 mm/s", "model: simulation of the gains"),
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


def measure_plan(home):
    """(s from start, setpoint; None: stop) for the target `home` mm from the sensor at the zero: hold
    home - 50 mm, step to home - 100 mm and back, so the platform works over the same 50-100 mm at every
    distance (on the 60 cm line: 550 and 500 mm)."""
    h = max(5.0 * round((home - MEASURE_HOLD_MM) / 5.0), 300.0 + MEASURE_STEP_MM)   # the step stays >= 300 mm
    t0, t1, t2, t3 = MEASURE_TIMES
    return [(t0, h), (t1, h - MEASURE_STEP_MM), (t2, h), (t3, None)]


def setup_key(s):
    """A controller's settings as a file name; the unused one of Tf and σA is left out."""
    parts = ("kalman" if s["kalman"] else "lowpass") + ("-smith" if s["smith"] else "")
    tail = f"sa{s['sigma_a']:g}" if s["kalman"] else f"tf{1000 * s['Tf']:g}"
    return f"{parts}_kp{s['Kp']:g}_ti{s['Ti']:g}_td{1000 * s['Td']:g}_{tail}"


def same_setup(a, b):
    return bool(a) and bool(b) and setup_key(a) == setup_key(b)


class Model:
    """The plant K, τ from the newest <data>/model/<date>/variants.json (control_model.py), and P4/P6 of gains."""

    def __init__(self, folders):
        self.folders = folders
        self.load()

    def load(self):
        files = sorted((f for d in self.folders for f in d.glob("*/variants.json")), key=lambda f: f.parent.name)
        d = json.loads(files[-1].read_text(encoding="utf-8")) if files else {}
        self.path = files[-1] if files else None
        self.K, self.tau_mean, self.tau_design = d.get("K", 1.08), d.get("tau_mean", 0.048), d.get("tau_design", 0.067)
        self.tau_std, self.tau_worst = d.get("tau_std", 0.014), d.get("tau_worst", 0.103)
        self._cache = {}

    def targets(self, g):
        """P4 and P6 of the gains g."""
        key = setup_key(g)
        if key not in self._cache:
            v = {"Kp": g["Kp"], "Ti": g["Ti"], "Td": g["Td"], "Tf": g.get("Tf", TF_DEFAULT),
                 "controller": {(1, 1): 1, (1, 0): 8, (0, 1): 5, (0, 0): 2}[(int(g["kalman"]), int(g["smith"]))],
                 "sigma_a": g.get("sigma_a")}
            delays = (cm.TAU_RES_DESIGN, cm.TAU_RES_WORST) if g["smith"] else (self.tau_design, self.tau_worst)
            # P4 steady lag at 30 and 100 mm/s: simulated target moving away at vt for 3 s,
            # lag = mean error over the last 1 s of the move (2.5-3.5 s), mean of 3 noise seeds
            lags = []
            for vt in (30.0, 100.0):    # steady lag behind a target moving away at vt, at 500 mm, 3 seeds
                runs = []
                for seed in range(3):
                    t, y, _ = cm.simulate(self.K, self.tau_mean, v, r=lambda t: 500.0,
                                          d=lambda t, vt=vt: vt * min(max(t - 0.5, 0.0), 3.0), y0=500.0, t_end=3.6,
                                          noise=True, seed=seed, true_distance=True, steps=True)
                    runs.append(float(np.mean(y[(t > 2.5) & (t < 3.5)] - 500.0)))
                lags.append(float(np.mean(runs)))
            fin = lambda x: float(x) if x is not None and math.isfinite(x) else None
            self._cache[key] = {"lag30_mm": lags[0], "lag100_mm": lags[1],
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
        for key in self.items:
            (self.folder / f"{key}.json").unlink(missing_ok=True)
        self.items = {}
        self.changed.emit()

    def get(self, setup):
        return self.items.get(setup_key(setup)) if setup else None

    def results(self, setup):
        """P1-P6 of a controller: the measured part if measured, the model part always."""
        if not setup or setup["Kp"] <= 0:
            return {}
        m = self.get(setup)
        return dict(m["results"] if m else {}, **self.model.targets(setup))

    def add(self, setup, rows, source):
        """A finished Measure; rows: (t, setpoint, distance, LinMot, speed command). Saved at once: the latest
        per controller as <setup_key>.json, and every run appended to runs.jsonl (test series)."""
        a = np.asarray(rows, dtype=float)
        t = a[:, 0] - a[0, 0]
        d = travel_distance(t, a[:, 2], a[:, 3], self.model.K)
        k = slice(None, None, 2)                    # 20 ms is enough for the chart
        s = {x: setup[x] for x in SETUP_KEYS}
        m = {"setup": s, "when": datetime.datetime.now().isoformat(timespec="minutes"), "source": source,
             "results": measure_results(a, self.model.K), "t": t[k].round(3).tolist(), "r": a[k, 1].tolist(),
             "d": np.round(d[k], 2).tolist(), "u": np.round(a[k, 4], 1).tolist()}
        self.items[setup_key(s)] = m
        self.folder.mkdir(parents=True, exist_ok=True)
        (self.folder / f"{setup_key(s)}.json").write_text(json.dumps(m), encoding="utf-8")
        run = {"when": m["when"], "source": source, "setup": s, "hold_mm": float(a[0, 1]),
               "results": m["results"], "model": self.model.targets(s)}
        with open(self.folder / "runs.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps(run) + "\n")
        self.changed.emit()
        return m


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


def measure_results(a, K):
    """P5 over the hold before the first step, P1-P3 the worse of the two steps."""
    t = a[:, 0]
    out = {}
    ch = np.flatnonzero(np.diff(a[:, 1]) != 0) + 1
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
