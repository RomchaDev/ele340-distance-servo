"""Closed-loop PID tests of the servo: gains with live stability margins, setpoint step, setpoint ramp and free run,
recorded by the control node (streamed while the test runs), metrics against the simulation, comparison of runs.

    python pid_app.py [--sim] [--api-port 8773] [--data DIR] [--size 1280x720]

The gains, presets and margins use the newest data/model/<date>/variants.json (control_model.py). Runs are saved to
data/pid/<date>/. --sim connects to the simulator at start. The app serves its functions as tools on
http://127.0.0.1:8773 (api_server.py; api_call.py --port 8773).
"""

import argparse
import collections
import queue
import csv
import datetime
import json
import math
import re
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
import pyqtgraph as pg
import serial.tools.list_ports
from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCore import Qt, Signal

import control_model as cm
import pid_metrics as pm
from api_server import ToolServer
from servo_link import (COMMAND_OPEN_LOOP, COMMAND_RUN, COMMAND_STOP, MAX_SPEED_MM_S, STATE_ESTOP, STATE_NAMES,
                        STATE_OPEN_LOOP, STATE_STOPPED, RecStream)
from servo_sim import SimServo
from step_app import (ACCENT, DANGER, DIST_VALID, INK, MUTED, OK, RUN_COLOURS, SIMULATOR, STYLE, WARN, LinkThread,
                      RunAborted, banner, fmt, muted)

API_PORT = 8773
HERE = Path(__file__).resolve().parent
DATA_DIR = HERE / "data" / "pid"
MODEL_DIR = HERE / "data" / "model"
STROKE_DEFAULT = 210
TRAVEL_MARGIN_MM = 3.0      # setpoints must leave this much travel to the soft limits
TF_FIXED = 0.05             # D filter [s], not in the UI
PRE_S = 1.0                 # recorded before the step or ramp
SETTLE_TOL_MM, SETTLE_HOLD_S, SETTLE_TIMEOUT_S = 3.0, 0.5, 5.0
TYPES = {"step": "Setpoint step", "ramp": "Setpoint ramp", "free": "Free run"}
OP_DIR = HERE / "data" / "operate"     # Operate session logs
NODE_USB_VID = 0x0403                   # FTDI: the USB-serial adapter of the control node's PC link
SMITH_CONTROLLERS = (1, 4, 5, 6, 7, 9)  # controllers with the Smith part: P6 at the residual delay
TOO_CLOSE_MM, TOO_FAR_MM = 250, 1100    # Operate warnings on the distance reading
HIGH_VOLTAGE_V = 1.0                    # out of range above this voltage = too close (sensor near end), below = too far
REC_COLUMNS = ["t_s", "distance_mm", "voltage_v", "linmot_mm", "speed_cmd_mm_s"]


def pm_colour(pm_deg):
    if pm_deg is None or not math.isfinite(pm_deg):
        return MUTED
    return OK if pm_deg >= 45 else WARN if pm_deg >= 30 else DANGER


def short_name(name, n=28):
    s = re.sub(r"\s*\([^)]*\)", "", name).replace("tau", "τ")
    head, sep, tail = s.partition(": ")
    if sep and len(head) >= 8:
        s = head
    return s if len(s) <= n else s[:n - 1].rstrip(" ,") + "…"


# ====================================================================================== model and margins
class Model:
    """Plant and presets from the newest data/model/<date>/variants.json (control_model.py)."""

    def __init__(self):
        self.path, self.K, self.tau_mean, self.tau_std, self.tau_design, self.variants = None, 1.017, 0.048, 0.0136, \
            0.0666, {}
        files = sorted(MODEL_DIR.glob("*/variants.json"))
        if files:
            self.path = files[-1]
            d = json.loads(self.path.read_text(encoding="utf-8"))
            self.K, self.tau_mean, self.tau_std = d["K"], d["tau_mean"], d["tau_std"]
            self.tau_design, self.variants = d["tau_design"], d["variants"]
            self.tau_worst = d.get("tau_worst")
        if not getattr(self, "tau_worst", None):
            self.tau_worst = self.tau_mean + 2 * self.tau_std + cm.TS / 2   # older variants.json
        self.tau_res = (cm.TAU_RES_DESIGN, cm.TAU_RES_WORST)    # Smith: the residual delays (model error)
        self._lags = {}

    def delays(self, g):
        """Delays for the margins (P6): the plant's full dead time; with the Smith part (controllers 1, 4, 5) the
        delay is taken out of the loop, so the residual delay, the error of the delay model."""
        return self.tau_res if g.get("controller", 0) in SMITH_CONTROLLERS else (self.tau_design, self.tau_worst)

    def lags(self, g):
        """P4: steady lag behind a target at a constant 30 and 100 mm/s, simulated at 500 mm with the sensor's
        noise and output steps: mean real error over the last 1 s of a 3 s move, 3 seeds."""
        key = (g["Kp"], g["Ti"], g["Td"], g.get("controller", 0), g.get("sigma_a"), g.get("Tf", TF_FIXED))
        if key not in self._lags:
            v = {"Kp": g["Kp"], "Ti": g["Ti"], "Td": g["Td"], "Tf": g.get("Tf", TF_FIXED),
                 "controller": g.get("controller", 0), "sigma_a": g.get("sigma_a")}
            out = []
            for vt in (30.0, 100.0):
                lag = []
                for seed in range(3):
                    t, y, _ = cm.simulate(self.K, self.tau_mean, v, r=lambda t: 500.0,
                                          d=lambda t, vt=vt: vt * min(max(t - 0.5, 0.0), 3.0), y0=500.0, t_end=3.6,
                                          noise=True, seed=seed, true_distance=True, steps=True)
                    lag.append(float(np.mean(y[(t > 2.5) & (t < 3.5)] - 500.0)))
                out.append(float(np.mean(lag)))
            self._lags[key] = out
        return self._lags[key]

    def margins(self, g):
        v = {"Kp": g["Kp"], "Ti": g["Ti"], "Td": g["Td"], "Tf": g.get("Tf", TF_FIXED), "controller": g.get("controller", 0)}
        if g["Kp"] <= 0:
            return None
        td_, tw_ = self.delays(g)
        m = cm.margins(v, self.K, td_)
        pess = cm.margins(v, self.K, tw_)["pm"]
        lag30, lag100 = self.lags(g)
        amp = cm.target_peak(v, self.K, self.tau_design)          # the target's motion: always the full dead time
        f = lambda x: None if x is None or not math.isfinite(x) else float(x)
        return {"pm_deg": f(m["pm"]), "gm": f(m["gm"]), "gm_db": f(20 * math.log10(m["gm"])) if m["gm"] > 0 and
                math.isfinite(m["gm"]) else None, "wc_rad_s": f(m["wc"]), "fc_hz": f(m["wc"] / (2 * math.pi)),
                "dm_s": f(m["dm"]), "pm_worst_deg": f(pess), "amp_peak": f(amp), "lag30_mm": f(lag30),
                "lag100_mm": f(lag100),
                "K": self.K, "tau_design_s": td_, "tau_worst_s": tw_, "controller": g.get("controller", 0)}

    def simulate(self, g, r_of, r0, t0, t1):
        """Noise-free simulation of the loop (control_model.simulate) from t0 to t1 (t = 0 at the test start), the
        plant at the measured mean dead time. Returns t, the real distance (no sensor), u every 10 ms."""
        v = {"Kp": g["Kp"], "Ti": g["Ti"], "Td": g["Td"], "Tf": TF_FIXED, "controller": g.get("controller", 0),
             "sigma_a": g.get("sigma_a")}
        ts, ys, us = cm.simulate(self.K, self.tau_mean, v, r=lambda t: r_of(t + t0), y0=r0, t_end=t1 - t0,
                                 true_distance=True)
        k = slice(0, None, 10)
        return ts[k] + t0, ys[k], us[k]


# ====================================================================================== runs
class PidRun:
    def __init__(self, rid):
        self.id = rid
        self.created = datetime.datetime.now().isoformat(timespec="seconds")
        self.type = "step"
        self.params = {}
        self.gains = {}
        self.preset = ""
        self.margins = None
        self.plant = {}
        self.rec = np.zeros((0, 5))         # t from the test start [s], distance, voltage, LinMot, speed command
        self.schedule = []                  # setpoint writes [t, r]: r holds until the next write
        self.ended = ""
        self.warnings = []
        self.metrics = {}
        self.sim_metrics = {}
        self.path = None
        self._sim = None

    @property
    def colour(self):
        return RUN_COLOURS[(self.id - 1) % len(RUN_COLOURS)]

    def r_of(self, t):
        t = np.asarray(t, dtype=float)
        ts = np.array([s[0] for s in self.schedule])
        rs = np.array([s[1] for s in self.schedule])
        i = np.clip(np.searchsorted(ts, t, side="right") - 1, 0, len(ts) - 1)
        return rs[i]

    def r_fun(self):
        if self.type == "ramp":         # the writes approximate a line: interpolate between them
            ts = np.array([s[0] for s in self.schedule])
            rs = np.array([s[1] for s in self.schedule])
            return lambda t: float(np.interp(t, ts, rs))
        return lambda t: float(self.r_of(t))

    def r_array(self, t):
        return np.array([self.r_fun()(x) for x in t]) if self.type == "ramp" else self.r_of(t)

    def gains_text(self):
        g = self.gains
        return f"Kp {g['Kp']:.2f}  Ti {g['Ti']:.3f}  Td {1000 * g['Td']:.0f} ms" + \
            (f"  · Kalman σA {g.get('sigma_a') or 300:.0f}" if g.get("controller") == 1 else "")

    def title(self):
        p = self.params
        if self.type == "step":
            return f"Step {p['r0']:.0f}→{p['r1']:.0f} mm"
        if self.type == "ramp":
            return f"Setpoint ramp {p['r0']:.0f}↔{p['r1']:.0f} mm, {p['speed']:.0f} mm/s"
        return f"Free run at {p['r0']:.0f} mm"

    def key_text(self, which="metrics"):
        field, label, unit, _ = pm.KEY[self.type]
        v = getattr(self, which).get(field)
        if v is None:
            return f"{label} –"
        return f"{label} {1000 * v:.0f} ms" if unit == "s" else f"{label} {v:.1f} {unit}"

    def ratings(self):
        return pm.rate_run(self.type, self.params, self.metrics, self.margins)

    def target_summary(self):
        """'P1 ✓ P2 ✓ P3 ✗ P5 ✓' (per target ID: ✗ if any of its values fails, – if not rated)."""
        res = {}
        for t, v, ok in self.ratings():
            if t["test"] == "model":
                continue
            prev = res.get(t["id"], "✓")
            res[t["id"]] = "✗" if ok is False or prev == "✗" else ("–" if ok is None else prev)
        return "  ".join(f"{k} {v}" for k, v in res.items())

    def label(self):
        preset = f" · {self.preset}" if self.preset else ""
        s = f"#{self.id}  {self.title()}{preset}  ·  {self.ended}\n{self.gains_text()}"
        if self.metrics:
            s += f"\n{self.target_summary()}"
        return s

    def sim(self, model):
        if self._sim is None and self.type != "free" and len(self.rec):
            t0, t1 = float(self.rec[0, 0]), float(self.rec[-1, 0])
            self._sim = model.simulate(self.gains, self.r_fun(), self.params["r0"], t0, t1)
        return self._sim

    def true_distance(self, model):
        """The real distance from the LinMot position: with the target fixed it is c - K p(t), exact and free of
        sensor error; c from the measured distance (median of y + K p(t - tau) over the run). None for a free run,
        where the person moves the target."""
        if self.type == "free" or not len(self.rec):
            return None
        t, y, p = self.rec[:, 0], self.rec[:, 1], self.rec[:, 3]
        c = np.nanmedian(y + model.K * np.interp(t - model.tau_mean, t, p))
        return c - model.K * p

    def compute_metrics(self, model):
        t, y, u = self.rec[:, 0], self.rec[:, 1], self.rec[:, 4]
        yt = self.true_distance(model)
        self.metrics = self._metrics(t, y if yt is None else yt, u)
        s = self.sim(model)
        self.sim_metrics = self._metrics(*s, band=self.metrics.get("band_mm")) if s is not None else {}

    def _metrics(self, t, y, u, band=None):
        p = self.params
        if self.type == "step":
            return pm.step_metrics(t, y, p["r0"], p["r1"], band)
        r = self.r_array(t)
        if self.type == "ramp":
            d, hold = abs(p["r1"] - p["r0"]) / p["speed"], p.get("hold_s", 1.0)
            return pm.ramp_metrics(t, y, r, [(0.0, d), (d + hold, 2 * d + hold)], d + hold)
        m = t >= 0
        return pm.free_metrics(y[m], r[m], u[m])

    def to_json(self):
        return {"version": 2, "id": self.id, "created": self.created, "type": self.type, "params": self.params,
                "gains": self.gains, "preset": self.preset, "plant": self.plant, "margins": self.margins,
                "ended": self.ended, "warnings": self.warnings, "metrics": self.metrics,
                "sim_metrics": self.sim_metrics,
                "setpoint_schedule": {"note": "setpoint writes [t s, r mm]; r holds until the next write",
                                      "rows": self.schedule},
                "recording": {"note": "recorded by the control node (ring, streamed during the test), one sample per "
                                      "10 ms frame; t = 0 at the test start (REG_REC_EVENT_MS of the first setpoint "
                                      "write); distance null = invalid",
                              "columns": REC_COLUMNS,
                              "rows": [[round(float(r[0]), 4), None if not np.isfinite(r[1]) else float(r[1]),
                                        float(r[2]), float(r[3]), float(r[4])] for r in self.rec]}}

    @staticmethod
    def from_json(d, rid):
        r = PidRun(rid)
        r.created, r.type, r.params = d["created"], d["type"], d["params"]
        r.gains = {k: v for k, v in d["gains"].items() if k != "b"}     # older files carry a setpoint weight b
        r.preset, r.plant, r.margins = d.get("preset", ""), d.get("plant", {}), d.get("margins")
        r.ended, r.warnings = d.get("ended", ""), d.get("warnings", [])
        r.metrics, r.sim_metrics = d.get("metrics", {}), d.get("sim_metrics", {})
        r.schedule = d["setpoint_schedule"]["rows"]
        rows = [[np.nan if v is None else v for v in row] for row in d["recording"]["rows"]]
        r.rec = np.array(rows, dtype=float).reshape(-1, 5)
        return r


# ====================================================================================== serial thread
class PidLink(LinkThread):
    """step_app's link thread (connect, status, stroke, stop) plus the closed-loop tests. The recorder is streamed
    while the test runs (RecStream), so a test can last as long as wanted."""

    SIM_KW = {"target_distance_mm": 780}

    def __init__(self):
        super().__init__()
        self.end_test = threading.Event()   # "Stop test" / Operate "Stop": end normally and save
        self.op_cmds = queue.Queue()        # Operate: setpoint changes while running

    def _handle(self, cmd):
        if cmd[0] == "test":
            self._run_pid_test(cmd[1])
        elif cmd[0] == "operate":
            self._run_operate(cmd[1])
        elif cmd[0] == "home":
            self._return_home()
        elif cmd[0] in ("read_gains", "write_gains"):
            self._gains(cmd[1] if cmd[0] == "write_gains" else None)
        else:
            super()._handle(cmd)

    def _gains(self, g):
        """Writes the gains (only while stopped), then reads back what the firmware has (op:gains)."""
        link = self.link
        if link is None:
            return
        try:
            if g is not None:
                if link.read_status().state != STATE_STOPPED:
                    raise RuntimeError("the servo must be stopped")
                link.set_pid(g["Kp"], g["Ti"], g["Td"], g.get("Tf", TF_FIXED))
                link.set_controller(g["controller"])
                if g["controller"] in (1, 3, 4, 6, 7, 8, 9):     # the Kalman filter's sigmaA
                    link.set_sigma_a(g["sigma_a"])
                self.message.emit("info", "Controller sent to the firmware")
            self.emit_gains(link)
        except Exception as e:      # noqa: BLE001 - shown
            self.message.emit("error", f"Controller: {type(e).__name__}: {e}")

    def emit_gains(self, link):
        k = link.read_pid()
        self.message.emit("op:gains", f"{k[0]},{k[1]},{k[2]},{link.read_controller()},{link.read_sigma_a()},{k[3]}")

    def _run_pid_test(self, p):
        link = self.link
        if link is None:
            self.run_done.emit({"ok": False, "warnings": ["not connected"]})
            return
        self.busy = True
        self.stop_flag.clear()
        self.end_test.clear()
        t0 = time.perf_counter()
        stream = RecStream(link)
        S = {"phase": "start", "rows": [], "event": None, "t_rec": None, "schedule": [], "warnings": [],
             "ended": "", "last": None, "since": None, "recording": False}
        expect = [COMMAND_RUN]
        last_emit = [0.0]
        new_rows = []

        def emit(force=False):
            now = time.perf_counter()
            if force or now - last_emit[0] > 0.1:
                last_emit[0] = now
                if new_rows:
                    self.samples.emit(list(new_rows))
                    new_rows.clear()
                d = S["last"] or {}
                self.progress.emit({"phase": S["phase"], "elapsed_s": now - t0, "state": d.get("state"),
                                    "distance_mm": d.get("distance_mm"), "linmot_mm": d.get("linmot_mm"),
                                    "since_test_s": S["since"], "event_ms": S["event"],
                                    "schedule": list(S["schedule"]), "duration_s": p["duration_s"]})

        def pump():
            """New recorded samples (also while waiting)."""
            if S["recording"]:
                rows, _ = stream.poll(max_windows=4)
                S["rows"] += rows
                new_rows.extend(rows)

        def poll(check=True):
            ts = time.perf_counter()
            d = link.read_fast()
            S["last"] = d
            pump()
            emit()
            if check:
                if self.stop_flag.is_set():
                    link.set_command(COMMAND_STOP)
                    raise RunAborted("STOP pressed")
                if d["state"] != expect[0]:
                    raise RunAborted("emergency stop (SW1)" if d["state"] == STATE_ESTOP else
                                     f"the control node left the mode (state {STATE_NAMES.get(d['state'], d['state'])})")
            rest = 0.02 - (time.perf_counter() - ts)
            if rest > 0:
                time.sleep(rest)
            return d

        def wait(seconds):
            """Polls for `seconds` (0 = until Stop test); False if the test was ended."""
            t_end = time.perf_counter() + (seconds if seconds > 0 else 1e9)
            while time.perf_counter() < t_end:
                if self.end_test.is_set():
                    return False
                poll()
            return True

        def stamp():
            """Recorder time of the last setpoint write (REG_REC_EVENT_MS wraps after 65.5 s)."""
            raw = link.rec_status()["event_ms"]
            pc_ms = (time.perf_counter() - S["t_rec"]) * 1000
            return raw + 65536 * round((pc_ms - raw) / 65536)

        def finish_recording():
            if S["recording"]:
                link.rec_stop()
                S["phase"] = "upload"
                for _ in range(100):            # the rest of the ring
                    rows, _ = stream.poll(max_windows=8)
                    S["rows"] += rows
                    new_rows.extend(rows)
                    if stream.next >= stream.total:
                        break
                S["recording"] = False
                if stream.lost:
                    S["warnings"].append(f"{stream.lost} samples were overwritten before they were read")
                emit(True)

        g = p["gains"]
        try:
            st = link.read_status()
            if st.state != STATE_STOPPED:
                raise RunAborted(f"the control node is {st.state_name}; it must be stopped")
            home = (st.distance_mm or 0) + p["K"] * st.linmot_mm      # distance with the LinMot at 0 mm
            for r in p["setpoints"]:
                travel = (home - r) / p["K"]
                if st.distance_mm and not -8 <= travel <= p["stroke"] - 5 + 8:
                    raise RunAborted(f"setpoint {r:.0f} mm needs {travel:.0f} mm of LinMot travel (0-{p['stroke'] - 5})")
            link.set_pid(g["Kp"], g["Ti"], g["Td"], TF_FIXED)
            link.set_controller(g.get("controller", 0))          # REG_CONTROLLER: 1 = Kalman predictor
            if g.get("controller") == 1:
                link.set_sigma_a(g.get("sigma_a") or 300.0)       # REG_KALMAN_SIGMA_A
            link.set_setpoint(p["r0"])
            link.set_command(COMMAND_RUN)
            t_c = time.perf_counter()
            d = poll(False)
            while d["state"] != COMMAND_RUN and time.perf_counter() - t_c < 0.2:
                d = poll(False)
            if d["state"] != COMMAND_RUN:
                raise RunAborted("running (command 1) refused: e-stop, stroke not written since power-up, or no curve")
            S["phase"] = "settle"
            # settled: the mean distance over SETTLE_HOLD_S within SETTLE_TOL_MM of r0 and the LinMot still (< 5 mm)
            t_c, win = time.perf_counter(), []
            while True:
                d = poll()
                now = time.perf_counter()
                if d["distance_mm"]:
                    win.append((now, d["distance_mm"], d["linmot_mm"]))
                win = [w for w in win if w[0] >= now - SETTLE_HOLD_S]
                if win and win[-1][0] - win[0][0] >= 0.9 * SETTLE_HOLD_S:
                    mean = sum(w[1] for w in win) / len(win)
                    lin = [w[2] for w in win]
                    if abs(mean - p["r0"]) < SETTLE_TOL_MM and max(lin) - min(lin) < 5.0:
                        break
                if now - t_c > SETTLE_TIMEOUT_S:
                    S["warnings"].append(f"not settled at {p['r0']:.0f} mm within {SETTLE_TIMEOUT_S:.0f} s")
                    break
                if self.end_test.is_set():
                    raise RunAborted("test stopped before it started")
            link.rec_start()
            S["t_rec"], S["recording"] = time.perf_counter(), True
            S["phase"] = "test"
            ended = False
            if p["type"] == "free":
                if isinstance(link, SimServo):          # the simulator's "person": a slow back-and-forth motion
                    link.set_target_motion(lambda t: 40.0 * math.sin(2 * math.pi * 0.25 * t) +
                                           15.0 * math.sin(2 * math.pi * 0.7 * t))
                S["event"], S["schedule"], S["since"] = 0, [[-1e9, p["r0"]]], 0.0
                ended = not wait(p["free_s"])
                if isinstance(link, SimServo):
                    link.set_target_motion(None)
            else:
                ended = not wait(PRE_S)
                if not ended and p["type"] == "step":
                    link.set_setpoint(p["r1"])
                    S["event"], S["schedule"], S["since"] = stamp(), [[-1e9, p["r0"]], [0.0, p["r1"]]], 0.0
                    ended = not wait(p["after_s"])
                elif not ended:
                    S["schedule"] = [[-1e9, p["r0"]]]
                    ended = self._ramp(link, p, S, poll, stamp)
            finish_recording()
            S["ended"] = "stopped" if ended else "done"
            S["phase"] = "back"
            link.set_command(COMMAND_STOP)
            self._way_back(link, poll, expect, S)
        except RunAborted as e:
            S["ended"] = "aborted"
            S["warnings"].append(str(e))
            self._safe_stop(link)
            try:
                if isinstance(link, SimServo):
                    link.set_target_motion(None)
                finish_recording()
            except Exception as e2:     # noqa: BLE001
                S["warnings"].append(f"recording not uploaded: {e2}")
        except Exception as e:          # noqa: BLE001
            S["ended"] = "error"
            S["warnings"].append(f"{type(e).__name__}: {e}")
            self._safe_stop(link)
        finally:
            self.busy = False
            self.stop_flag.clear()
            self.end_test.clear()
            emit(True)
        rec = np.array(S["rows"], dtype=float).reshape(-1, 5)
        self.run_done.emit({"ok": S["event"] is not None and len(rec) > 10, "params": p, "rec": rec,
                            "event_ms": S["event"], "schedule": S["schedule"], "ended": S["ended"],
                            "warnings": S["warnings"], "port": self.port})

    # ---------------------------------------------------------------- Operate: the servo runs until Stop
    def _run_operate(self, p):
        """Running mode with the gains in the firmware until Stop; the recorder is streamed into a CSV file (control
        node timing). Setpoint changes come through op_cmds; their recorder time from REG_REC_EVENT_MS."""
        link = self.link
        self.busy = True
        self.stop_flag.clear()
        self.end_test.clear()
        while not self.op_cmds.empty():
            self.op_cmds.get_nowait()
        res = {"operate": True, "file": p["csv"], "rows": 0, "warnings": [], "ended": "stopped"}
        f = None
        recording = False
        stream = RecStream(link)
        sched = [(-1e18, float(p["setpoint"]))]
        st = None

        def write(rows):
            out = []
            k = 0
            for r in rows:
                while k + 1 < len(sched) and sched[k + 1][0] <= r[0]:
                    k += 1
                sp = sched[k][1]
                e = r[1] - sp
                w.writerow([f"{r[0] / 1000:.3f}", f"{sp:.0f}", "" if not np.isfinite(r[1]) else f"{r[1]:.1f}",
                            "" if not np.isfinite(e) else f"{e:.1f}", f"{r[3]:.1f}", f"{r[4]:.0f}",
                            st.state if st else "", st.sensor_state if st else ""])
                out.append([r[0] / 1000, sp, r[1], r[3], r[4]])
            res["rows"] += len(out)
            if out:
                self.samples.emit(out)

        try:
            st = link.read_status()
            if st.state == STATE_ESTOP:
                raise RunAborted("emergency stop (SW1) active: release it first")
            try:
                self.emit_gains(link)
            except Exception:           # noqa: BLE001 - only shown
                pass
            link.set_setpoint(p["setpoint"])
            link.set_command(COMMAND_RUN)
            t_c = time.perf_counter()
            st = link.read_status()
            while st.state != COMMAND_RUN and time.perf_counter() - t_c < 0.3:
                time.sleep(0.02)
                st = link.read_status()
            if st.state != COMMAND_RUN:
                raise RunAborted("running refused by the control node: stroke not written since power-up (tick "
                                 "'Drive homed, target fixed'), no calibration curve, or e-stop")
            link.rec_start()
            t_rec, recording = time.perf_counter(), True
            Path(p["csv"]).parent.mkdir(parents=True, exist_ok=True)
            f = open(p["csv"], "w", newline="", encoding="utf-8")
            w = csv.writer(f)
            w.writerow(["t_s", "setpoint_mm", "distance_mm", "deviation_mm", "linmot_mm", "speed_cmd_mm_s", "state",
                        "sensor_state"])
            self.message.emit("op:info", f"Started at {p['setpoint']:.0f} mm")
            next_status = 0.0
            while True:
                if self.stop_flag.is_set():
                    link.set_command(COMMAND_STOP)
                    res["ended"] = "STOP"
                    break
                if self.end_test.is_set():
                    break
                while not self.op_cmds.empty():
                    kind, val = self.op_cmds.get_nowait()
                    if kind == "setpoint":
                        link.set_setpoint(val)
                        raw = link.rec_status()["event_ms"]
                        pc_ms = (time.perf_counter() - t_rec) * 1000
                        sched.append((raw + 65536 * round((pc_ms - raw) / 65536), float(val)))
                        self.message.emit("op:info", f"Setpoint {val:.0f} mm")
                rows, _ = stream.poll(max_windows=4)
                now = time.perf_counter()
                if now >= next_status:
                    next_status = now + 0.1
                    st = link.read_status()
                    self.status.emit(self._status_dict(st, 0.0))
                    if st.state != COMMAND_RUN:
                        raise RunAborted("emergency stop (SW1)" if st.state == STATE_ESTOP else
                                         f"the control node left running mode ({st.state_name})")
                write(rows)
                time.sleep(0.03)
        except RunAborted as e:
            res["ended"] = "aborted"
            res["warnings"].append(str(e))
            self._safe_stop(link)
        except Exception as e:          # noqa: BLE001
            res["ended"] = "error"
            res["warnings"].append(f"{type(e).__name__}: {e}")
            self._safe_stop(link)
        finally:
            try:
                if res["ended"] == "stopped":
                    link.set_command(COMMAND_STOP)
                if recording:
                    link.rec_stop()
                    for _ in range(50):
                        rows, _ = stream.poll(max_windows=8)
                        write(rows)
                        if stream.next >= stream.total:
                            break
                    if stream.lost:
                        res["warnings"].append(f"{stream.lost} samples were overwritten before they were read")
            except Exception as e:      # noqa: BLE001
                res["warnings"].append(f"{type(e).__name__}: {e}")
            if f:
                f.close()
            self.busy = False
            self.stop_flag.clear()
            self.end_test.clear()
            self.run_done.emit(res)

    def _return_home(self):
        """Back to 0 mm as after a test: command 0, open loop at -100 mm/s against the 0 mm limit, command 0."""
        link = self.link
        self.busy = True
        self.stop_flag.clear()
        S = {"warnings": []}

        def poll(check=True):
            d = link.read_fast()
            if self.stop_flag.is_set():
                link.set_command(COMMAND_STOP)
                raise RunAborted("STOP pressed")
            if check and d["state"] != expect[0]:
                raise RunAborted(f"left open-loop mode ({STATE_NAMES.get(d['state'], d['state'])})")
            time.sleep(0.02)
            return d
        expect = [COMMAND_OPEN_LOOP]
        try:
            link.set_command(COMMAND_STOP)
            self._way_back(link, poll, expect, S)
            d = link.read_fast()
            self.message.emit("op:info", f"Returned to {d['linmot_mm']:.1f} mm" + (": " + "; ".join(S["warnings"])
                                                                                    if S["warnings"] else ""))
        except Exception as e:          # noqa: BLE001
            self._safe_stop(link)
            self.message.emit("op:error", f"Return to start failed: {e}")
        finally:
            self.busy = False
            self.stop_flag.clear()

    def _ramp(self, link, p, S, poll, stamp):
        """r0 -> r1 at the target speed, hold, back to r0, hold; a write whenever the whole-mm value changes; t = 0 at
        the first write (recorder time from REG_REC_EVENT_MS), later writes by PC time. True if ended by the user."""
        r0, r1, v, hold = p["r0"], p["r1"], p["speed"], p["hold_s"]
        d = abs(r1 - r0) / v
        total = 2 * d + 2 * hold

        def r_at(t):
            if t < d:
                return r0 + (r1 - r0) * t / d
            if t < d + hold:
                return r1
            if t < 2 * d + hold:
                return r1 + (r0 - r1) * (t - d - hold) / d
            return r0
        t_start, last = time.perf_counter(), None
        while True:
            if self.end_test.is_set():
                return True
            t = time.perf_counter() - t_start
            if t > total:
                return False
            r = int(round(r_at(t)))
            if r != last:
                tw = time.perf_counter()
                link.set_setpoint(r)
                if last is None:
                    S["event"], S["since"] = stamp(), 0.0
                    t_start = tw
                S["schedule"].append([round(tw - t_start, 4), r])
                last = r
            poll()

    def _way_back(self, link, poll, expect, S):
        """Command 0, open loop at -100 mm/s: the 0 mm limit brakes the LinMot to exactly 0.0 mm; then stop."""
        link.set_command(COMMAND_OPEN_LOOP)
        expect[0] = COMMAND_OPEN_LOOP
        t_c = time.perf_counter()
        d = poll(False)
        while d["state"] != STATE_OPEN_LOOP and time.perf_counter() - t_c < 0.2:
            d = poll(False)
        if d["state"] != STATE_OPEN_LOOP:
            S["warnings"].append("way back: open-loop mode refused; the LinMot stays where it is")
            return
        link.set_test_speed(-100)
        t_end, prev = time.perf_counter() + 5.0, None
        while time.perf_counter() < t_end:
            d = poll()
            if d["linmot_mm"] <= 0.1 and prev is not None and abs(d["linmot_mm"] - prev) < 0.05:
                break
            prev = d["linmot_mm"]
        link.set_test_speed(0)
        link.set_command(COMMAND_STOP)
        expect[0] = COMMAND_STOP


# ====================================================================================== Operate: measuring the targets
DIALOG_STYLE = "QDialog { background: #ffffff; }"   # light like the window, also under a dark Windows theme
MEASURE_TARGET_MM = (520.0, 665.0)  # the target's distance with the slider at 0 mm: 450 and 500 mm within reach
                                    # (450 mm needs <= 450 + K x (stroke - 8 mm) = 668 mm)
MEASURE_PLAN = [(0.0, 500.0), (13.0, 450.0), (17.0, 500.0), (21.0, None)]   # (s from the start, setpoint; None: stop)
MEASURE_SETTLE_S = 3.0              # P5 from here to the first step: the servo holds 500 mm, the target still
MODEL_KEYS = ("lag30_mm", "lag100_mm", "pm_deg", "pm_worst_deg", "amp_peak")   # P4, P6: from the gains


def step_from_travel(a, k, K):
    """P1-P3 of the setpoint change at row k of a (t, r, y, LinMot, u) over its next 3 s: the distance is the reading
    before the step minus K × the own travel since (exact for a fixed target, no sensor noise). Rated against where
    the distance comes to rest (the last 0.5 s), not the setpoint: the slider stops anywhere inside its deadband
    (3-3.7 mm at 450-500 mm), and that offset is P5's steady error, not an overshoot or a missing settling."""
    t, ts = a[:, 0], a[k, 0]
    r0, r1 = a[k - 1, 1], a[k, 1]
    before = a[(t >= ts - 0.5) & (t < ts) & np.isfinite(a[:, 2]), 2]
    w = (t >= ts - 0.2) & (t <= ts + 3.0)
    y0 = float(np.median(before)) if len(before) else r0
    y = y0 - K * (a[w, 3] - a[k, 3])
    y_end = float(np.mean(y[t[w] >= ts + 2.5]))
    band = max(0.05 * abs(r1 - r0), 3.0 * float(np.std(before))) if len(before) > 5 else None   # P3's band
    return pm.step_metrics(t[w] - ts, y, y0, y_end, band=band)


def measure_results(a, K):
    """The measured targets of a Measure session: P5 over the hold before the first step, P1-P3 the worse of the two
    steps."""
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


class ControllerDialog(QtWidgets.QDialog):
    """The controller in the firmware: Kalman predictor or plain PID, Kp, Ti, Td, and σA for the predictor.
    OK sends what was edited (only while stopped)."""

    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.setWindowTitle("Controller")
        self.setStyleSheet(DIALOG_STYLE)
        self.setMinimumWidth(360)
        g0 = win.fw_gains or {}
        v = QtWidgets.QVBoxLayout(self)
        v.setSpacing(10)
        form = QtWidgets.QFormLayout()
        form.setHorizontalSpacing(14)
        self.kind = QtWidgets.QComboBox()
        self.kind.addItem("Kalman predictor", 1)
        self.kind.addItem("PID", 0)
        self.kind.addItem("PID + shaping (comparison)", 2)
        self.kind.addItem("PID + shaping + Kalman estimate (comparison)", 3)
        self.kind.addItem("PID + shaping + Kalman + Smith (comparison)", 4)
        self.kind.addItem("PID + shaping + low-pass + Smith (comparison)", 5)
        self.kind.addItem("Kalman predictor without the setpoint profile (comparison)", 6)
        self.kind.addItem("Kalman + Smith + profile, no prediction (comparison)", 7)
        self.kind.addItem("Kalman predictor without Smith (comparison)", 8)
        self.kind.addItem("Kalman predictor with the braking curve (comparison)", 9)
        self.kind.setCurrentIndex(max(0, self.kind.findData(g0.get("controller", 1))))
        self.kind.setToolTip("Kalman predictor: the PID works on the distance predicted over the dead time, with the "
                             "target's speed fed forward. PID: on the reading alone.")
        form.addRow("Controller", self.kind)
        self.kp = dspin(0.0, 50.0, g0.get("Kp", 6.0), 0.1, 3)
        self.ti = dspin(0.0, 10.0, g0.get("Ti", 0.0), 0.01, 3)
        self.td = dspin(0.0, 500.0, 1000.0 * g0.get("Td", 0.0), 1.0, 1)
        self.sig = dspin(10.0, 5000.0, g0.get("sigma_a", 300.0), 50.0, 0)
        for w, name, tip in ((self.kp, "Kp [1/s]", "proportional gain"), (self.ti, "Ti [s]", "integral time; 0 = no I"),
                             (self.td, "Td [ms]", "derivative time; 0 = no D (filter Tf 50 ms)"),
                             (self.sig, "σA [mm/s²]", "Kalman: how suddenly the hand may move; larger follows faster "
                                                      "but jitters more")):
            w.setToolTip(tip)
            form.addRow(name, w)
        self.sig_label = form.labelForField(self.sig)
        v.addLayout(form)
        self.note = muted("")
        self.note.setWordWrap(True)
        v.addWidget(self.note)
        row = QtWidgets.QHBoxLayout()
        row.addStretch(1)
        cancel = QtWidgets.QPushButton("Cancel")
        cancel.clicked.connect(self.reject)
        self.ok = QtWidgets.QPushButton("OK")
        self.ok.setObjectName("primary")
        self.ok.clicked.connect(self._ok)
        row.addWidget(cancel)
        row.addWidget(self.ok)
        v.addLayout(row)
        self.kind.currentIndexChanged.connect(self._kind_changed)
        self._kind_changed()
        if not g0:
            self.note.setText("The gains in the firmware have not been read yet: OK sends these values.")
        if win.op_running or win.running or not win.connected_port:
            self.ok.setEnabled(False)
            self.note.setText("Stop the servo to change the controller." if win.connected_port else
                              "The control node is not connected.")

    def _kind_changed(self, *_):
        kalman = self.kind.currentData() in (1, 3, 4, 6, 7, 8, 9)
        self.sig.setVisible(kalman)
        self.sig_label.setVisible(kalman)
        self.adjustSize()

    def gains(self):
        return {"Kp": float(self.kp.value()), "Ti": float(self.ti.value()), "Td": self.td.value() / 1000.0,
                "controller": int(self.kind.currentData()), "sigma_a": float(self.sig.value())}

    def _ok(self):
        g, g0 = self.gains(), self.win.fw_gains or {}
        same = g0 and all(abs(g[k] - g0.get(k, -1)) < 1e-6 for k in ("Kp", "Ti", "Td", "controller")) and \
            (g["controller"] != 1 or abs(g["sigma_a"] - g0.get("sigma_a", -1)) < 1e-3)
        if not same:
            self.win.link.request("write_gains", g)
        self.accept()


class MeasureDialog(QtWidgets.QDialog):
    """Measure: place the target (Measure only while it is within reach), then about 20 s with the target still."""

    def __init__(self, win):
        super().__init__(win)
        self.win = win
        lo, hi = MEASURE_TARGET_MM
        self.setWindowTitle("Measure the targets")
        self.setStyleSheet(DIALOG_STYLE)
        self.setMinimumWidth(400)
        v = QtWidgets.QVBoxLayout(self)
        v.setSpacing(10)
        self.title = QtWidgets.QLabel(f"Place the target {lo:.0f}-{hi:.0f} mm from the sensor")
        self.title.setObjectName("sectionTitle")
        self.title.setToolTip("Measured with the slider at 0 mm, so that the servo can reach 450 and 500 mm. The servo "
                              "then holds 500 mm for 10 s and steps to 450 mm and back.")
        self.live = QtWidgets.QLabel()
        self.live.setObjectName("bigValue")
        self.live.setTextFormat(Qt.RichText)
        v.addWidget(self.title)
        v.addWidget(self.live)
        row = QtWidgets.QHBoxLayout()
        row.addStretch(1)
        self.btn_cancel = QtWidgets.QPushButton("Cancel")
        self.btn_cancel.clicked.connect(self.reject)
        self.btn_go = QtWidgets.QPushButton("Measure")
        self.btn_go.setObjectName("primary")
        self.btn_go.clicked.connect(self._go)
        row.addWidget(self.btn_cancel)
        row.addWidget(self.btn_go)
        v.addLayout(row)
        self.measuring = False
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(200)
        self._tick()

    def _tick(self):
        lo, hi = MEASURE_TARGET_MM
        if self.measuring:
            p = self.win.measure_progress()
            if p is not None:
                self.live.setText(f"Measuring… {p[0]:.0f} of {p[1]:.0f} s")
            return
        rc = self.win.reach() if self.win.connected_port else None
        if rc is None:
            self.live.setText(f"<span style='color:{MUTED}'>Target: no distance</span>")
            self.btn_go.setEnabled(False)
            return
        ok = lo <= rc["home_mm"] <= hi
        self.live.setText(f"Target: <span style='color:{OK if ok else DANGER}'>{rc['home_mm']:.0f} mm</span>")
        self.btn_go.setEnabled(ok)

    def _go(self):
        if self.measuring is None:                  # after an error: Close
            self.accept()
            return
        if not self.win._measure_start():
            self.title.setText("The servo did not start: see the banner in the Servo card.")
            return
        self.measuring = True
        self.title.setText("Keep the target still")
        self.btn_go.setEnabled(False)
        self._tick()

    def reject(self):
        if self.measuring:                          # Cancel or the window's close button while measuring
            self.win._measure_cancel()
        super().reject()

    def finished_run(self, err):
        """Called by the window when the sequence has ended."""
        if err is None:
            self.accept()
            return
        self.measuring = None
        self.title.setText(f"Not measured: {err}")
        self.live.setText("")
        self.btn_go.setText("Close")
        self.btn_go.setEnabled(True)
        self.btn_cancel.setVisible(False)


# ====================================================================================== widgets
def card(title):
    f = QtWidgets.QFrame()
    f.setObjectName("card")
    lay = QtWidgets.QVBoxLayout(f)
    lay.setContentsMargins(12, 10, 12, 12)
    lay.setSpacing(7)
    t = QtWidgets.QLabel(title)
    t.setObjectName("stepTitle")
    lay.addWidget(t)
    return f, lay


def dspin(lo, hi, val, step, decimals, special=None):
    w = QtWidgets.QDoubleSpinBox()
    w.setRange(lo, hi)
    w.setDecimals(decimals)
    w.setValue(val)
    w.setSingleStep(step)
    if special:
        w.setSpecialValueText(special)
    w.setMinimumWidth(70)
    return w


# ====================================================================================== main window
class MainWindow(QtWidgets.QMainWindow):
    gui_call = Signal(object)

    def __init__(self, api_port=API_PORT, auto_sim=False):
        super().__init__()
        self.setWindowTitle("ELE340 servo")
        self.model = Model()
        self.runs = {}
        self.selected = None
        self.overlay_ids = []
        self.live = None
        self.live_status = {}
        self.dist_hist = collections.deque()    # (time, distance, LinMot) of the last seconds, for the mean
        self.reach_blocked = None
        self.connected_port = None
        self.stroke_written = None
        self.running = False
        self.log = []
        self.cur_margins = None
        self.show_opts = {"measured": True, "setpoint": True, "simulation": True, "speed": True}
        self.screen = "operate"
        self.op_running = False
        self.op_buf = collections.deque(maxlen=4000)
        self.op_reach_since, self.op_reach_side = None, None
        self.op_warn_text = None
        self.op_last = None
        self.op_session_file = None
        self.op_results, self.op_results_when = None, None
        self.fw_gains = None                    # the controller in the firmware, read on connect
        self.fw_margins = None                  # margins and P4 lags of the gains in the firmware
        self.measure, self.measure_dlg, self.measure_result = None, None, None
        self.measure_timer = QtCore.QTimer(self)
        self.measure_timer.timeout.connect(self._measure_tick)
        self.connecting, self.connect_error = None, None

        self.link = PidLink()
        self.link.status.connect(self._on_status)
        self.link.connected.connect(self._on_connected)
        self.link.disconnected.connect(self._on_disconnected)
        self.link.failed.connect(self._on_connect_failed)
        self.link.progress.connect(self._on_progress)
        self.link.samples.connect(self._on_samples)
        self.link.run_done.connect(self._on_run_done)
        self.link.message.connect(self._message)
        self.link.stroke_done.connect(self._on_stroke_done)
        self.link.start()
        self.gui_call.connect(lambda fn: fn(), Qt.QueuedConnection)

        self._build()
        self._load_today()
        i = self.preset.findData("A")
        if i >= 0:
            self.preset.setCurrentIndex(i)
        self._update_margins()
        self._type_changed()
        self._redraw()

        self.api = ToolServer(api_port)
        self._register_tools()
        try:
            self.api.start()
            self.api_port = api_port
            self.statusBar().showMessage(f"Tool API on http://127.0.0.1:{api_port}")
        except OSError as e:
            self.api_port = None
            self._message("warn", f"Tool API not started on port {api_port}: {e}")
        if auto_sim:
            self.connecting = SIMULATOR
            self.link.request("connect", SIMULATOR)
        else:                                   # the control node's USB-serial adapter: connect whenever it is there
            self.port_timer = QtCore.QTimer(self)
            self.port_timer.timeout.connect(self._auto_connect)
            self.port_timer.start(1500)
            self._auto_connect()

    # ---------------------------------------------------------------- layout
    def _build(self):
        root = QtWidgets.QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        outer = QtWidgets.QVBoxLayout(root)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        outer.addWidget(self._build_topbar())
        split = QtWidgets.QSplitter(Qt.Horizontal)
        split.setHandleWidth(5)
        split.setChildrenCollapsible(False)
        split.addWidget(self._build_left())
        split.addWidget(self._build_center())
        split.addWidget(self._build_right())
        split.setStretchFactor(1, 1)
        split.setSizes([260, 700, 330])
        wrap = QtWidgets.QWidget()
        wl = QtWidgets.QVBoxLayout(wrap)
        wl.setContentsMargins(6, 6, 6, 6)
        wl.addWidget(split)
        self.pages = QtWidgets.QStackedWidget()
        self.pages.addWidget(self._build_operate())
        self.pages.addWidget(wrap)
        outer.addWidget(self.pages, 1)
        self._set_screen("operate")
        self.setStatusBar(QtWidgets.QStatusBar())

    def _build_topbar(self):
        bar = QtWidgets.QFrame()
        bar.setObjectName("topbar")
        v = QtWidgets.QVBoxLayout(bar)
        v.setContentsMargins(12, 6, 12, 6)
        v.setSpacing(5)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        t = QtWidgets.QLabel("ELE340 servo")
        t.setObjectName("appTitle")
        row.addWidget(t)
        self.mode_btns = {}
        for key, text, tip in [("operate", "Operate", "Run the servo: desired distance, Start/Stop, live view, log"),
                               ("tuning", "Tuning", "Controller gains, margins, test runs and their metrics")]:
            b = QtWidgets.QPushButton(text)
            b.setObjectName("modeBtn")
            b.setCheckable(True)
            b.setToolTip(tip)
            b.clicked.connect(lambda _=False, k=key: self._set_screen(k))
            row.addWidget(b)
            self.mode_btns[key] = b
        row.addSpacing(8)
        self.badges = {}
        for key, title in [("link", "Control node"), ("state", "State"), ("distance", "Distance"),
                           ("linmot", "LinMot")]:
            b = QtWidgets.QLabel(f"{title}  –")
            b.setObjectName("badge")
            b.setTextFormat(Qt.RichText)
            self.badges[key] = (b, title)
            row.addWidget(b)
        row.addStretch(1)
        v.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(QtWidgets.QLabel("Stroke [mm]"))
        self.sp_stroke = QtWidgets.QSpinBox()
        self.sp_stroke.setRange(50, 1000)
        self.sp_stroke.setValue(STROKE_DEFAULT)
        self.sp_stroke.setSingleStep(5)
        self.sp_stroke.valueChanged.connect(self._update_reach)
        row.addWidget(self.sp_stroke)
        self.cb_homed = QtWidgets.QCheckBox("Drive homed, target fixed")
        self.cb_homed.setToolTip("Press Home on the drive and fix the target first. Ticking writes the stroke: the "
                                 "LinMot's position becomes the zero, soft limits 0 to stroke − 5 mm.")
        self.cb_homed.toggled.connect(self._homed_toggled)
        row.addWidget(self.cb_homed)
        row.addSpacing(12)
        self.reach_label = QtWidgets.QLabel("Reachable setpoints: –")
        self.reach_label.setTextFormat(Qt.RichText)
        row.addWidget(self.reach_label)
        row.addStretch(1)
        v.addLayout(row)
        return bar

    def _build_left(self):
        panel = QtWidgets.QFrame()
        panel.setObjectName("panel")
        panel.setMinimumWidth(210)
        lay = QtWidgets.QVBoxLayout(panel)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(6)
        h = QtWidgets.QLabel("Runs")
        h.setObjectName("sectionTitle")
        h.setToolTip("Click a run to see it; tick runs to overlay them.")
        lay.addWidget(h)
        self.run_list = QtWidgets.QListWidget()
        self.run_list.setWordWrap(True)
        self.run_list.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.run_list.itemSelectionChanged.connect(self._list_selection)
        self.run_list.itemChanged.connect(self._list_checked)
        lay.addWidget(self.run_list, 1)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(4)
        for text, fn, tip in [("Open…", self._open_clicked, "Load run files"),
                              ("Remove", self._remove_clicked, "Remove from the list (the file stays)"),
                              ("CSV…", self._export_table_clicked, "Export the comparison table")]:
            b = QtWidgets.QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(fn)
            row.addWidget(b)
        lay.addLayout(row)
        return panel

    def _build_center(self):
        panel = QtWidgets.QFrame()
        panel.setObjectName("panel")
        panel.setMinimumWidth(480)
        lay = QtWidgets.QVBoxLayout(panel)
        lay.setContentsMargins(8, 8, 8, 8)
        self.tabs = QtWidgets.QTabWidget()
        lay.addWidget(self.tabs)
        # plots
        pw = QtWidgets.QWidget()
        pl = QtWidgets.QVBoxLayout(pw)
        pl.setContentsMargins(0, 4, 0, 0)
        pl.setSpacing(4)
        head = QtWidgets.QHBoxLayout()
        self.plot_title = QtWidgets.QLabel("No run yet")
        self.plot_title.setObjectName("sectionTitle")
        self.plot_title.setMinimumWidth(60)
        head.addWidget(self.plot_title, 1)
        self.show_boxes = {}
        for key, title in [("measured", "Measured"), ("setpoint", "Setpoint"), ("simulation", "Simulation"),
                           ("speed", "Speed")]:
            cb = QtWidgets.QCheckBox(title)
            cb.setChecked(self.show_opts[key])
            cb.toggled.connect(lambda on, k=key: self._show_toggled(k, on))
            self.show_boxes[key] = cb
            head.addWidget(cb)
        b = QtWidgets.QPushButton("PNG…")
        b.setToolTip("Save the plots as PNG")
        b.clicked.connect(self._export_plot_clicked)
        head.addWidget(b)
        pl.addLayout(head)
        pg.setConfigOptions(antialias=True, background="w", foreground="#374151")
        self.plots = QtWidgets.QSplitter(Qt.Vertical)
        self.p_dist, self.p_speed, self.p_err = pg.PlotWidget(), pg.PlotWidget(), pg.PlotWidget()
        for p, ylab in [(self.p_dist, "distance [mm]"), (self.p_speed, "speed [mm/s]"), (self.p_err, "e = y − r [mm]")]:
            p.showGrid(x=True, y=True, alpha=0.15)
            p.setLabel("left", ylab)
            p.setLabel("bottom", "t [s] (0 = step or ramp start)")
            p.getAxis("left").setWidth(52)
            self.plots.addWidget(p)
        self.p_speed.setXLink(self.p_dist)
        self.p_err.setXLink(self.p_dist)
        self.plots.setSizes([420, 200, 200])
        pl.addWidget(self.plots, 1)
        kw = dict(labelTextSize="8pt", brush=pg.mkBrush(255, 255, 255, 215), pen=pg.mkPen("#e3e7ee"))
        self.legends = [self.p_dist.addLegend(offset=(-8, 8), **kw), self.p_speed.addLegend(offset=(-8, 8), **kw),
                        self.p_err.addLegend(offset=(-8, 8), **kw)]
        for lg in self.legends[1:]:
            lg.setColumnCount(2)
        self.tabs.addTab(pw, "Plots")
        # metrics
        mw = QtWidgets.QWidget()
        ml = QtWidgets.QVBoxLayout(mw)
        ml.setContentsMargins(0, 6, 0, 0)
        self.met_title = QtWidgets.QLabel("Select a run")
        self.met_title.setObjectName("sectionTitle")
        ml.addWidget(self.met_title)
        self.met_table = QtWidgets.QTableWidget(0, 5)
        self.met_table.setHorizontalHeaderLabels(["", "measured", "target", "", "simulated"])
        self.met_table.verticalHeader().setVisible(False)
        self.met_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.met_table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        hh = self.met_table.horizontalHeader()
        hh.setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(0, QtWidgets.QHeaderView.Stretch)
        ml.addWidget(self.met_table, 1)
        self.met_warn = muted("")
        ml.addWidget(self.met_warn)
        self.tabs.addTab(mw, "Metrics")
        # comparison
        tw = QtWidgets.QWidget()
        tl = QtWidgets.QVBoxLayout(tw)
        tl.setContentsMargins(0, 6, 0, 0)
        self.table = QtWidgets.QTableWidget(0, 0)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.table.setToolTip("Measured / simulated; PM at the design and the pessimistic dead time; times in ms.")
        tl.addWidget(self.table, 1)
        self.tabs.addTab(tw, "Comparison")
        return panel

    def _build_right(self):
        holder = QtWidgets.QWidget()
        holder.setObjectName("root")
        holder.setMinimumWidth(300)
        lay = QtWidgets.QVBoxLayout(holder)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(6)

        # controller
        c, cl = card("Controller")
        self.preset = QtWidgets.QComboBox()
        self.preset.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.preset.setMinimumContentsLength(18)
        self.preset.addItem("Custom")
        for k, v in self.model.variants.items():
            self.preset.addItem(f"{k}: {short_name(v['name'])}", k)
            self.preset.setItemData(self.preset.count() - 1, v["name"], Qt.ToolTipRole)
        self.preset.currentIndexChanged.connect(self._preset_chosen)
        cl.addWidget(self.preset)
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(2)
        self.sp_kp = dspin(0.0, 50.0, 7.38, 0.1, 3)
        self.sp_ti = dspin(0.0, 10.0, 0.533, 0.01, 3)
        self.sp_td = dspin(0.0, 500.0, 0.0, 1.0, 1)
        for i, (name, w, tip) in enumerate([("Kp [1/s]", self.sp_kp, "proportional gain"),
                                            ("Ti [s]", self.sp_ti, "integral time; 0 = no I"),
                                            ("Td [ms]", self.sp_td, "derivative time; 0 = no D (filter Tf 50 ms)")]):
            lbl = muted(name)
            lbl.setToolTip(tip)
            w.setToolTip(tip)
            grid.addWidget(lbl, 0, i)
            grid.addWidget(w, 1, i)
            w.valueChanged.connect(self._gains_edited)
        self.cb_pred = QtWidgets.QCheckBox("Kalman")
        self.cb_pred.setToolTip("Controller 1: the PID works on a predicted distance (target estimate from the reading "
                                "plus the own motion, extrapolated over the dead time) with the target's speed as "
                                "feed-forward")
        self.cb_pred.toggled.connect(self._gains_edited)
        grid.addWidget(muted("predictor"), 0, 3)
        grid.addWidget(self.cb_pred, 1, 3)
        self.sp_sigma = dspin(10, 5000, 300, 50, 0)
        tip = ("Kalman: how suddenly the hand may move — larger = follows faster but jitters more; smaller = calmer "
               "but lags")
        self.sp_sigma.setToolTip(tip)
        self.lbl_sigma = muted("σA [mm/s²]")
        self.lbl_sigma.setToolTip(tip)
        self.sp_sigma.valueChanged.connect(self._gains_edited)
        grid.addWidget(self.lbl_sigma, 2, 0)
        grid.addWidget(self.sp_sigma, 2, 1)
        self.cb_pred.toggled.connect(lambda on: (self.lbl_sigma.setVisible(on), self.sp_sigma.setVisible(on)))
        self.lbl_sigma.setVisible(False)
        self.sp_sigma.setVisible(False)
        cl.addLayout(grid)
        mg = QtWidgets.QGridLayout()
        mg.setHorizontalSpacing(8)
        mg.setVerticalSpacing(2)
        self.m_labels = {}
        p6 = [t for t in pm.TARGETS if t["test"] == "model"]
        for i, t in enumerate(p6):
            name = QtWidgets.QLabel({"lag30_mm": "P4 lag at 30 mm/s (sim)", "lag100_mm": "P4 lag at 100 mm/s (sim)"}
                                    .get(t["key"], ""))
            self.m_names = getattr(self, "m_names", {})
            self.m_names[t["key"]] = name
            name.setToolTip(t["tip"])
            val, mark = QtWidgets.QLabel("–"), QtWidgets.QLabel("")
            val.setStyleSheet("font-weight: 600;")
            mg.addWidget(name, i, 0)
            mg.addWidget(val, i, 1)
            mg.addWidget(muted(f"({pm.limit_text(t)})"), i, 2)
            mg.addWidget(mark, i, 3)
            self.m_labels[t["key"]] = (val, mark)
        mg.setColumnStretch(0, 1)
        cl.addLayout(mg)
        self.m_more = muted("")
        cl.addWidget(self.m_more)
        src = f"data/model/{self.model.path.parent.name}/variants.json" if self.model.path else "built-in defaults"
        c.setToolTip(f"Margins of L(s) = C(s) K e^(−τs)/s with K = {self.model.K:.3f} and the design dead time "
                     f"τ = {1000 * self.model.tau_design:.1f} ms (mean + 1σ + Ts/2) and at the largest "
                     f"τ = {1000 * self.model.tau_worst:.0f} ms (largest raw τ measured + Ts/2). From {src}. "
                     "Green ≥ 45°, orange 30–45°, red < 30°.")
        lay.addWidget(c)

        # test (one card: what, how long, run/stop, progress)
        c, tl = card("Test")
        self.test_type = QtWidgets.QComboBox()
        for k, v in TYPES.items():
            self.test_type.addItem(v, k)
        self.test_type.setItemData(1, "Setpoint ramp r₀ → r₁, hold, back: setpoint tracking (the predictor feeds the "
                                      "setpoint's speed forward, so this is not the lag behind a moving target, P4)",
                                   Qt.ToolTipRole)
        self.test_type.setItemText(2, "Free run (Controller card gains)")
        self.test_type.setItemData(2, "With the gains of the Controller card; the person moves the target by hand "
                                      "(never closer than 30 cm)", Qt.ToolTipRole)
        self.test_type.currentIndexChanged.connect(self._type_changed)
        tl.addWidget(self.test_type)
        self.form = QtWidgets.QFormLayout()
        self.form.setHorizontalSpacing(8)
        self.form.setVerticalSpacing(4)
        self.sp_r0 = dspin(300, 1000, 700, 5, 0)
        self.sp_r1 = dspin(300, 1000, 650, 5, 0)
        self.sp_v = dspin(10, 200, 100, 10, 0)
        self.sp_after = dspin(1, 600, 5, 1, 0)
        self.sp_hold = dspin(0.5, 60, 1, 0.5, 1)
        self.sp_free = dspin(0, 3600, 20, 5, 0, special="until Stop")
        self.rows = {}
        for key, label, w in [("r0", "From r₀ [mm]", self.sp_r0), ("r1", "To r₁ [mm]", self.sp_r1),
                              ("v", "Target speed [mm/s]", self.sp_v), ("after", "After the step [s]", self.sp_after),
                              ("hold", "Hold at each end [s]", self.sp_hold), ("free", "Duration [s]", self.sp_free)]:
            lbl = QtWidgets.QLabel(label)
            self.form.addRow(lbl, w)
            self.rows[key] = (lbl, w)
            w.valueChanged.connect(self._test_edited)
        self.sp_free.setToolTip("0 = until Stop test")
        self.sp_v.setToolTip("Speed of the moving setpoint")
        tl.addLayout(self.form)
        self.test_check = QtWidgets.QLabel("")
        self.test_check.setWordWrap(True)
        self.test_check.setTextFormat(Qt.RichText)
        tl.addWidget(self.test_check)
        self.btn_run = QtWidgets.QPushButton("▶  Run test")
        self.btn_run.setObjectName("primary")
        self.btn_run.clicked.connect(self._run_clicked)
        tl.addWidget(self.btn_run)
        self.run_bar = QtWidgets.QProgressBar()
        self.run_bar.setRange(0, 1000)
        self.run_bar.setTextVisible(False)
        self.run_bar.setFixedHeight(6)
        tl.addWidget(self.run_bar)
        self.run_phase = muted("Idle")
        tl.addWidget(self.run_phase)
        lay.addWidget(c)
        lay.addStretch(1)
        return holder

    # ---------------------------------------------------------------- Operate screen
    def _build_operate(self):
        page = QtWidgets.QWidget()
        page.setObjectName("root")
        h = QtWidgets.QHBoxLayout(page)
        h.setContentsMargins(6, 6, 6, 6)
        h.setSpacing(6)
        left = QtWidgets.QWidget()
        left.setFixedWidth(320)
        lv = QtWidgets.QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.setSpacing(6)
        c, cl = card("Servo")
        form = QtWidgets.QFormLayout()
        self.op_sp = dspin(300, 1000, 700, 5, 0)
        self.op_sp.setToolTip("Setpoint 300-1000 mm; a change while running is sent at once")
        self.op_sp.valueChanged.connect(self._op_setpoint_changed)
        form.addRow("Desired distance [mm]", self.op_sp)
        cl.addLayout(form)
        self.op_btn = QtWidgets.QPushButton("▶  Start")
        self.op_btn.setObjectName("primary")
        self.op_btn.setMinimumHeight(40)
        self.op_btn.clicked.connect(self._op_start_stop)
        cl.addWidget(self.op_btn)
        row = QtWidgets.QHBoxLayout()
        self.op_ctrl = QtWidgets.QPushButton("Controller")
        self.op_ctrl.setToolTip("The controller in the firmware (also set by Tuning tests)")
        self.op_ctrl.clicked.connect(lambda: ControllerDialog(self).exec())
        row.addWidget(self.op_ctrl)
        row.addStretch(1)
        self.op_home = QtWidgets.QPushButton("Return to start")
        self.op_home.setToolTip("Drive the LinMot back to 0 mm (open loop, -100 mm/s)")
        self.op_home.clicked.connect(self._op_home)
        row.addWidget(self.op_home)
        cl.addLayout(row)
        self.op_banner = QtWidgets.QLabel()
        self.op_banner.setObjectName("banner")
        self.op_banner.setWordWrap(True)
        self.op_banner.setVisible(False)
        cl.addWidget(self.op_banner)
        lv.addWidget(c)
        c, cl = card("Targets")
        g = QtWidgets.QGridLayout()
        g.setHorizontalSpacing(8)
        g.setVerticalSpacing(3)
        for j, head in enumerate(("target", "limit", "measured")):
            g.addWidget(muted(head), 0, j, Qt.AlignRight if j else Qt.AlignLeft)
        self.op_t = {}
        tk = {t["key"]: t for t in pm.TARGETS}
        lines = [("rise_s", "P1 rise time", "the slower of the two steps"),
                 ("overshoot_mm", "P2 overshoot", "the larger of the two steps"),
                 ("settle_s", "P3 settling", "the slower of the two steps"),
                 ("lag30_mm", "P4 lag at 30 mm/s", "model: simulation of the gains in the firmware"),
                 ("lag100_mm", "P4 lag at 100 mm/s", "model: simulation of the gains in the firmware"),
                 ("sse_mm", "P5 steady error", "10 s at 500 mm, target still"),
                 ("std_u_mm_s", "P5 speed jitter", "10 s at 500 mm, target still"),
                 ("pm_deg", "P6 PM, design delay", "model: margins of the gains in the firmware"),
                 ("pm_worst_deg", "P6 PM, largest delay", "model: margins of the gains in the firmware"),
                 ("amp_peak", "P6 target amplification", "model: the gains in the firmware")]
        for i, (k, name, how) in enumerate(lines, start=1):
            tip = f"{tk[k]['tip']}. Here: {how}"
            a = QtWidgets.QLabel(name)
            v = QtWidgets.QLabel("–")
            v.setStyleSheet("font-weight: 600;")
            v.setTextFormat(Qt.RichText)
            v.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            lm = muted(pm.limit_text(tk[k]))
            lm.setWordWrap(False)
            for wdg in (a, v, lm):                      # never squeezed below one text line
                wdg.setToolTip(tip)
                wdg.setMinimumHeight(wdg.fontMetrics().height() + 4)
            g.addWidget(a, i, 0)
            g.addWidget(lm, i, 1, Qt.AlignRight)
            g.addWidget(v, i, 2)
            self.op_t[k] = v
        g.setColumnStretch(2, 1)
        cl.addLayout(g)
        self.op_measured = muted("Not measured yet")
        self.op_measured.setWordWrap(True)
        cl.addWidget(self.op_measured)
        self.op_measure_btn = QtWidgets.QPushButton("Measure")
        self.op_measure_btn.setObjectName("primary")
        self.op_measure_btn.setMinimumHeight(34)
        self.op_measure_btn.setToolTip("Guided measurement of P1-P6: place the target, then the servo holds 500 mm "
                                       "for 10 s and steps to 450 mm and back (about 20 s)")
        self.op_measure_btn.clicked.connect(self._measure_clicked)
        cl.addWidget(self.op_measure_btn)
        lv.addWidget(c)
        lv.addStretch(1)
        left_scroll = QtWidgets.QScrollArea()          # small screens: scroll instead of squeezing the text
        left_scroll.setWidget(left)
        left_scroll.setWidgetResizable(True)
        left_scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        left_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left_scroll.setFixedWidth(320 + 14)            # the column's width plus a vertical scroll bar
        left_scroll.setStyleSheet("QScrollArea { background: transparent; }")
        left_scroll.viewport().setAutoFillBackground(False)
        left.setAutoFillBackground(False)
        h.addWidget(left_scroll)
        plots = QtWidgets.QFrame()
        plots.setObjectName("panel")
        pl = QtWidgets.QVBoxLayout(plots)
        pl.setContentsMargins(6, 6, 6, 6)
        self.op_plot = QtWidgets.QSplitter(Qt.Vertical)
        self.op_pd, self.op_pu = pg.PlotWidget(), pg.PlotWidget()
        for p, lab in [(self.op_pd, "distance [mm]"), (self.op_pu, "speed command [mm/s]")]:
            p.showGrid(x=True, y=True, alpha=0.15)
            p.setLabel("left", lab)
            p.getAxis("left").setWidth(52)
            self.op_plot.addWidget(p)
        self.op_pu.setLabel("bottom", "t [s] (control node time)")
        self.op_pu.setYRange(-1.1 * MAX_SPEED_MM_S, 1.1 * MAX_SPEED_MM_S)   # the firmware's speed limit
        self.op_pu.getAxis("left").setTicks([[(v, str(v)) for v in (-int(MAX_SPEED_MM_S), 0, int(MAX_SPEED_MM_S))]])
        self.op_pu.setXLink(self.op_pd)
        self.op_plot.setSizes([500, 220])
        kw = dict(labelTextSize="8pt", brush=pg.mkBrush(255, 255, 255, 215), pen=pg.mkPen("#e3e7ee"))
        self.op_pd.addLegend(offset=(-8, 8), **kw)
        self.op_curves = {"r": self.op_pd.plot([], [], pen=pg.mkPen("#111827", width=1.4, style=Qt.DashLine),
                                               name="desired"),
                          "y": self.op_pd.plot([], [], pen=pg.mkPen(ACCENT, width=1.6), name="actual"),
                          "u": self.op_pu.plot([], [], pen=pg.mkPen("#6b7280", width=1.2))}
        self.op_pu.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#9ca3af", width=1)))
        pl.addWidget(self.op_plot)
        h.addWidget(plots, 1)
        return page

    def _set_screen(self, key):
        if self.running or self.op_running:
            self._message("warn", "Stop first, then switch the screen.")
            key = self.screen
        self.screen = key
        self.pages.setCurrentIndex(0 if key == "operate" else 1)
        for k, b in self.mode_btns.items():
            b.setChecked(k == key)

    def _op_event(self, text, level="info"):
        self._message(level if level in ("warn", "error") else "info", text)

    def _op_reasons(self):
        r = []
        if not self.connected_port:
            r.append("the control node is not connected")
        elif self.stroke_written is None:
            r.append("tick 'Drive homed, target fixed' (writes the stroke)")
        if self.live_status.get("state") == STATE_ESTOP:
            r.append("e-stop active: release SW1")
        if self.running:
            r.append("a tuning test is running")
        return r

    def _op_start_stop(self):
        if self.op_running:
            self.link.end_test.set()
            self.op_btn.setText("Stopping…")
            return True
        reasons = self._op_reasons()
        if reasons:
            self._op_banner_set("Cannot start: " + "; ".join(reasons), "error")
            return False
        now = datetime.datetime.now()
        path = OP_DIR / now.date().isoformat() / f"session-{now.strftime('%H-%M-%S')}.csv"
        self.op_running = True
        self.op_warn_text = None
        self._op_banner_set("", "ok")
        self.op_buf = collections.deque(maxlen=4000)
        self.op_reach_since = None
        self.op_btn.setText("■  Stop")
        self._restyle(self.op_btn, "danger")
        self.op_session_file = str(path)
        self.link.request("operate", {"setpoint": float(self.op_sp.value()), "csv": str(path)})
        return True

    def _op_setpoint_changed(self, v):
        if self.op_running:
            self.link.op_cmds.put(("setpoint", float(v)))

    def _op_home(self):
        if self.op_running or self.running or not self.connected_port or self.link.busy:
            self._message("warn", "Return to start: stop first")
            return False
        self.link.request("home")
        self._op_event("Returning to 0 mm")
        return True

    def _op_done(self, res):
        self.op_running = False
        self.op_btn.setText("▶  Start")
        self._restyle(self.op_btn, "primary")
        msg = f"{res['ended'].capitalize()}; {res['rows']} samples in {Path(res['file']).name}"
        self._op_event(msg + ("; " + "; ".join(res["warnings"]) if res["warnings"] else ""),
                       "error" if res["warnings"] else "info")
        if res["warnings"]:
            self._op_banner_set("; ".join(res["warnings"]), "error")
        self.op_last = res
        if self.measure is not None:
            self._measure_done(res)

    def _op_samples(self, rows):
        self.op_buf.extend(rows)
        a = np.array(self.op_buf, dtype=float)
        t = a[:, 0]
        m = t >= t[-1] - 30.0
        self.op_curves["r"].setData(t[m], a[m, 1])
        self.op_curves["y"].setData(t[m], a[m, 2], connect="finite")
        self.op_curves["u"].setData(t[m], a[m, 4])
        self.op_pd.setXRange(max(t[-1] - 30.0, t[0]), t[-1] + 0.5, padding=0)
        last = a[-1]
        e = last[2] - last[1]
        lin, stroke = last[3], self.sp_stroke.value()      # out of reach: the LinMot at a limit, |e| large
        ee = e if np.isfinite(e) else 0.0
        side = "farther" if lin <= 0.5 and ee < -20 else "closer" if lin >= stroke - 5.5 and ee > 20 else None
        now = time.monotonic()
        if side is None:
            self.op_reach_since, self.op_reach_side = None, None
        elif self.op_reach_side != side:
            self.op_reach_since, self.op_reach_side = now, side
        self._op_warn()

    # Measure: the target fixed, the servo holds 500 mm (P5), then steps to 450 mm and back (P1-P3); P4 and P6
    # from the model with the gains in the firmware.
    def _measure_clicked(self):
        reasons = self._op_reasons() + (["stop the servo first"] if self.op_running else [])
        if reasons:
            self._op_banner_set("Cannot measure: " + "; ".join(reasons), "error")
            return False
        self.measure_dlg = MeasureDialog(self)
        self.measure_dlg.exec()
        self.measure_dlg = None
        return True

    def _measure_start(self):
        """Starts the sequence; False if the servo cannot start."""
        self.op_sp.setValue(MEASURE_PLAN[0][1])
        if not self._op_start_stop():
            return False
        self.measure = {"t0": time.monotonic(), "next": 1, "error": None}
        self.measure_result = None
        self.measure_timer.start(100)
        return True

    def _measure_tick(self):
        if self.measure is None or not self.op_running:
            self.measure_timer.stop()
            return
        t = time.monotonic() - self.measure["t0"]
        i = self.measure["next"]
        if i < len(MEASURE_PLAN) and t >= MEASURE_PLAN[i][0]:
            self.measure["next"] += 1
            sp = MEASURE_PLAN[i][1]
            if sp is None:
                self.measure_timer.stop()
                self._op_start_stop()                   # stop: _op_done evaluates
            else:
                self.op_sp.setValue(sp)

    def _measure_cancel(self):
        if self.measure is not None:
            self.measure["error"] = "cancelled"
            self.measure_timer.stop()
            if self.op_running:
                self._op_start_stop()

    def measure_progress(self):
        """(seconds done, seconds in all) of a running measurement, else None."""
        if self.measure is None:
            return None
        return min(time.monotonic() - self.measure["t0"], MEASURE_PLAN[-1][0]), MEASURE_PLAN[-1][0]

    def _measure_done(self, res):
        ms, self.measure = self.measure, None
        self.measure_timer.stop()
        err = ms["error"] or ("; ".join(res["warnings"]) if res["warnings"] else None)
        if err is None and ms["next"] < len(MEASURE_PLAN):
            err = "the servo stopped before the end"
        if err is None:
            r = measure_results(np.array(self.op_buf, dtype=float), self.model.K)
            r.update({k: v for k, v in (self.fw_margins or {}).items() if k in MODEL_KEYS})
            self.op_results = r
            self.op_results_when = datetime.datetime.now().strftime("%H:%M")
            self._show_results()
        self.measure_result = err or "ok"
        if self.measure_dlg is not None:
            self.measure_dlg.finished_run(err)

    def _show_results(self):
        r = self.op_results or {}
        for t in pm.TARGETS:
            v = pm.target_value(t, r)
            ok = pm.passes(t, v)
            self.op_t[t["key"]].setText(pm.fmt_target_value(t, v) + ("" if ok is None else
                                        f" <span style='color:{OK if ok else DANGER}'>{'✓' if ok else '✗'}</span>"))
        if self.op_results is not None:
            n = sum(1 for t in pm.TARGETS if pm.passes(t, pm.target_value(t, r)) is False)
            self.op_measured.setText(f"Measured {self.op_results_when} at 500 mm · " +
                                     ("all targets met" if n == 0 else f"{n} not met"))

    def _op_banner_set(self, text, kind):
        if not text:
            self.op_banner.setVisible(False)
            return
        css, txt = banner(text, kind)
        self.op_banner.setStyleSheet(css)
        self.op_banner.setText(txt)
        self.op_banner.setVisible(True)

    def _op_warn(self):
        """The most severe problem from the status registers and the live data, as a banner (logged on change)."""
        st = self.live_status
        if not self.connected_port or not st:
            return
        ss, d, v = st.get("sensor_state") or 0, st.get("distance_mm") or 0, st.get("voltage_v") or 0.0
        text, kind = "", "ok"
        if st.get("state") == STATE_ESTOP:
            text, kind = "Emergency stop (SW1) pressed: the LinMot is stopped", "error"
        elif ss & 0x8000:
            text, kind = "Sensor link lost: no data from the sensor node", "error"
        elif (d and d < TOO_CLOSE_MM) or (ss & 1 and v >= HIGH_VOLTAGE_V):
            text, kind = "Target too close: move it away from the sensor", "error"
        elif (d and d > TOO_FAR_MM) or (ss & 1 and v < HIGH_VOLTAGE_V):
            text, kind = "Target too far: move it closer to the sensor", "warn"
        elif self.op_running and self.op_reach_since and time.monotonic() - self.op_reach_since > 0.5:
            text, kind = f"Out of reach: the LinMot is at its limit; move the target {self.op_reach_side}", "warn"
        if text != self.op_warn_text:
            self.op_warn_text = text
            if text:
                self._op_event(text, "error" if kind == "error" else "warn")
            self._op_banner_set(text, kind)

    # ---------------------------------------------------------------- helpers
    def _message(self, level, text):
        if level.startswith("op:"):             # Operate events from the link thread
            kind = level[3:]
            if kind == "gains":
                kp, ti, td, ctrl, sig, tf = (float(x) for x in (text.split(",") + ["300", str(TF_FIXED)][len(
                    text.split(",")) - 4:])[:6])
                self.fw_gains = {"Kp": kp, "Ti": ti, "Td": td, "controller": int(ctrl), "sigma_a": sig, "Tf": tf}
                self.op_ctrl.setToolTip(("Kalman predictor" if ctrl == 1 else "PID") + f": Kp {kp:.2f} 1/s, "
                                        f"Ti {ti:.3f} s, Td {1000 * td:.0f} ms" +
                                        (f", σA {sig:.0f} mm/s²" if ctrl == 1 else "") + " (in the firmware)")
                self.fw_margins = self.model.margins(self.fw_gains)
                return
            level = "info" if kind == "info" else "warn"
        self.log.append({"i": len(self.log), "t": datetime.datetime.now().strftime("%H:%M:%S"), "level": level,
                         "text": text})
        self.statusBar().showMessage(("⚠ " if level in ("warn", "error") else "") + text, 15000)

    def _badge(self, key, value, colour=None):
        b, title = self.badges[key]
        c = f"color:{colour};" if colour else ""
        b.setText(f"<span style='color:{MUTED}'>{title}</span>&nbsp; <b style='{c}'>{value}</b>")

    def _restyle(self, w, name):
        w.setObjectName(name)
        w.style().unpolish(w)
        w.style().polish(w)

    # ---------------------------------------------------------------- connection and setup
    @staticmethod
    def node_ports():
        """Serial ports of the control node's link: its FTDI USB-serial adapter (VID 0403)."""
        return [p.device for p in serial.tools.list_ports.comports() if p.vid == NODE_USB_VID]

    def _auto_connect(self):
        if self.connecting or self.connected_port == SIMULATOR:
            return
        ports = self.node_ports()
        if self.connected_port:
            if self.connected_port not in ports:    # unplugged
                self.link.request("disconnect")
        elif ports:
            self.connecting = ports[0]
            self.link.request("connect", ports[0])
        else:
            self._badge("link", "not found", DANGER)

    def _on_connect_failed(self, m):
        port, self.connecting = self.connecting, None
        if m != self.connect_error:                 # once, not on every retry
            self._message("error", f"Connection failed: {m}")
        self.connect_error = m
        self._badge("link", f"{port or ''} no answer", DANGER)

    def _on_connected(self, port, st):
        self.connected_port = port
        self.connecting, self.connect_error = None, None
        self._badge("link", port, OK)
        self.link.request("read_gains")
        self.stroke_written = None
        self.cb_homed.setChecked(False)
        self.dist_hist.clear()
        self._message("info", f"Connected to {port}.")
        self._on_status(st)

    def _on_disconnected(self, port):
        self.connected_port = None
        self.stroke_written = None
        for b, title in self.badges.values():
            b.setText(f"{title}  –")
        self.dist_hist.clear()
        self._message("info", f"Disconnected from {port}.")
        self._update_reach()

    def _add_distance(self, d, lin):
        now = time.monotonic()
        if d and DIST_VALID[0] <= d <= DIST_VALID[1]:
            self.dist_hist.append((now, d, lin or 0.0))
        while self.dist_hist and self.dist_hist[0][0] < now - 1.0:
            self.dist_hist.popleft()

    def _on_status(self, st):
        self.live_status = st
        state = st.get("state")
        colour = {STATE_STOPPED: MUTED, COMMAND_RUN: OK, STATE_ESTOP: DANGER}.get(state, ACCENT)
        self._badge("state", st.get("state_name", "–"), colour)
        d = st.get("distance_mm")
        valid = d and not ((st.get("sensor_state") or 0) & 0x8001)   # out of range or link lost: the register is stale
        self._badge("distance", f"{d} mm" if valid else "–")
        self._badge("linmot", f"{st.get('linmot_mm', 0):.1f} mm")
        self._add_distance(d, st.get("linmot_mm"))
        self._update_reach()
        self._op_warn()

    def reach(self):
        """Distance with the LinMot at 0 mm from the mean distance of the last second, and the setpoints the LinMot
        can reach (travel TRAVEL_MARGIN_MM .. stroke - 5 - TRAVEL_MARGIN_MM). None without a valid distance."""
        if len(self.dist_hist) < 3:
            return None
        d = sum(h[1] for h in self.dist_hist) / len(self.dist_hist)
        K, stroke = self.model.K, self.sp_stroke.value()
        home = d + K * self.dist_hist[-1][2]
        lo = max(300.0, home - K * (stroke - 5 - TRAVEL_MARGIN_MM))
        hi = min(1000.0, home - K * TRAVEL_MARGIN_MM)
        return {"home_mm": home, "lo": lo, "hi": hi}

    def setpoints(self):
        t = self.test_type.currentData()
        return [self.sp_r0.value()] + ([self.sp_r1.value()] if t in ("step", "ramp") else [])

    def _update_reach(self, *_):
        rc = self.reach() if self.connected_port else None
        if rc is None:
            self.reach_label.setText("Reachable setpoints: –")
            self.reach_label.setToolTip("")
        else:
            ok = rc["hi"] > rc["lo"]
            self.reach_label.setText(f"Reachable setpoints: <b>{rc['lo']:.0f}–{rc['hi']:.0f} mm</b>" if ok else
                                     f"<span style='color:{DANGER}'>No reachable setpoint: move the target</span>")
            self.reach_label.setToolTip(f"Distance with the LinMot at 0 mm: {rc['home_mm']:.0f} mm (mean of the last "
                                        f"second). The LinMot can travel 0–{self.sp_stroke.value() - 5} mm.")
        self._update_test_check()

    def _homed_toggled(self, on):
        self.stroke_written = None
        if on and self.connected_port and not self.running:
            self.link.request("stroke", int(self.sp_stroke.value()))
        self._update_test_check()

    def _on_stroke_done(self, ok, mm, err):
        self.stroke_written = mm if ok else None
        self._message("info" if ok else "error", f"Stroke {mm} mm written: the LinMot's position is the zero now."
                      if ok else f"Stroke not written: {err}")
        self._update_test_check()

    def _stop_clicked(self):
        self.link.request_stop()
        self._message("warn", "STOP pressed.")

    # ---------------------------------------------------------------- controller
    def gains(self):
        return {"Kp": float(self.sp_kp.value()), "Ti": float(self.sp_ti.value()), "Td": self.sp_td.value() / 1000.0,
                "controller": 1 if self.cb_pred.isChecked() else 0, "sigma_a": float(self.sp_sigma.value())}

    def _preset_chosen(self, i):
        key = self.preset.itemData(i)
        if not key:
            return
        v = self.model.variants[key]
        for w in (self.sp_kp, self.sp_ti, self.sp_td, self.cb_pred, self.sp_sigma):
            w.blockSignals(True)
        self.cb_pred.setChecked(v.get("controller", 0) == 1)
        self.sp_sigma.setValue(v.get("sigma_a") or 300.0)
        self.lbl_sigma.setVisible(self.cb_pred.isChecked())
        self.sp_sigma.setVisible(self.cb_pred.isChecked())
        self.sp_kp.setValue(v["Kp"])
        self.sp_ti.setValue(v["Ti"])
        self.sp_td.setValue(1000 * v["Td"])
        for w in (self.sp_kp, self.sp_ti, self.sp_td, self.cb_pred, self.sp_sigma):
            w.blockSignals(False)
        self.preset.setToolTip(v["name"])
        self._update_margins()

    def _gains_edited(self, *_):
        key = self.preset.currentData()
        if key:
            v, g = self.model.variants[key], self.gains()
            if not all(abs(g[k] - v[k]) < 1e-3 for k in ("Kp", "Ti", "Td")) or \
                    g["controller"] != v.get("controller", 0) or \
                    (g["controller"] == 1 and abs(g["sigma_a"] - (v.get("sigma_a") or 300.0)) > 0.5):
                self.preset.blockSignals(True)
                self.preset.setCurrentIndex(0)
                self.preset.setToolTip("")
                self.preset.blockSignals(False)
        self._update_margins()

    def preset_key(self):
        return self.preset.currentData() or ""

    def _update_margins(self):
        g = self.gains()
        m = self.model.margins(g)
        self.cur_margins = m
        d1, d2 = self.model.delays(g)
        self.m_names["pm_deg"].setText(f"P6 PM, τ {1000 * d1:.1f} ms")
        self.m_names["pm_worst_deg"].setText(f"P6 PM, τ {1000 * d2:.1f} ms")
        for t in pm.TARGETS:
            if t["test"] != "model":
                continue
            val, mark = self.m_labels[t["key"]]
            v = pm.target_value(t, m)
            ok = pm.passes(t, v)
            val.setText(pm.fmt_target_value(t, v))
            mark.setText("✓" if ok else "✗" if ok is False else "")
            mark.setStyleSheet(f"font-weight: 700; color: {OK if ok else DANGER};")
        self.m_more.setText("–" if not m else
                            f"GM {'∞' if m['gm'] is None else format(m['gm'], '.2f')} · ω<sub>c</sub> "
                            f"{fmt(m['wc_rad_s'], 1, 1)} rad/s · delay margin {fmt(m['dm_s'], 1000, 0, ' ms')}")
        return m

    def test_params(self):
        t = self.test_type.currentData()
        p = {"type": t, "r0": float(self.sp_r0.value())}
        if t in ("step", "ramp"):
            p["r1"] = float(self.sp_r1.value())
        if t == "step":
            p["after_s"] = float(self.sp_after.value())
            p["duration_s"] = PRE_S + p["after_s"]
        elif t == "ramp":
            p["speed"], p["hold_s"] = float(self.sp_v.value()), float(self.sp_hold.value())
            p["duration_s"] = PRE_S + 2 * abs(p["r1"] - p["r0"]) / p["speed"] + 2 * p["hold_s"]
        else:
            p["free_s"] = float(self.sp_free.value())
            p["duration_s"] = p["free_s"]           # 0 = until Stop
        return p

    def _type_changed(self, *_):
        t = self.test_type.currentData()
        show = {"step": ("r0", "r1", "after"), "ramp": ("r0", "r1", "v", "hold"), "free": ("r0", "free")}[t]
        for k, (lbl, w) in self.rows.items():
            self.form.setRowVisible(w, k in show)
        self.rows["r0"][0].setText("Setpoint r₀ [mm]" if t == "free" else "From r₀ [mm]")
        if t == "ramp" and self.sp_r1.value() == 650:
            self.sp_r1.setValue(600)
        elif t == "step" and self.sp_r1.value() == 600:
            self.sp_r1.setValue(650)
        self._test_edited()

    def _test_edited(self, *_):
        self.reach_blocked = None          # new setpoints: no hysteresis from the old ones
        self._update_test_check()

    def _update_test_check(self, *_):
        """Run is blocked only when a setpoint is clearly out of reach: hysteresis of 2 mm on the mean distance."""
        reasons = []
        text, colour = "", MUTED
        if not self.connected_port:
            reasons.append("connect first")
        elif not self.cb_homed.isChecked():
            reasons.append("tick 'Drive homed, target fixed'")
        elif self.stroke_written is None:
            reasons.append("stroke not written yet")
        if self.op_running:
            reasons.append("Operate is running")
        rc = self.reach() if self.connected_port else None
        if self.connected_port and rc is None:
            reasons.append("no valid distance")
        elif rc is not None:
            excess = max(max(rc["lo"] - r, r - rc["hi"]) for r in self.setpoints())
            if self.reach_blocked is None:
                self.reach_blocked = excess > 0
            elif excess > 2.0:
                self.reach_blocked = True
            elif excess < -2.0:
                self.reach_blocked = False
            if self.reach_blocked:
                bad = [f"{r:.0f}" for r in self.setpoints() if r < rc["lo"] or r > rc["hi"]] or \
                      [f"{r:.0f}" for r in self.setpoints()]
                reasons.append(f"setpoint {', '.join(bad)} mm out of reach ({rc['lo']:.0f}–{rc['hi']:.0f} mm)")
        p = self.test_params()
        dur = "until Stop" if p["type"] == "free" and p["free_s"] == 0 else f"about {p['duration_s']:.0f} s"
        if self.running:
            text = ""
        elif reasons:
            text, colour = "✗ " + reasons[-1], DANGER if "reach" in reasons[-1] else MUTED
        else:
            text, colour = f"✓ Ready · {dur}", OK
        self.test_check.setText(f"<span style='color:{colour}'>{text}</span>")
        if not self.running:
            self.btn_run.setEnabled(not reasons)
            self.btn_run.setToolTip("; ".join(reasons) if reasons else "Start the test")
        return reasons

    def _run_clicked(self):
        if self.running:                    # "Stop test": end normally and save
            self.link.end_test.set()
            self.run_phase.setText("Stopping the test…")
            return True
        reasons = self._update_test_check()
        if reasons:
            self._message("warn", "Cannot run: " + "; ".join(reasons))
            return False
        p = self.test_params()
        p.update(gains=self.gains(), preset=self.preset_key(), setpoints=self.setpoints(), K=self.model.K,
                 stroke=int(self.sp_stroke.value()))
        self.running = True
        self.btn_run.setText("■  Stop test")
        self._restyle(self.btn_run, "")
        self.live = {"rows": [], "event": None, "schedule": [], "p": p}
        self.run_bar.setValue(0)
        self.test_check.setText("")
        self.tabs.setCurrentIndex(0)
        self._redraw()
        self.link.request("test", p)
        self._message("info", f"Test started: {TYPES[p['type']]}.")
        return True

    def _on_progress(self, pr):
        names = {"start": "Starting running mode", "settle": "Settling at r₀", "test": "Recording",
                 "upload": "Reading the rest of the recording", "back": "Driving back to 0 mm"}
        since = pr.get("since_test_s")
        name = names.get(pr["phase"], pr["phase"])
        dur = pr["duration_s"]
        if pr["phase"] == "test" and self.live and self.live["rows"]:
            t_now = self.live["rows"][-1][0] / 1000.0 - (pr["event_ms"] or 0) / 1000.0
            name += f" · t = {t_now:.1f} s" + (f" of {dur - (PRE_S if self.live['p']['type'] != 'free' else 0):.0f}"
                                               if dur else "")
            frac = (t_now + (PRE_S if self.live["p"]["type"] != "free" else 0)) / dur if dur else 0.0
            self.run_bar.setValue(int(1000 * max(0.0, min(1.0, frac))))
        elif pr["phase"] in ("upload", "back"):
            self.run_bar.setValue(1000)
        self.run_phase.setText(name)
        if self.live is not None:
            self.live["event"] = pr.get("event_ms")
            self.live["schedule"] = pr.get("schedule") or []
        if pr.get("distance_mm") is not None and pr.get("state") in (COMMAND_RUN, STATE_OPEN_LOOP, STATE_STOPPED):
            self._add_distance(pr["distance_mm"], pr.get("linmot_mm"))
        if pr.get("distance_mm") is not None:
            stale = (self.live_status or {}).get("sensor_state", 0) & 0x8001
            self._badge("distance", "–" if stale else f"{pr['distance_mm']} mm")
            self._badge("linmot", f"{(pr.get('linmot_mm') or 0):.1f} mm")
            self._badge("state", STATE_NAMES.get(pr.get("state"), "–"), OK)

    def _on_samples(self, rows):
        if self.op_running:
            self._op_samples(rows)
            return
        if self.live is None:
            return
        self.live["rows"].extend(rows)
        self._plot_live()

    def _on_run_done(self, res):
        if res.get("operate"):
            self._op_done(res)
            return
        self.link.request("read_gains")                 # a test sends its gains to the firmware
        self.running = False
        self.live = None
        self.btn_run.setText("▶  Run test")
        self._restyle(self.btn_run, "primary")
        if not res.get("ok"):
            msg = "; ".join(res.get("warnings", [])) or "test failed"
            self.run_phase.setText(f"Aborted: {msg}")
            self._message("error", f"Test aborted: {msg}")
            self._update_test_check()
            self._redraw()
            return
        p = res["params"]
        rid = max(self.runs, default=0) + 1
        r = PidRun(rid)
        r.type, r.gains, r.preset = p["type"], dict(p["gains"], Tf=TF_FIXED), p.get("preset", "")
        r.params = {k: v for k, v in p.items() if k in ("r0", "r1", "speed", "hold_s", "after_s", "free_s",
                                                         "duration_s")}
        r.ended, r.warnings = res["ended"], list(res["warnings"])
        r.plant = {"K": self.model.K, "tau_mean_s": self.model.tau_mean, "tau_design_s": self.model.tau_design,
                   "tau_worst_s": self.model.tau_worst, "file": str(self.model.path) if self.model.path else None}
        r.margins = self.model.margins(r.gains)
        rec = np.array(res["rec"], dtype=float)
        rec[:, 0] = (rec[:, 0] - res["event_ms"]) / 1000.0
        r.rec = rec
        r.schedule = [[max(s[0], -100.0), s[1]] for s in res["schedule"]]
        r.compute_metrics(self.model)
        self.runs[rid] = r
        self._save(r)
        self._add_list_item(r)
        self._select(rid)
        self._update_table()
        self.run_phase.setText(f"Run #{rid} {r.ended}, saved" + (": " + "; ".join(r.warnings) if r.warnings else ""))
        self._update_test_check()
        self._message("info", f"Run #{rid} finished: {r.ended}.")

    # ---------------------------------------------------------------- runs, tables, files
    def _add_list_item(self, r):
        self.run_list.blockSignals(True)
        it = QtWidgets.QListWidgetItem(r.label())
        it.setData(Qt.UserRole, r.id)
        it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
        it.setCheckState(Qt.Unchecked)
        pmap = QtGui.QPixmap(12, 12)
        pmap.fill(Qt.transparent)
        painter = QtGui.QPainter(pmap)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.setBrush(QtGui.QColor(r.colour))
        painter.setPen(Qt.NoPen)
        painter.drawEllipse(1, 1, 10, 10)
        painter.end()
        it.setIcon(QtGui.QIcon(pmap))
        self.run_list.addItem(it)
        self.run_list.blockSignals(False)

    def _item(self, rid):
        for i in range(self.run_list.count()):
            if self.run_list.item(i).data(Qt.UserRole) == rid:
                return self.run_list.item(i)
        return None

    def _list_selection(self):
        items = self.run_list.selectedItems()
        if items:
            self.selected = items[0].data(Qt.UserRole)
            self._show_metrics(self.runs[self.selected])
            self._redraw()

    def _list_checked(self, _):
        self.overlay_ids = [self.run_list.item(i).data(Qt.UserRole) for i in range(self.run_list.count())
                            if self.run_list.item(i).checkState() == Qt.Checked]
        self._redraw()

    def _select(self, rid):
        it = self._item(rid)
        if it is not None:
            self.run_list.setCurrentItem(it)

    def _remove_clicked(self):
        for it in self.run_list.selectedItems():
            rid = it.data(Qt.UserRole)
            self.run_list.takeItem(self.run_list.row(it))
            self.runs.pop(rid, None)
            if rid in self.overlay_ids:
                self.overlay_ids.remove(rid)
        self.selected = None
        self._update_table()
        self._redraw()

    def _table_rows(self):
        rows = []
        for r in sorted(self.runs.values(), key=lambda r: r.id):
            g, m = r.gains, r.margins or {}
            row = {"run": r.id, "test": r.title(), "preset": r.preset, "Kp": g["Kp"], "Ti_s": g["Ti"],
                   "Td_ms": 1000 * g["Td"], "controller": g.get("controller", 0),
                   "sigma_a": g.get("sigma_a") if g.get("controller") == 1 else None, "GM": m.get("gm"), "wc_rad_s": m.get("wc_rad_s"),
                   "DM_ms": None if m.get("dm_s") is None else 1000 * m["dm_s"], "ended": r.ended,
                   "duration_s": float(r.rec[-1, 0] - r.rec[0, 0]) if len(r.rec) else None,
                   "file": r.path.name if r.path else ""}
            for t, v, ok in r.ratings():
                k = f"{t['id']}_{t['key']}"
                row[k] = v
                row[k + "_pass"] = ok
                if t["test"] != "model":
                    row[k + "_sim"] = pm.target_value(t, r.sim_metrics)
            for k, *_ in pm.FIELDS[r.type]:
                row.setdefault(k, r.metrics.get(k))
            rows.append(row)
        return rows

    def _update_table(self):
        runs = sorted(self.runs.values(), key=lambda r: r.id)
        types = {r.type for r in runs}
        tcols = [t for t in pm.TARGETS if t["test"] == "model" or t["test"] in types]
        heads = ["#", "Test", "Kp", "Ti [s]", "Td [ms]"] + [f"{t['id']} {t['quantity']}\n{pm.limit_text(t)}"
                                                             for t in tcols]
        self.table.setColumnCount(len(heads))
        self.table.setHorizontalHeaderLabels(heads)
        for j, t in enumerate(tcols):
            self.table.horizontalHeaderItem(5 + j).setToolTip(t["tip"])
        self.table.setRowCount(len(runs))
        for i, r in enumerate(runs):
            g = r.gains
            cells = [(f"#{r.id}", r.colour), (r.title() + (f" · {r.preset}" if r.preset else ""), None),
                     (f"{g['Kp']:.2f}", None), (f"{g['Ti']:.3f}", None), (f"{1000 * g['Td']:.0f}", None)]
            rated = {(t["id"], t["key"]): (v, ok) for t, v, ok in r.ratings()}
            for t in tcols:
                if (t["id"], t["key"]) not in rated:
                    cells.append(("", None))
                    continue
                v, ok = rated[(t["id"], t["key"])]
                mark = " ✓" if ok else " ✗" if ok is False else " –"
                cells.append((pm.fmt_target_value(t, v) + mark, OK if ok else DANGER if ok is False else MUTED))
            for j, (v, colour) in enumerate(cells):
                it = QtWidgets.QTableWidgetItem(v)
                it.setTextAlignment(Qt.AlignCenter if j != 1 else Qt.AlignLeft | Qt.AlignVCenter)
                if colour:
                    it.setForeground(QtGui.QColor(colour))
                self.table.setItem(i, j, it)
        self.table.resizeColumnsToContents()
        self.table.resizeRowsToContents()

    def export_table(self, path):
        rows = self._table_rows()
        keys = []
        for r in rows:
            keys += [k for k in r if k not in keys]
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=keys or ["run"])
            w.writeheader()
            w.writerows(rows)
        self._message("info", f"Table saved to {path}.")
        return str(path)

    def _export_table_clicked(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Export table", str(DATA_DIR / "pid-runs.csv"), "CSV (*.csv)")
        if path:
            self.export_table(path)

    def export_plot(self, path):
        self.plots.grab().save(str(path))
        self._message("info", f"Plot saved to {path}.")
        return str(path)

    def _export_plot_clicked(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save plot", str(DATA_DIR / "pid-plot.png"), "PNG (*.png)")
        if path:
            self.export_plot(path)

    def _save(self, r):
        folder = DATA_DIR / r.created[:10]
        folder.mkdir(parents=True, exist_ok=True)
        if r.path is None:
            path, k = folder / f"run-{r.id}-{r.type}.json", 2
            while path.exists():
                path, k = folder / f"run-{r.id}-{r.type}-{k}.json", k + 1
            r.path = path
        r.path.write_text(json.dumps(r.to_json(), indent=1), encoding="utf-8")
        return str(r.path)

    def load(self, path):
        path = Path(path)
        d = json.loads(path.read_text(encoding="utf-8"))
        rid = int(d.get("id", 0))
        if rid in self.runs or rid <= 0:
            rid = max(self.runs, default=0) + 1
        r = PidRun.from_json(d, rid)
        r.margins = self.model.margins(r.gains)          # at the current design and largest delay
        r.path = path
        self.runs[rid] = r
        self._add_list_item(r)
        self._update_table()
        return rid

    def _load_today(self):
        folder = DATA_DIR / datetime.date.today().isoformat()
        if folder.is_dir():
            for f in sorted(folder.glob("run-*.json"), key=lambda p: p.stat().st_mtime):
                try:
                    self.load(f)
                except Exception as e:  # noqa: BLE001
                    self._message("warn", f"Could not load {f.name}: {e}")

    def _open_clicked(self):
        paths, _ = QtWidgets.QFileDialog.getOpenFileNames(self, "Open runs", str(DATA_DIR), "Runs (*.json)")
        last = None
        for p in paths:
            try:
                last = self.load(p)
            except Exception as e:      # noqa: BLE001
                self._message("error", f"Could not load {p}: {e}")
        if last:
            self._select(last)

    def _show_metrics(self, r):
        self.met_title.setText(f"Run #{r.id}: {r.title()}" + (f" · {r.preset}" if r.preset else "") +
                               f" · {r.gains_text()}")
        rows = []
        for t, v, ok in r.ratings():
            sim = "" if t["test"] == "model" or r.type == "free" else \
                pm.fmt_target_value(t, pm.target_value(t, r.sim_metrics))
            status = "✓" if ok else "✗" if ok is False else f"– ({pm.why_not(t)})"
            rows.append((f"{t['id']}  {t['quantity']}", pm.fmt_target_value(t, v), pm.limit_text(t), status, sim,
                         OK if ok else DANGER if ok is False else MUTED, t["tip"]))
        keys = {t["key"] for t in pm.TARGETS}
        for k, label, unit, sc in pm.FIELDS[r.type]:       # secondary: metrics without a target
            if k in keys:
                continue
            d = 0 if unit in ("ms", "%") else 1
            rows.append((label, f"{fmt(r.metrics.get(k), sc, d)} {unit}", "", "",
                         "" if r.type == "free" else f"{fmt(r.sim_metrics.get(k), sc, d)} {unit}", None, ""))
        self.met_table.setRowCount(len(rows))
        for i, (name, val, lim, status, sim, colour, tip) in enumerate(rows):
            for j, v in enumerate([name, val, lim, status, sim]):
                it = QtWidgets.QTableWidgetItem(v)
                if tip:
                    it.setToolTip(tip)
                if colour is None:
                    it.setForeground(QtGui.QColor(MUTED))
                elif j == 3:
                    it.setForeground(QtGui.QColor(colour))
                    f = it.font()
                    f.setBold(True)
                    it.setFont(f)
                elif j == 4:
                    it.setForeground(QtGui.QColor(MUTED))
                self.met_table.setItem(i, j, it)
        self.met_warn.setText("; ".join(r.warnings))

    def _show_toggled(self, key, on):
        self.show_opts[key] = on
        self._redraw()

    def _clear(self):
        for p in (self.p_dist, self.p_speed, self.p_err):
            p.clear()
        for lg in self.legends:
            lg.clear()

    def _plot_live(self):
        L = self.live
        self._clear()
        self.plot_title.setText(f"Test in progress: {TYPES[L['p']['type']]} (recorded data)")
        if L["rows"]:
            a = np.array(L["rows"], dtype=float)
            t = (a[:, 0] - (L["event"] if L["event"] is not None else a[0, 0] + 1000 * PRE_S)) / 1000.0
            self.p_dist.addItem(pg.ScatterPlotItem(t, a[:, 1], size=4, pen=None, brush=pg.mkBrush(37, 99, 235, 150),
                                                   name="distance (recorded)"))
            if L["schedule"]:
                ts = np.array([max(s[0], t[0]) for s in L["schedule"]] + [t[-1]])
                rs = np.array([s[1] for s in L["schedule"]] + [L["schedule"][-1][1]])
                self.p_dist.plot(ts, rs, stepMode=None, pen=pg.mkPen("#111827", width=1.2, style=Qt.DashLine),
                                 name="setpoint")
            self.p_speed.plot(t, a[:, 4], pen=pg.mkPen(ACCENT, width=1.4), name="speed command")
        self.p_speed.setVisible(True)
        self.p_err.setVisible(False)
        for lg in self.legends:
            lg.setVisible(bool(lg.items))

    def _redraw(self):
        if self.live is not None:
            self._plot_live()
            return
        self._clear()
        self.p_speed.setVisible(self.show_opts["speed"])
        self.p_err.setVisible(True)
        if self.overlay_ids:
            self._draw_overlay([self.runs[i] for i in self.overlay_ids if i in self.runs])
        elif self.selected in self.runs:
            self._draw_run(self.runs[self.selected])
        else:
            self.plot_title.setText("Select a run" if self.runs else "No run yet")
            self.p_speed.setVisible(False)
            self.p_err.setVisible(False)
        for lg in self.legends:
            lg.setVisible(bool(lg.items))

    def _draw_run(self, r):
        self.plot_title.setText(f"#{r.id}: {r.title()}" + (f" · {r.preset}" if r.preset else ""))
        self.plot_title.setToolTip(r.gains_text())
        t, y, lin, u = r.rec[:, 0], r.rec[:, 1], r.rec[:, 3], r.rec[:, 4]
        col = QtGui.QColor(r.colour)
        rr = r.r_array(t)
        sim = r.sim(self.model) if self.show_opts["simulation"] else None
        if self.show_opts["setpoint"]:
            self.p_dist.plot(t, rr, pen=pg.mkPen("#111827", width=1.4, style=Qt.DashLine), name="setpoint r")
        if self.show_opts["measured"]:
            brush = pg.mkBrush(col.red(), col.green(), col.blue(), 110)
            self.p_dist.addItem(pg.ScatterPlotItem(t, y, size=4, pen=None, brush=brush, name="sensor reading y"))
            self.p_err.addItem(pg.ScatterPlotItem(t, y - rr, size=4, pen=None, brush=brush, name="sensor"))
            yt = r.true_distance(self.model)
            if yt is not None:
                self.p_dist.plot(t, yt, pen=pg.mkPen(col, width=2.2), name="real distance (LinMot)")
                self.p_err.plot(t, yt - rr, pen=pg.mkPen(col, width=1.8), name="real")
        if sim is not None:
            st, sy, su = sim
            pen = pg.mkPen("#f59e0b", width=2.0)
            self.p_dist.plot(st, sy, pen=pen, name="simulated")
            self.p_err.plot(st, sy - r.r_array(st), pen=pen, name="simulated")
            if self.show_opts["speed"]:
                self.p_speed.plot(st, su, pen=pg.mkPen("#f59e0b", width=1.6), name="simulated")
        if self.show_opts["speed"]:
            self.p_speed.plot(t, u, pen=pg.mkPen(col, width=1.6), name="command (recorded)")
            if len(t) > 3:
                self.p_speed.plot(t, np.gradient(lin, t), pen=pg.mkPen("#9ca3af", width=1.0), name="LinMot")
        self.p_err.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#9ca3af", width=1)))
        for p in (self.p_dist, self.p_speed, self.p_err):
            p.addItem(pg.InfiniteLine(pos=0, angle=90, pen=pg.mkPen("#111827", width=1, style=Qt.DotLine)))
            p.enableAutoRange()

    def _draw_overlay(self, runs):
        self.plot_title.setText("Comparison: " + ", ".join(f"#{r.id}" + (f" {r.preset}" if r.preset else "")
                                                           for r in runs))
        drawn_r = set()
        for r in runs:
            t, y, u = r.rec[:, 0], r.rec[:, 1], r.rec[:, 4]
            col = QtGui.QColor(r.colour)
            rr = r.r_array(t)
            key = (r.type, tuple(sorted((k, v) for k, v in r.params.items() if k in ("r0", "r1", "speed"))))
            if self.show_opts["setpoint"] and key not in drawn_r:
                drawn_r.add(key)
                self.p_dist.plot(t, rr, pen=pg.mkPen("#111827", width=1.2, style=Qt.DashLine),
                                 name="setpoint" if len(drawn_r) == 1 else None)
            if self.show_opts["measured"]:
                yt = r.true_distance(self.model)
                yy = y if yt is None else yt
                self.p_dist.plot(t, yy, pen=pg.mkPen(col, width=1.8),
                                 name=f"#{r.id} {r.preset or ''} {r.key_text()}".replace("  ", " "))
                self.p_err.plot(t, yy - rr, pen=pg.mkPen(col, width=1.4), name=f"#{r.id}")
            if self.show_opts["simulation"]:
                s = r.sim(self.model)
                if s is not None:
                    self.p_dist.plot(s[0], s[1], pen=pg.mkPen(col, width=1.2, style=Qt.DotLine))
            if self.show_opts["speed"]:
                self.p_speed.plot(t, u, pen=pg.mkPen(col, width=1.4), name=f"#{r.id}")
        if self.show_opts["simulation"]:
            self.p_dist.plot([], [], pen=pg.mkPen("#6b7280", width=1.2, style=Qt.DotLine), name="dotted: simulated")
        for p in (self.p_dist, self.p_speed, self.p_err):
            p.addItem(pg.InfiniteLine(pos=0, angle=90, pen=pg.mkPen("#111827", width=1, style=Qt.DotLine)))
            p.enableAutoRange()

    # ---------------------------------------------------------------- tool API
    def _on_gui(self, fn, timeout_s=30):
        done, box = threading.Event(), {}

        def call():
            try:
                box["r"] = fn()
            except Exception as e:      # noqa: BLE001
                box["e"] = e
            finally:
                done.set()
        self.gui_call.emit(call)
        if not done.wait(timeout_s):
            raise TimeoutError("the GUI did not answer (a file dialog open?)")
        if "e" in box:
            raise box["e"]
        return box["r"]

    def _register_tools(self):
        a, g = self.api.add, self._on_gui
        a("status", "Connection, live status, gains with margins, test parameters, reachable setpoints, runs.", {},
          lambda: g(self._api_status))
        a("ports", "Serial ports; the control node's (FTDI) are connected to automatically.", {},
          lambda: {"all": [p.device for p in serial.tools.list_ports.comports()], "node": self.node_ports()})
        a("connect", "Connect to the control node or the simulator (waits up to 5 s).", {"port": "str"}, self._api_connect)
        a("disconnect", "Close the port (sends stop first).", {}, lambda: g(self._api_disconnect))
        a("stop", "STOP: command 0 at once (aborts a test; what was recorded is kept).", {},
          lambda: g(self._stop_clicked))
        a("setup_check", "Reachable setpoints; homed=true ticks 'Drive homed, target fixed', which writes the stroke "
                         "(only after a person has homed the drive and fixed the target).",
          {"homed": "bool, optional", "stroke": "mm, optional"},
          lambda homed=None, stroke=None: g(lambda: self._api_setup(homed, stroke)))
        a("presets", "Presets from variants.json with their margins, and the plant they assume.", {},
          lambda: g(self._api_presets))
        a("set_gains", "Set Kp [1/s], Ti [s], Td [s] (or preset: 'A', 'Fast', ...); returns the margins.",
          {"Kp": "optional", "Ti": "optional", "Td": "s, optional", "preset": "str, optional",
           "predictor": "bool, optional (controller 1, Kalman)", "sigma_a": "mm/s^2, optional (Kalman)"},
          lambda **kw: g(lambda: self._api_set_gains(**kw)))
        a("margins", "Margins for these gains without changing the UI.", {"Kp": "1/s", "Ti": "s", "Td": "s"},
          lambda Kp, Ti=0.0, Td=0.0: g(lambda: self.model.margins({"Kp": Kp, "Ti": Ti, "Td": Td})))
        a("new_test", "Choose the test: step (r0, r1, after_s), ramp (r0, r1, speed, hold_s) or free (r0, duration_s; "
                      "0 = until stop_test); returns the check.",
          {"type": "step|ramp|free", "r0": "mm", "r1": "mm", "speed": "mm/s", "after_s": "s", "hold_s": "s",
           "duration_s": "s"}, lambda **kw: g(lambda: self._api_new_test(**kw)))
        a("start_test", "Start the test with the current gains (the rig moves!).", {}, lambda: g(self._api_start))
        a("stop_test", "End the running test normally (it is saved).", {}, lambda: g(self._api_stop_test))
        a("test_state", "Progress of the running test, or the result of the last one.", {}, lambda: g(self._api_state))
        a("runs", "All runs: gains, margins, metrics measured and simulated.", {}, lambda: g(self._table_rows))
        a("run_data", "Recorded samples of a run (t, y, r, u), subsampled to n points, and its metrics.",
          {"id": "int", "n": "int, default 300"}, lambda id, n=300: g(lambda: self._api_run_data(id, n)))
        a("select", "Show one run in detail (clears the overlay).", {"id": "int"}, lambda id: g(lambda: self._api_select(id)))
        a("overlay", "Overlay these runs; [] for the detail view.", {"ids": "list of int"},
          lambda ids: g(lambda: self._api_overlay(ids)))
        a("show", "Show or hide plot items.", {"measured": "bool", "setpoint": "bool", "simulation": "bool",
                                               "speed": "bool"}, lambda **kw: g(lambda: self._api_show(**kw)))
        a("tab", "Show Plots (0), Metrics (1) or Comparison (2).", {"index": "int"},
          lambda index: g(lambda: self.tabs.setCurrentIndex(int(index)) or int(index)))
        a("export_table", "Comparison table as CSV.", {"path": "str"}, lambda path: g(lambda: self.export_table(path)))
        a("export_plot", "The plots as PNG.", {"path": "str"}, lambda path: g(lambda: self.export_plot(path)))
        a("window", "Resize the window (logical px), e.g. for screenshots; 0 = maximised.", {"w": "int", "h": "int"},
          lambda w=0, h=0: g(lambda: self._api_window(w, h)))
        a("screenshot", "PNG of: window, plots, metrics, table, preset_popup (the preset list opened).",
          {"path": "str", "part": "str, default window"},
          lambda path, part="window": g(lambda: self._api_screenshot(path, part)))
        a("screen", "Show the Operate or Tuning screen.", {"name": "operate|tuning"},
          lambda name: g(lambda: (self._set_screen(name), self.screen)[1]))
        a("op_start", "Operate: run the servo at this desired distance until op_stop (the rig moves!).",
          {"setpoint": "mm, optional"}, lambda setpoint=None: g(lambda: self._api_op_start(setpoint)))
        a("op_stop", "Operate: stop (command 0); the LinMot stays where it is.", {},
          lambda: g(lambda: self._op_start_stop() if self.op_running else False))
        a("op_setpoint", "Operate: new desired distance (sent at once while running).", {"mm": "300-1000"},
          lambda mm: g(lambda: (self.op_sp.setValue(float(mm)), self.op_sp.value())[1]))
        a("op_home", "Operate: drive the LinMot back to 0 mm.", {}, lambda: g(self._op_home))
        a("op_state", "Operate: running, targets (measured), measurement progress, banner, log file, messages.", {},
          lambda: g(self._api_op_state))
        a("fw_gains", "Write the controller in the firmware (as the Controller dialog's OK; only while stopped), "
                      "then read it back.", {"Kp": "1/s", "Ti": "s", "Td": "s", "controller": "0 PID, 1 Kalman",
                                             "sigma_a": "mm/s^2, Kalman only", "Tf": "s, low-pass (PID), default 0.05"},
          lambda Kp, Ti=0.0, Td=0.0, controller=0, sigma_a=300.0, Tf=TF_FIXED: g(lambda: self.link.request(
              "write_gains", {"Kp": float(Kp), "Ti": float(Ti), "Td": float(Td), "controller": int(controller),
                              "sigma_a": float(sigma_a), "Tf": float(Tf)}) or True))
        a("op_measure", "Operate: run the Measure sequence (target placed and still; the rig moves!), ~21 s; "
                        "results in op_state.", {}, lambda: g(self._api_op_measure))
        a("sim_target", "Simulator only: put the target at this distance from the sensor [mm].", {"mm": "float"},
          lambda mm: g(lambda: self._api_sim_target(mm)))
        a("sim_target_motion", "Simulator only: a person moving the target (sine, amplitude mm, period s) or off.",
          {"on": "bool", "amplitude": "mm, default 60", "period": "s, default 4"},
          lambda on, amplitude=60.0, period=4.0: g(lambda: self._api_sim_motion(on, amplitude, period)))
        a("log", "Messages since index `since`.", {"since": "int, default 0"}, lambda since=0: g(lambda: self.log[since:]))
        a("quit", "Close the app (sends stop first).", {},
          lambda: g(lambda: (QtCore.QTimer.singleShot(200, self.close), True)[1]))

    def _api_status(self):
        return {"connected": self.connected_port, "live": self.live_status, "homed_ticked": self.cb_homed.isChecked(),
                "stroke_written": self.stroke_written, "running": self.running, "gains": self.gains(),
                "preset": self.preset_key(), "margins": self.cur_margins, "test": self.test_params(),
                "reach": self.reach(), "check": self.test_check.text(), "runs": len(self.runs),
                "selected": self.selected, "api_port": self.api_port}

    def _api_connect(self, port):
        if port.lower().startswith("sim"):
            port = SIMULATOR

        def go():
            if not self.connected_port and not self.connecting:
                self.connecting = port
                self.link.request("connect", port)
        self._on_gui(go)
        t_end = time.time() + 5
        while time.time() < t_end:
            if self.connected_port == port:
                return self._on_gui(self._api_status)
            time.sleep(0.05)
        raise TimeoutError(f"no connection to {port}; see log")

    def _api_disconnect(self):
        if self.connected_port:
            self.link.request("disconnect")
        return True

    def _api_op_measure(self):
        """The Measure sequence without the dialog: the target must already be placed."""
        reasons = self._op_reasons() + (["stop the servo first"] if self.op_running else [])
        rc = self.reach()
        if rc is None or not MEASURE_TARGET_MM[0] <= rc["home_mm"] <= MEASURE_TARGET_MM[1]:
            reasons.append(f"place the target {MEASURE_TARGET_MM[0]:.0f}-{MEASURE_TARGET_MM[1]:.0f} mm from the "
                           f"sensor (now {rc['home_mm']:.0f} mm)" if rc else "no distance")
        if reasons:
            raise RuntimeError("cannot measure: " + "; ".join(reasons))
        if not self._measure_start():
            raise RuntimeError("the servo did not start")
        return {"started": True, "takes_s": MEASURE_PLAN[-1][0]}

    def _api_setup(self, homed, stroke):
        if stroke is not None:
            self.sp_stroke.setValue(int(stroke))
        if homed is not None:
            self.cb_homed.setChecked(bool(homed))
        return {"reach": self.reach(), "homed_ticked": self.cb_homed.isChecked(), "stroke_written": self.stroke_written}

    def _api_presets(self):
        return {"file": str(self.model.path) if self.model.path else None, "K": self.model.K,
                "tau_design_s": self.model.tau_design, "tau_worst_s": self.model.tau_worst,
                "presets": {k: dict(v, margins=self.model.margins(v)) for k, v in self.model.variants.items()}}

    def _api_set_gains(self, Kp=None, Ti=None, Td=None, preset=None, predictor=None, sigma_a=None):
        if preset:
            i = self.preset.findData(preset)
            if i < 0:
                raise ValueError(f"no preset {preset!r}")
            self.preset.setCurrentIndex(i)
        if predictor is not None:                  # explicit values after the preset
            self.cb_pred.setChecked(bool(predictor))
        if sigma_a is not None:
            self.sp_sigma.setValue(float(sigma_a))
        for w, v, sc in [(self.sp_kp, Kp, 1), (self.sp_ti, Ti, 1), (self.sp_td, Td, 1000)]:
            if v is not None:
                w.setValue(float(v) * sc)
        return {"gains": self.gains(), "preset": self.preset_key(), "margins": self._update_margins()}

    def _api_new_test(self, type, r0=None, r1=None, speed=None, after_s=None, hold_s=None, duration_s=None):
        i = self.test_type.findData(type)
        if i < 0:
            raise ValueError("type: step, ramp or free")
        self.test_type.setCurrentIndex(i)
        for w, v in [(self.sp_r0, r0), (self.sp_r1, r1), (self.sp_v, speed), (self.sp_after, after_s),
                     (self.sp_hold, hold_s), (self.sp_free, duration_s)]:
            if v is not None:
                w.setValue(float(v))
        reasons = self._update_test_check()
        return {"test": self.test_params(), "reach": self.reach(), "can_run": not reasons, "reasons": reasons}

    def _api_start(self):
        if self.running:
            raise RuntimeError("a test is running")
        reasons = self._update_test_check()
        if reasons:
            raise RuntimeError("cannot run: " + "; ".join(reasons))
        self._run_clicked()
        return {"started": True, "test": self.test_params(), "gains": self.gains()}

    def _api_stop_test(self):
        if not self.running:
            return False
        self._run_clicked()
        return True

    def _api_state(self):
        last = self.runs[max(self.runs)] if self.runs else None
        return {"running": self.running, "phase": self.run_phase.text(),
                "recorded": len(self.live["rows"]) if self.live else None,
                "last_run": None if last is None else {"id": last.id, "type": last.type, "ended": last.ended,
                                                       "preset": last.preset, "metrics": last.metrics,
                                                       "sim_metrics": last.sim_metrics, "warnings": last.warnings,
                                                       "samples": int(len(last.rec)),
                                                       "seconds": float(last.rec[-1, 0] - last.rec[0, 0])
                                                       if len(last.rec) else 0,
                                                       "file": str(last.path) if last.path else None}}

    def _api_run_data(self, rid, n):
        r = self.runs[int(rid)]
        t = r.rec[:, 0]
        idx = np.linspace(0, len(t) - 1, min(int(n), len(t))).astype(int) if len(t) else []
        rr = r.r_of(t)
        return {"id": r.id, "type": r.type, "gains": r.gains, "margins": r.margins, "metrics": r.metrics,
                "sim_metrics": r.sim_metrics, "t": [round(float(t[i]), 3) for i in idx],
                "y": [None if not np.isfinite(r.rec[i, 1]) else float(r.rec[i, 1]) for i in idx],
                "r": [float(rr[i]) for i in idx], "u": [float(r.rec[i, 4]) for i in idx]}

    def _api_select(self, rid):
        self._api_overlay([])
        self._select(int(rid))
        return self.selected

    def _api_overlay(self, ids):
        ids = [int(i) for i in ids]
        self.run_list.blockSignals(True)
        for i in range(self.run_list.count()):
            it = self.run_list.item(i)
            it.setCheckState(Qt.Checked if it.data(Qt.UserRole) in ids else Qt.Unchecked)
        self.run_list.blockSignals(False)
        self._list_checked(None)
        return self.overlay_ids

    def _api_show(self, **kw):
        for k, v in kw.items():
            if k in self.show_boxes:
                self.show_boxes[k].setChecked(bool(v))
        return self.show_opts

    def _api_window(self, w, h):
        if not w or not h:
            self.showMaximized()
        else:
            self.showNormal()
            self.resize(int(w), int(h))
        QtWidgets.QApplication.processEvents()
        return [self.width(), self.height()]

    def _api_screenshot(self, path, part="window"):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        QtWidgets.QApplication.processEvents()
        if part == "preset_popup":
            self.preset.showPopup()
            for _ in range(5):
                QtWidgets.QApplication.processEvents()
                time.sleep(0.05)
            self.preset.view().window().grab().save(str(path))
            self.preset.hidePopup()
            return str(path)
        widgets = {"window": self, "plots": self.plots, "metrics": self.met_table, "table": self.table,
                   "operate_plot": self.op_plot}
        if part not in widgets:
            raise ValueError("part: window, plots, metrics, table or preset_popup")
        if part in ("metrics", "table"):
            self.tabs.setCurrentIndex(1 if part == "metrics" else 2)
            QtWidgets.QApplication.processEvents()
        widgets[part].grab().save(str(path))
        return str(path)

    def _api_op_start(self, setpoint):
        if setpoint is not None:
            self.op_sp.setValue(float(setpoint))
        if self.op_running:
            raise RuntimeError("already running")
        if not self._op_start_stop():
            raise RuntimeError("cannot start: " + "; ".join(self._op_reasons()))
        return {"started": True, "setpoint": self.op_sp.value(), "file": self.op_session_file}

    def _api_op_state(self):
        a = np.array(self.op_buf, dtype=float) if self.op_buf else None
        return {"running": self.op_running, "banner": self.op_warn_text or "",
                "targets": {k: v.text() for k, v in self.op_t.items()}, "measured": self.op_measured.text(),
                "results": self.op_results, "firmware_gains": self.fw_gains, "measuring": self.measure_progress(),
                "measure_result": self.measure_result, "samples": 0 if a is None else len(a),
                "file": self.op_session_file, "last": self.op_last, "linmot_mm": self.live_status.get("linmot_mm"),
                "log": self.log[-10:]}

    def _sim(self):
        s = self.link.link
        if not isinstance(s, SimServo):
            raise RuntimeError("only with the simulator")
        return s

    def _api_sim_target(self, mm):
        s = self._sim()
        s._target_distance = float(mm) - s.direction * s.K * s._physical()
        return {"target_mm": float(mm)}

    def _api_sim_motion(self, on, amplitude, period):
        s = self._sim()
        a, T = float(amplitude), float(period)
        s._motion = (lambda t: a * math.sin(2 * math.pi * t / T), s.clock()) if on else None
        return bool(on)

    def closeEvent(self, e):
        self.link.shutdown()
        self.api.stop()
        super().closeEvent(e)


def main():
    global DATA_DIR, OP_DIR
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sim", action="store_true", help="connect to the simulator at start")
    ap.add_argument("--api-port", type=int, default=API_PORT, help=f"local tool API port (default {API_PORT})")
    ap.add_argument("--data", default=str(DATA_DIR), help=f"folder for the run files (default {DATA_DIR})")
    ap.add_argument("--size", default="", help="window size WxH in logical px (default: maximised)")
    args = ap.parse_args()
    DATA_DIR = Path(args.data)
    OP_DIR = DATA_DIR.parent / "operate"
    QtWidgets.QApplication.setHighDpiScaleFactorRoundingPolicy(Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    app = QtWidgets.QApplication(sys.argv)
    app.styleHints().setColorScheme(Qt.ColorScheme.Light)   # light title bars and dialogs under a dark Windows theme
    app.setStyle("Fusion")
    app.setFont(QtGui.QFont("Segoe UI", 9))
    tmp = Path(tempfile.gettempdir())
    check = tmp / "ele340_step_check.svg"
    check.write_text('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 16 16"><path d="M3.5 8.5l3 3 6-7" '
                     'fill="none" stroke="white" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"/></svg>')
    arrows = {}
    for name, d in [("up", "M3 10l5-5 5 5"), ("down", "M3 6l5 5 5-5")]:
        p = tmp / f"ele340_step_{name}.svg"
        p.write_text(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 16 16"><path d="{d}" fill="none" '
                     f'stroke="#4b5563" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/></svg>')
        arrows[name] = p.as_posix()
    style = (STYLE.replace("CHECK_SVG", check.as_posix()).replace("UP_SVG", arrows["up"])
             .replace("DOWN_SVG", arrows["down"]).replace("font-size: 10pt", "font-size: 9pt")
             .replace("font-size: 15pt", "font-size: 12pt").replace("font-size: 20pt", "font-size: 14pt"))
    app.setStyleSheet(style +
                      f"QTabWidget::pane {{ border: none; }}"
                      f"QTabBar::tab {{ background: #eef2f7; color: {INK}; border: 1px solid #e3e7ee; border-bottom: none;"
                      f" border-top-left-radius: 7px; border-top-right-radius: 7px; padding: 5px 14px; margin-right: 3px; }}"
                      f"QTabBar::tab:selected {{ background: #ffffff; color: {ACCENT}; font-weight: 600; }}"
                      f"QScrollBar:horizontal {{ background: #f3f5f9; height: 12px; border: none; }}"
                      f"QScrollBar:vertical {{ background: #f3f5f9; width: 12px; border: none; }}"
                      f"QScrollBar::handle {{ background: #c7ced9; border-radius: 5px; min-width: 30px; min-height: 30px; }}"
                      f"QScrollBar::add-line, QScrollBar::sub-line {{ width: 0px; height: 0px; }}"
                      f"QPushButton {{ padding: 4px 10px; }} QLabel#badge {{ padding: 3px 8px; }}"
                      f"QPushButton#modeBtn {{ padding: 5px 16px; border-radius: 7px; }}"
                      f"QPushButton#modeBtn:checked {{ background: {ACCENT}; color: white; border: none; font-weight: 600; }}")
    w = MainWindow(args.api_port, args.sim)
    if args.size:
        wd, ht = (int(x) for x in args.size.lower().split("x"))
        w.resize(wd, ht)
        w.show()
    else:
        w.showMaximized()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
