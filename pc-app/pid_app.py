"""Closed-loop PID tests of the servo: gains with live stability margins, setpoint step, moving target and free run,
recorded by the control node, metrics against the simulation, comparison of runs.

    python pid_app.py [--sim] [--api-port 8773] [--data DIR]

The gains, presets and margins use the newest data/model/<date>/variants.json (control_model.py). Runs are saved to
data/pid/<date>/. --sim connects to the simulator at start. The app serves its functions as tools on
http://127.0.0.1:8773 (api_server.py; api_call.py --port 8773).
"""

import argparse
import csv
import datetime
import json
import math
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
from servo_link import (COMMAND_OPEN_LOOP, COMMAND_RUN, COMMAND_STOP, STATE_ESTOP, STATE_NAMES, STATE_OPEN_LOOP,
                        STATE_STOPPED, upload_recording)
from servo_sim import SimServo
from step_app import (ACCENT, DANGER, DIST_VALID, INK, MUTED, OK, READ_DELAY_S, RUN_COLOURS, SIMULATOR, STYLE, WARN,
                      LinkThread, RunAborted, StepCard, banner, fmt, muted)

API_PORT = 8773
HERE = Path(__file__).resolve().parent
DATA_DIR = HERE / "data" / "pid"
MODEL_DIR = HERE / "data" / "model"
STROKE_DEFAULT = 210
SETUP_MM = (700, 800)       # target distance at the homed position: setpoints 600-750 need 0-200 mm of travel
SETUP_TOLERANCE_MM = 20
TRAVEL_MAX_MM = STROKE_DEFAULT - 5
TF_FIXED = 0.05             # D filter [s], not in the UI
PRE_S, STEP_POST_S, FREE_S, RAMP_HOLD_S, RAMP_POST_S = 1.0, 5.0, 8.0, 1.0, 1.5
SETTLE_TOL_MM, SETTLE_HOLD_S, SETTLE_TIMEOUT_S = 3.0, 0.5, 5.0
TYPES = {"step": "Setpoint step", "ramp": "Moving target", "free": "Free run"}
REC_COLUMNS = ["t_s", "distance_mm", "voltage_v", "linmot_mm", "speed_cmd_mm_s"]


def pm_colour(pm_deg):
    if pm_deg is None or not math.isfinite(pm_deg):
        return MUTED
    return OK if pm_deg >= 45 else WARN if pm_deg >= 30 else DANGER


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
        self.tau_pess = self.tau_mean + 2 * self.tau_std + cm.TS / 2

    def margins(self, g):
        v = {"Kp": g["Kp"], "Ti": g["Ti"], "Td": g["Td"], "Tf": TF_FIXED}
        if g["Kp"] <= 0:
            return None
        m = cm.margins(v, self.K, self.tau_design)
        pess = cm.margins(v, self.K, self.tau_pess)["pm"]
        f = lambda x: None if x is None or not math.isfinite(x) else float(x)
        return {"pm_deg": f(m["pm"]), "gm": f(m["gm"]), "gm_db": f(20 * math.log10(m["gm"])) if m["gm"] > 0 and
                math.isfinite(m["gm"]) else None, "wc_rad_s": f(m["wc"]), "fc_hz": f(m["wc"] / (2 * math.pi)),
                "dm_s": f(m["dm"]), "pm_pess_deg": f(pess), "K": self.K, "tau_design_s": self.tau_design,
                "tau_pess_s": self.tau_pess}

    def simulate(self, g, r_of, r0, t0, t1):
        """Noise-free simulation of the loop (control_model.simulate) from t0 to t1 (t = 0 at the test start), the
        plant at the measured mean dead time. Returns t, the real distance (no sensor), u every 10 ms."""
        v = {"Kp": g["Kp"], "Ti": g["Ti"], "Td": g["Td"], "Tf": TF_FIXED}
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
        """Setpoint at time(s) t from the schedule."""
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

    def gains_text(self):
        g = self.gains
        s = f"Kp {g['Kp']:.2f}  Ti {g['Ti']:.3f}  Td {1000 * g['Td']:.0f} ms"
        return s

    def title(self):
        p = self.params
        if self.type == "step":
            return f"Step {p['r0']:.0f}→{p['r1']:.0f} mm"
        if self.type == "ramp":
            return f"Moving target {p['r0']:.0f}↔{p['r1']:.0f} mm at {p['speed']:.0f} mm/s"
        return f"Free run at {p['r0']:.0f} mm"

    def key_text(self, which="metrics"):
        field, label, unit, _ = pm.KEY[self.type]
        v = getattr(self, which).get(field)
        if v is None:
            return f"{label} –"
        return f"{label} {1000 * v:.0f} ms" if unit == "s" else f"{label} {v:.1f} {unit}"

    def label(self):
        preset = f"  ·  {self.preset}" if self.preset else ""
        s = f"#{self.id}   {self.title()}{preset}   ·   {self.ended}"
        s += f"\n{self.gains_text()}"
        if self.metrics:
            s += f"\n{self.key_text()} (sim {self.key_text('sim_metrics').split(' ', 1)[-1]})" if self.type != "free" \
                else f"\n{self.key_text()}"
        return s

    def sim(self, model):
        """Cached simulation of this run's test with its gains."""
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
        r = self.r_of(t) if self.type != "ramp" else np.array([self.r_fun()(x) for x in t])
        if self.type == "ramp":
            d = abs(p["r1"] - p["r0"]) / p["speed"]
            ramps = [(0.0, d), (d + RAMP_HOLD_S, 2 * d + RAMP_HOLD_S)]
            return pm.ramp_metrics(t, y, r, ramps, d + RAMP_HOLD_S)
        m = t >= 0
        return pm.free_metrics(y[m], r[m], u[m])

    def to_json(self):
        return {"version": 1, "id": self.id, "created": self.created, "type": self.type, "params": self.params,
                "gains": self.gains, "preset": self.preset,
                "plant": self.plant, "margins": self.margins, "ended": self.ended, "warnings": self.warnings,
                "metrics": self.metrics, "sim_metrics": self.sim_metrics,
                "setpoint_schedule": {"note": "setpoint writes [t s, r mm]; r holds until the next write",
                                      "rows": self.schedule},
                "recording": {"note": "recorded by the control node, one sample per 10 ms frame; t = 0 at the test "
                                      "start (REG_REC_EVENT_MS of the first setpoint write); distance null = invalid",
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
    """step_app's link thread (connect, status, stroke, stop) plus the closed-loop tests."""

    SIM_KW = {"target_distance_mm": 780}

    def _handle(self, cmd):
        if cmd[0] == "test":
            self._run_pid_test(cmd[1])
        else:
            super()._handle(cmd)

    def _run_pid_test(self, p):
        link = self.link
        if link is None:
            self.run_done.emit({"ok": False, "warnings": ["not connected"]})
            return
        self.busy = True
        self.stop_flag.clear()
        t0 = time.perf_counter()
        polls, batch = [], []
        S = {"phase": "start", "t_test": None, "recording": False, "rec": None, "event": None, "schedule": [],
             "warnings": [], "ended": "", "last": None}
        last_emit = [0.0]
        expect = [COMMAND_RUN]

        def emit(force=False):
            now = time.perf_counter()
            if force or now - last_emit[0] > 0.05:
                last_emit[0] = now
                if batch:
                    self.samples.emit(list(batch))
                    batch.clear()
                d = S["last"] or {}
                self.progress.emit({"phase": S["phase"], "elapsed_s": now - t0, "state": d.get("state"),
                                    "distance_mm": d.get("distance_mm"), "linmot_mm": d.get("linmot_mm"),
                                    "since_test_s": None if S["t_test"] is None else now - t0 - S["t_test"],
                                    "duration_s": p["duration_s"]})

        def poll(check=True):
            ts = time.perf_counter()
            d = link.read_fast()
            row = [ts - t0 + READ_DELAY_S, d["distance_mm"], d["linmot_mm"], d["state"]]
            polls.append(row)
            batch.append(row)
            S["last"] = d
            emit()
            if check:
                if self.stop_flag.is_set():
                    link.set_command(COMMAND_STOP)
                    raise RunAborted("stopped by the user")
                if d["state"] != expect[0]:
                    raise RunAborted("emergency stop (SW1)" if d["state"] == STATE_ESTOP else
                                     f"the control node left the mode (state {STATE_NAMES.get(d['state'], d['state'])})")
            rest = 0.010 - (time.perf_counter() - ts)
            if rest > 0:
                time.sleep(rest)
            return d

        def wait(seconds, check=True):
            t_end = time.perf_counter() + seconds
            while time.perf_counter() < t_end:
                poll(check)

        def finish_recording():
            if S["recording"]:
                S["recording"] = False
                link.rec_stop()
                st = link.rec_status()
                S["phase"] = "upload"
                emit(True)
                S["rec"] = upload_recording(link, st["count"])

        g = p["gains"]
        try:
            st = link.read_status()
            if st.state != STATE_STOPPED:
                raise RunAborted(f"the control node is {st.state_name}; it must be stopped")
            link.set_pid(g["Kp"], g["Ti"], g["Td"], TF_FIXED)
            link.set_setpoint(p["r0"])
            link.set_command(COMMAND_RUN)
            S["phase"] = "start"
            t_c = time.perf_counter()
            d = poll(False)
            while d["state"] != COMMAND_RUN and time.perf_counter() - t_c < 0.2:
                d = poll(False)
            if d["state"] != COMMAND_RUN:
                raise RunAborted("running (command 1) refused: e-stop active, stroke not written since power-up, "
                                 "or no calibration curve")
            S["phase"] = "settle"
            # settled: over the last SETTLE_HOLD_S the mean distance is within SETTLE_TOL_MM of r0 (single frames
            # are too noisy) and the LinMot has moved less than 5 mm (the noise alone moves it a few mm)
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
                    S["warnings"].append(f"not settled at {p['r0']:.0f} mm within {SETTLE_TIMEOUT_S:.0f} s "
                                         "(target too close or too far?)")
                    break
            link.rec_start()
            S["recording"] = True
            S["phase"] = "test"
            if p["type"] == "free":
                if isinstance(link, SimServo):          # the simulator's "person": a slow back-and-forth motion
                    link.set_target_motion(lambda t: 40.0 * math.sin(2 * math.pi * 0.25 * t) +
                                           15.0 * math.sin(2 * math.pi * 0.7 * t))
                S["t_test"] = time.perf_counter() - t0
                S["event"] = 0
                S["schedule"] = [[-1e9, p["r0"]]]
                wait(FREE_S)
                if isinstance(link, SimServo):
                    link.set_target_motion(None)
            else:
                wait(PRE_S)
                if p["type"] == "step":
                    link.set_setpoint(p["r1"])
                    S["t_test"] = time.perf_counter() - t0
                    S["event"] = link.rec_status()["event_ms"]
                    S["schedule"] = [[-1e9, p["r0"]], [0.0, p["r1"]]]
                    wait(STEP_POST_S)
                else:
                    S["schedule"] = [[-1e9, p["r0"]]]
                    self._ramp(link, p, S, poll, t0)
            finish_recording()
            S["phase"] = "back"
            link.set_command(COMMAND_STOP)
            self._way_back(link, poll, expect, S)
            S["ended"] = "done"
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
            emit(True)
        self.run_done.emit({"ok": S["event"] is not None and S["rec"] is not None and len(S["rec"]) > 10,
                            "params": p, "rec": S["rec"], "event_ms": S["event"], "schedule": S["schedule"],
                            "ended": S["ended"], "warnings": S["warnings"], "port": self.port})

    def _ramp(self, link, p, S, poll, t0):
        """Setpoint ramp r0 -> r1 at `speed`, hold, back to r0, then still; writes whenever the whole-mm value
        changes. t = 0 at the first write; its recorder time is REG_REC_EVENT_MS, later writes use PC time."""
        r0, r1, v = p["r0"], p["r1"], p["speed"]
        d = abs(r1 - r0) / v
        total = 2 * d + RAMP_HOLD_S + RAMP_POST_S

        def r_at(t):
            if t < d:
                return r0 + (r1 - r0) * t / d
            if t < d + RAMP_HOLD_S:
                return r1
            if t < 2 * d + RAMP_HOLD_S:
                return r1 + (r0 - r1) * (t - d - RAMP_HOLD_S) / d
            return r0
        t_start = time.perf_counter()
        last = None
        while True:
            t = time.perf_counter() - t_start
            if t > total:
                break
            r = int(round(r_at(t)))
            if r != last:
                tw = time.perf_counter()
                link.set_setpoint(r)
                if last is None:
                    S["t_test"] = tw - t0
                    S["event"] = link.rec_status()["event_ms"]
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


# ====================================================================================== main window
class MainWindow(QtWidgets.QMainWindow):
    gui_call = Signal(object)

    def __init__(self, api_port=API_PORT, auto_sim=False):
        super().__init__()
        self.setWindowTitle("ELE340 servo: closed-loop PID tests")
        self.resize(1600, 960)
        self.model = Model()
        self.runs = {}
        self.selected = None
        self.overlay_ids = []
        self.live = None
        self.live_status = {}
        self.connected_port = None
        self.stroke_written = None
        self.running = False
        self.current_step = 0
        self.log = []
        self.show_opts = {"measured": True, "setpoint": True, "simulation": True, "speed": True}

        self.link = PidLink()
        self.link.status.connect(self._on_status)
        self.link.connected.connect(self._on_connected)
        self.link.disconnected.connect(self._on_disconnected)
        self.link.failed.connect(lambda m: (self._message("error", f"Connection failed: {m}"), self._reset_connect()))
        self.link.progress.connect(self._on_progress)
        self.link.samples.connect(self._on_samples)
        self.link.run_done.connect(self._on_run_done)
        self.link.message.connect(self._message)
        self.link.stroke_done.connect(self._on_stroke_done)
        self.link.start()
        self.gui_call.connect(lambda fn: fn(), Qt.QueuedConnection)

        self._build()
        self._load_today()
        self._refresh_ports()
        if self.model.variants:
            self.preset.setCurrentIndex(1)          # variant A
        self._update_margins()
        self._update_test_check()
        self._set_step(0)
        self._redraw()

        self.api = ToolServer(api_port)
        self._register_tools()
        try:
            self.api.start()
            self.api_port = api_port
            self.statusBar().showMessage(f"Tool API on http://127.0.0.1:{api_port}  (GET /tools)")
        except OSError as e:
            self.api_port = None
            self._message("warn", f"Tool API not started on port {api_port}: {e}")
        if auto_sim:
            self.port_combo.setCurrentText(SIMULATOR)
            self._connect_clicked()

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
        split.setHandleWidth(6)
        split.addWidget(self._build_left())
        split.addWidget(self._build_center())
        split.addWidget(self._build_right())
        split.setStretchFactor(1, 1)
        split.setSizes([360, 820, 420])
        wrap = QtWidgets.QWidget()
        wl = QtWidgets.QVBoxLayout(wrap)
        wl.setContentsMargins(10, 10, 10, 10)
        wl.addWidget(split)
        outer.addWidget(wrap, 1)
        self.setStatusBar(QtWidgets.QStatusBar())

    def _build_topbar(self):
        bar = QtWidgets.QFrame()
        bar.setObjectName("topbar")
        lay = QtWidgets.QHBoxLayout(bar)
        lay.setContentsMargins(16, 10, 16, 10)
        lay.setSpacing(10)
        titles = QtWidgets.QVBoxLayout()
        titles.setSpacing(0)
        t = QtWidgets.QLabel("PID tests")
        t.setObjectName("appTitle")
        s = QtWidgets.QLabel("Closed loop: margins, responses, comparison")
        s.setObjectName("appSub")
        titles.addWidget(t)
        titles.addWidget(s)
        lay.addLayout(titles)
        lay.addSpacing(24)
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(170)
        lay.addWidget(self.port_combo)
        rb = QtWidgets.QPushButton("Refresh")
        rb.clicked.connect(self._refresh_ports)
        lay.addWidget(rb)
        self.btn_connect = QtWidgets.QPushButton("Connect")
        self.btn_connect.setObjectName("primary")
        self.btn_connect.clicked.connect(self._connect_clicked)
        lay.addWidget(self.btn_connect)
        lay.addSpacing(12)
        self.badges = {}
        for key, title in [("state", "State"), ("distance", "Distance"), ("linmot", "LinMot"), ("fps", "Frames")]:
            b = QtWidgets.QLabel(f"{title}  –")
            b.setObjectName("badge")
            b.setTextFormat(Qt.RichText)
            self.badges[key] = (b, title)
            lay.addWidget(b)
        lay.addStretch(1)
        self.btn_stop = QtWidgets.QPushButton("■  STOP")
        self.btn_stop.setObjectName("danger")
        self.btn_stop.setToolTip("Command 0: the LinMot stops at once (SW1 on the control node does the same)")
        self.btn_stop.clicked.connect(self._stop_clicked)
        lay.addWidget(self.btn_stop)
        return bar

    def _build_left(self):
        panel = QtWidgets.QFrame()
        panel.setObjectName("panel")
        panel.setMinimumWidth(340)
        lay = QtWidgets.QVBoxLayout(panel)
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(8)
        h = QtWidgets.QLabel("Runs")
        h.setObjectName("sectionTitle")
        lay.addWidget(h)
        lay.addWidget(muted("Click a run to see it; tick runs to overlay them. The table tab compares all runs."))
        self.run_list = QtWidgets.QListWidget()
        self.run_list.setWordWrap(True)
        self.run_list.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.run_list.itemSelectionChanged.connect(self._list_selection)
        self.run_list.itemChanged.connect(self._list_checked)
        lay.addWidget(self.run_list, 1)
        row = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("Open…")
        b.clicked.connect(self._open_clicked)
        row.addWidget(b)
        b = QtWidgets.QPushButton("Remove")
        b.setToolTip("Remove from the list (the file stays)")
        b.clicked.connect(self._remove_clicked)
        row.addWidget(b)
        b = QtWidgets.QPushButton("Export table…")
        b.clicked.connect(self._export_table_clicked)
        row.addWidget(b)
        lay.addLayout(row)
        return panel

    def _build_center(self):
        panel = QtWidgets.QFrame()
        panel.setObjectName("panel")
        lay = QtWidgets.QVBoxLayout(panel)
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(6)
        self.tabs = QtWidgets.QTabWidget()
        lay.addWidget(self.tabs)
        # plots tab
        pw = QtWidgets.QWidget()
        pl = QtWidgets.QVBoxLayout(pw)
        pl.setContentsMargins(0, 6, 0, 0)
        self.plot_title = QtWidgets.QLabel("No run yet")
        self.plot_title.setObjectName("sectionTitle")
        pl.addWidget(self.plot_title)
        head = QtWidgets.QHBoxLayout()
        head.addWidget(QtWidgets.QLabel("Show:"))
        self.show_boxes = {}
        for key, title in [("measured", "Measured"), ("setpoint", "Setpoint"), ("simulation", "Simulation"),
                           ("speed", "Speed plot")]:
            cb = QtWidgets.QCheckBox(title)
            cb.setChecked(self.show_opts[key])
            cb.toggled.connect(lambda on, k=key: self._show_toggled(k, on))
            self.show_boxes[key] = cb
            head.addWidget(cb)
        head.addStretch(1)
        b = QtWidgets.QPushButton("Save PNG…")
        b.clicked.connect(self._export_plot_clicked)
        head.addWidget(b)
        pl.addLayout(head)
        pg.setConfigOptions(antialias=True, background="w", foreground="#374151")
        self.plots = QtWidgets.QSplitter(Qt.Vertical)
        self.p_dist, self.p_speed, self.p_err = pg.PlotWidget(), pg.PlotWidget(), pg.PlotWidget()
        for p, ylab in [(self.p_dist, "distance y [mm]"), (self.p_speed, "speed [mm/s]"), (self.p_err, "e = y − r [mm]")]:
            p.showGrid(x=True, y=True, alpha=0.15)
            p.setLabel("left", ylab)
            p.setLabel("bottom", "time t [s]  (0 = step or ramp start)")
            p.getAxis("left").setWidth(60)
            self.plots.addWidget(p)
        self.p_speed.setXLink(self.p_dist)
        self.p_err.setXLink(self.p_dist)
        self.plots.setSizes([480, 230, 230])
        pl.addWidget(self.plots, 1)
        kw = dict(labelTextSize="9pt", brush=pg.mkBrush(255, 255, 255, 215), pen=pg.mkPen("#e3e7ee"))
        self.legends = [self.p_dist.addLegend(offset=(-10, 10), **kw), self.p_speed.addLegend(offset=(-10, 10), **kw),
                        self.p_err.addLegend(offset=(-10, 10), **kw)]
        for lg in self.legends[1:]:
            lg.setColumnCount(2)
        self.tabs.addTab(pw, "Plots")
        # table tab
        tw = QtWidgets.QWidget()
        tl = QtWidgets.QVBoxLayout(tw)
        tl.setContentsMargins(0, 6, 0, 0)
        tl.addWidget(muted("Measured / simulated (control_model.simulate with the run's gains, no noise). PM at the "
                           "design dead time. Times in ms."))
        self.table = QtWidgets.QTableWidget(0, 0)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        tl.addWidget(self.table, 1)
        self.tabs.addTab(tw, "Comparison table")
        return panel

    def _build_right(self):
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        holder = QtWidgets.QWidget()
        holder.setObjectName("root")
        lay = QtWidgets.QVBoxLayout(holder)
        lay.setContentsMargins(2, 0, 6, 0)
        lay.setSpacing(10)
        self.cards = []

        # 0 setup
        c = StepCard("0", "Set up the rig")
        c.body.addWidget(muted(
            "1. Press <b>Home</b> on the LinMot drive.<br>"
            f"2. Fix the target about <b>{SETUP_MM[0]}–{SETUP_MM[1]} mm</b> in front of the sensor. Why: the LinMot "
            "moves the sensor towards the target, so setpoints of 600–750 mm then need 0–200 mm of travel, inside "
            "the stroke.<br>3. Keep a hand near <b>SW1</b>."))
        row = QtWidgets.QHBoxLayout()
        self.setup_dot = QtWidgets.QLabel("●")
        self.setup_dot.setStyleSheet(f"color: {MUTED}; font-size: 20pt;")
        row.addWidget(self.setup_dot)
        self.setup_value = QtWidgets.QLabel("– mm")
        self.setup_value.setObjectName("bigValue")
        row.addWidget(self.setup_value)
        self.setup_hint = muted("not connected")
        row.addWidget(self.setup_hint, 1)
        c.body.addLayout(row)
        form = QtWidgets.QFormLayout()
        self.sp_stroke = self._spin(50, 1000, STROKE_DEFAULT, 5, " mm")
        form.addRow("Stroke", self.sp_stroke)
        c.body.addLayout(form)
        self.cb_homed = QtWidgets.QCheckBox("Drive homed and target placed")
        self.cb_homed.toggled.connect(self._homed_toggled)
        c.body.addWidget(self.cb_homed)
        c.body.addWidget(muted("Ticking it writes the stroke: the LinMot's position becomes the zero, soft limits "
                               "0 to stroke − 5 mm."))
        self.cards.append(c)

        # 1 controller
        c = StepCard("1", "Controller")
        self.preset = QtWidgets.QComboBox()
        self.preset.addItem("Custom")
        for k, v in self.model.variants.items():
            self.preset.addItem(f"{k}: {v['name']}", k)
        self.preset.currentIndexChanged.connect(self._preset_chosen)
        c.body.addWidget(self.preset)
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        self.sp_kp = self._dspin(0.0, 50.0, 7.38, 0.1, " 1/s", 3)
        self.sp_ti = self._dspin(0.0, 10.0, 0.533, 0.01, " s", 3)
        self.sp_td = self._dspin(0.0, 500.0, 0.0, 1.0, " ms", 1)
        for i, (name, w, tip) in enumerate([("Kp", self.sp_kp, "proportional gain"),
                                            ("Ti", self.sp_ti, "integral time; 0 = no I"),
                                            ("Td", self.sp_td, "derivative time; 0 = no D")]):
            lbl = QtWidgets.QLabel(name)
            lbl.setToolTip(tip)
            w.setToolTip(tip)
            grid.addWidget(lbl, i // 2, 2 * (i % 2))
            grid.addWidget(w, i // 2, 2 * (i % 2) + 1)
            w.valueChanged.connect(self._gains_edited)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        c.body.addLayout(grid)
        self.tf_note = muted(f"The D term uses the measurement filtered with Tf = {1000 * TF_FIXED:.0f} ms.")
        c.body.addWidget(self.tf_note)
        mt = QtWidgets.QLabel("Stability margins")
        mt.setObjectName("stepTitle")
        c.body.addWidget(mt)
        mg = QtWidgets.QGridLayout()
        mg.setHorizontalSpacing(14)
        mg.setVerticalSpacing(3)
        self.m_labels = {}
        for i, (k, title) in enumerate([("pm", "Phase margin PM"), ("gm", "Gain margin GM"), ("wc", "Crossover ω<sub>c</sub>"),
                                        ("dm", "Delay margin"), ("pess", "PM at τ = –")]):
            t = QtWidgets.QLabel(title)
            mg.addWidget(t, i, 0)
            v = QtWidgets.QLabel("–")
            v.setStyleSheet("font-weight: 600;")
            mg.addWidget(v, i, 1)
            self.m_labels[k] = (t, v)
        c.body.addLayout(mg)
        src = self.model.path.parent.name + "/variants.json" if self.model.path else "defaults (no variants.json)"
        self.model_note = muted(
            f"L(s) = C(s) K e<sup>−τs</sup>/s with K = {self.model.K:.3f}, design τ = {1000 * self.model.tau_design:.1f} ms "
            f"(mean + 1σ + Ts/2); pessimistic τ = {1000 * self.model.tau_pess:.0f} ms (mean + 2σ + Ts/2). From "
            f"data/model/{src}. Green ≥ 45°, orange 30–45°, red &lt; 30°.")
        c.body.addWidget(self.model_note)
        self.cards.append(c)

        # 2 test
        c = StepCard("2", "Test")
        self.test_type = QtWidgets.QComboBox()
        for k, v in TYPES.items():
            self.test_type.addItem(v, k)
        self.test_type.currentIndexChanged.connect(self._type_changed)
        c.body.addWidget(self.test_type)
        self.test_form = QtWidgets.QFormLayout()
        self.sp_r0 = self._spin(300, 1000, 700, 5, " mm")
        self.sp_r1 = self._spin(300, 1000, 650, 5, " mm")
        self.sp_v = self._spin(10, 200, 100, 10, " mm/s")
        self.lbl_r0, self.lbl_r1, self.lbl_v = QtWidgets.QLabel("From r₀"), QtWidgets.QLabel("To r₁"), \
            QtWidgets.QLabel("Speed")
        self.test_form.addRow(self.lbl_r0, self.sp_r0)
        self.test_form.addRow(self.lbl_r1, self.sp_r1)
        self.test_form.addRow(self.lbl_v, self.sp_v)
        c.body.addLayout(self.test_form)
        self.type_note = muted("")
        c.body.addWidget(self.type_note)
        self.test_check = QtWidgets.QLabel()
        self.test_check.setObjectName("banner")
        self.test_check.setWordWrap(True)
        c.body.addWidget(self.test_check)
        for w in (self.sp_r0, self.sp_r1, self.sp_v):
            w.valueChanged.connect(self._update_test_check)
        self.btn_run = QtWidgets.QPushButton("▶  Run test")
        self.btn_run.setObjectName("primary")
        self.btn_run.clicked.connect(self._run_clicked)
        c.body.addWidget(self.btn_run)
        self.cards.append(c)

        # 3 run
        c = StepCard("3", "Run")
        c.body.addWidget(muted("Gains and setpoint r₀ are written, running starts and waits until the mean distance "
                               "over 0.5 s is within 3 mm of r₀ and the LinMot stands still. Then the control node records the test; afterwards the "
                               "app uploads the recording and drives the LinMot back to 0 mm."))
        self.run_phase = QtWidgets.QLabel("Waiting")
        self.run_phase.setObjectName("stepTitle")
        c.body.addWidget(self.run_phase)
        self.run_bar = QtWidgets.QProgressBar()
        self.run_bar.setRange(0, 1000)
        self.run_bar.setFormat("%p %")
        c.body.addWidget(self.run_bar)
        self.run_info = muted("")
        c.body.addWidget(self.run_info)
        self.run_banner = QtWidgets.QLabel()
        self.run_banner.setObjectName("banner")
        self.run_banner.setWordWrap(True)
        self.run_banner.setVisible(False)
        c.body.addWidget(self.run_banner)
        self.cards.append(c)

        # 4 metrics
        c = StepCard("4", "Metrics")
        self.met_title = muted("measured / simulated")
        c.body.addWidget(self.met_title)
        self.met_grid = QtWidgets.QGridLayout()
        self.met_grid.setHorizontalSpacing(14)
        self.met_grid.setVerticalSpacing(3)
        c.body.addLayout(self.met_grid)
        self.met_banner = QtWidgets.QLabel()
        self.met_banner.setObjectName("banner")
        self.met_banner.setWordWrap(True)
        self.met_banner.setVisible(False)
        c.body.addWidget(self.met_banner)
        self.cards.append(c)

        for c in self.cards:
            lay.addWidget(c)
        lay.addStretch(1)
        scroll.setWidget(holder)
        scroll.setMinimumWidth(400)
        self.step_scroll = scroll
        self._type_changed()
        return scroll

    def _spin(self, lo, hi, val, step, suffix):
        w = QtWidgets.QSpinBox()
        w.setRange(int(lo), int(hi))
        w.setValue(int(val))
        w.setSingleStep(int(step))
        w.setSuffix(suffix)
        return w

    def _dspin(self, lo, hi, val, step, suffix, decimals):
        w = QtWidgets.QDoubleSpinBox()
        w.setRange(lo, hi)
        w.setDecimals(decimals)
        w.setValue(val)
        w.setSingleStep(step)
        w.setSuffix(suffix)
        return w

    # ---------------------------------------------------------------- helpers
    def _set_step(self, n):
        self.current_step = n
        for i, c in enumerate(self.cards):
            c.set_state(i == n, i < n)
        QtCore.QTimer.singleShot(0, lambda: self.step_scroll.ensureWidgetVisible(self.cards[n], 0, 10))

    def _message(self, level, text):
        self.log.append({"i": len(self.log), "t": datetime.datetime.now().strftime("%H:%M:%S"), "level": level,
                         "text": text})
        self.statusBar().showMessage(("⚠ " if level in ("warn", "error") else "") + text, 15000)

    def _set_banner(self, label, text, kind):
        if not text:
            label.setVisible(False)
            return
        css, txt = banner(text, kind)
        label.setStyleSheet(css)
        label.setText(txt)
        label.setVisible(True)

    def _badge(self, key, value, colour=None):
        b, title = self.badges[key]
        c = f"color:{colour};" if colour else ""
        b.setText(f"<span style='color:{MUTED}'>{title}</span>&nbsp; <b style='{c}'>{value}</b>")

    # ---------------------------------------------------------------- connection and setup
    def _refresh_ports(self):
        cur = self.port_combo.currentText()
        self.port_combo.clear()
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo.addItems(ports + [SIMULATOR])
        if cur:
            self.port_combo.setCurrentText(cur)
        return ports + [SIMULATOR]

    def _connect_clicked(self):
        if self.connected_port:
            if self.running:
                self._message("warn", "Stop the test before disconnecting.")
                return
            self.link.request("disconnect")
        else:
            self.btn_connect.setEnabled(False)
            self.btn_connect.setText("Connecting…")
            self.link.request("connect", self.port_combo.currentText())

    def _reset_connect(self):
        self.btn_connect.setEnabled(True)
        self.btn_connect.setText("Connect")

    def _restyle(self, w, name):
        w.setObjectName(name)
        w.style().unpolish(w)
        w.style().polish(w)

    def _on_connected(self, port, st):
        self.connected_port = port
        self.stroke_written = None
        self.btn_connect.setEnabled(True)
        self.btn_connect.setText("Disconnect")
        self._restyle(self.btn_connect, "")
        self.port_combo.setEnabled(False)
        self.cb_homed.setChecked(False)
        extra = ""
        if port == SIMULATOR:
            s = self.link.link
            extra = f" (simulated plant: K {s.K}, dead time {1000 * s.tau:.0f} ms, sensor noise and drift)"
        self._message("info", f"Connected to {port}{extra}.")
        self._on_status(st)
        self._update_test_check()

    def _on_disconnected(self, port):
        self.connected_port = None
        self.stroke_written = None
        self._reset_connect()
        self._restyle(self.btn_connect, "primary")
        self.port_combo.setEnabled(True)
        for b, title in self.badges.values():
            b.setText(f"{title}  –")
        self._message("info", f"Disconnected from {port}.")
        self._update_setup(None)
        self._update_test_check()

    def _on_status(self, st):
        self.live_status = st
        state = st.get("state")
        colour = {STATE_STOPPED: MUTED, COMMAND_RUN: OK, STATE_ESTOP: DANGER}.get(state, ACCENT)
        self._badge("state", st.get("state_name", "–"), colour)
        d = st.get("distance_mm")
        self._badge("distance", f"{d} mm" if d else "–")
        self._badge("linmot", f"{st.get('linmot_mm', 0):.1f} mm")
        if st.get("fps") is not None:
            self._badge("fps", f"{st['fps']:.0f}/s", OK if 90 <= st["fps"] <= 110 else WARN)
        self._update_setup(d)
        self._update_test_check()

    def _update_setup(self, d):
        if not self.connected_port or d is None:
            self.setup_dot.setStyleSheet(f"color: {MUTED}; font-size: 20pt;")
            self.setup_value.setText("– mm")
            self.setup_hint.setText("not connected")
            return
        self.setup_value.setText(f"{d} mm" if d else "– mm")
        lo, hi = SETUP_MM
        lin = self.live_status.get("linmot_mm") or 0.0
        if abs(lin) > 0.5:
            colour, hint = MUTED, f"LinMot at {lin:.0f} mm: the range applies at 0 mm"
        elif not d:
            colour, hint = DANGER, "no valid distance (target missing or out of 180–1150 mm)"
        elif lo - SETUP_TOLERANCE_MM <= d <= hi + SETUP_TOLERANCE_MM:
            colour, hint = OK, "good distance"
        elif d < lo:
            colour, hint = WARN, f"move the target away, to about {lo}–{hi} mm"
        else:
            colour, hint = WARN, f"move the target closer, to about {lo}–{hi} mm"
        self.setup_dot.setStyleSheet(f"color: {colour}; font-size: 20pt;")
        self.setup_hint.setText(hint)

    def _homed_toggled(self, on):
        self.stroke_written = None
        if on and self.connected_port and not self.running:
            self.link.request("stroke", int(self.sp_stroke.value()))
        if on and self.current_step == 0:
            self._set_step(1)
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
        return {"Kp": float(self.sp_kp.value()), "Ti": float(self.sp_ti.value()), "Td": self.sp_td.value() / 1000.0}

    def _preset_chosen(self, i):
        key = self.preset.itemData(i)
        if not key:
            return
        v = self.model.variants[key]
        for w in (self.sp_kp, self.sp_ti, self.sp_td):
            w.blockSignals(True)
        self.sp_kp.setValue(v["Kp"])
        self.sp_ti.setValue(v["Ti"])
        self.sp_td.setValue(1000 * v["Td"])
        for w in (self.sp_kp, self.sp_ti, self.sp_td):
            w.blockSignals(False)
        if v.get("Tf", TF_FIXED) != TF_FIXED:
            self._message("info", f"Preset {key} was designed with Tf = {1000 * v['Tf']:.0f} ms; the app uses "
                                  f"{1000 * TF_FIXED:.0f} ms.")
        self._update_margins()

    def _gains_edited(self, *_):
        key = self.preset.currentData()
        if key:
            v = self.model.variants[key]
            g = self.gains()
            same = all(abs(g[k] - v[k]) < 1e-3 for k in ("Kp", "Ti", "Td"))
            if not same:
                self.preset.blockSignals(True)
                self.preset.setCurrentIndex(0)
                self.preset.blockSignals(False)
        self._update_margins()

    def preset_key(self):
        return self.preset.currentData() or ""

    def _update_margins(self):
        g = self.gains()
        self.tf_note.setVisible(g["Td"] > 0)
        m = self.model.margins(g)
        self.cur_margins = m
        L = self.m_labels
        L["pess"][0].setText(f"PM at τ = {1000 * self.model.tau_pess:.0f} ms")
        if not m:
            for t, v in L.values():
                v.setText("–")
            return m
        pmv, pess = m["pm_deg"], m["pm_pess_deg"]
        L["pm"][1].setText(f"<span style='color:{pm_colour(pmv)}'>{fmt(pmv, 1, 1, '°')}</span>")
        gm = "∞" if m["gm"] is None else f"{m['gm']:.2f} ({m['gm_db']:.1f} dB)"
        L["gm"][1].setText(gm)
        L["wc"][1].setText(f"{fmt(m['wc_rad_s'], 1, 1)} rad/s ({fmt(m['fc_hz'], 1, 2)} Hz)")
        L["dm"][1].setText(fmt(m["dm_s"], 1000, 0, " ms"))
        L["pess"][1].setText(f"<span style='color:{pm_colour(pess)}'>{fmt(pess, 1, 1, '°')}</span>")
        return m

    # ---------------------------------------------------------------- test
    def test_params(self):
        t = self.test_type.currentData()
        p = {"type": t, "r0": float(self.sp_r0.value())}
        if t in ("step", "ramp"):
            p["r1"] = float(self.sp_r1.value())
        if t == "ramp":
            p["speed"] = float(self.sp_v.value())
        if t == "step":
            p["duration_s"] = PRE_S + STEP_POST_S
        elif t == "ramp":
            p["duration_s"] = PRE_S + 2 * abs(p["r1"] - p["r0"]) / p["speed"] + RAMP_HOLD_S + RAMP_POST_S
        else:
            p["duration_s"] = FREE_S
        return p

    def _type_changed(self, *_):
        t = self.test_type.currentData()
        self.lbl_r0.setText("Setpoint r₀" if t == "free" else "From r₀")
        for w in (self.lbl_r1, self.sp_r1):
            w.setVisible(t in ("step", "ramp"))
        for w in (self.lbl_v, self.sp_v):
            w.setVisible(t == "ramp")
        notes = {"step": f"Records {PRE_S:.0f} s before and {STEP_POST_S:.0f} s after the step.",
                 "ramp": f"Ramp to r₁, hold {RAMP_HOLD_S:.0f} s, ramp back: the error to a moving setpoint equals the "
                         "error to a moving target.",
                 "free": f"Records {FREE_S:.0f} s at r₀ while a person moves the target slowly by hand (never "
                         "closer than 30 cm)."}
        self.type_note.setText(notes[t])
        if t == "ramp" and self.sp_r1.value() == 650:
            self.sp_r1.setValue(600)
        elif t == "step" and self.sp_r1.value() == 600:
            self.sp_r1.setValue(650)
        self._update_test_check()

    def _travel_check(self, p=None):
        """LinMot travel the setpoints need, from the distance at the zero (live distance + K x LinMot position)."""
        p = p or self.test_params()
        d, lin = self.live_status.get("distance_mm"), self.live_status.get("linmot_mm") or 0.0
        if not d:
            return None
        d0 = d + self.model.K * lin
        rs = [p["r0"]] + ([p["r1"]] if "r1" in p else [])
        need = [(d0 - r) / self.model.K for r in rs]
        room = max(0.0, min(min(need), TRAVEL_MAX_MM - max(need)))     # free run: how far the target may move
        return {"d0": d0, "lo": min(need), "hi": max(need), "room": room,
                "ok": min(need) >= 0 and max(need) <= TRAVEL_MAX_MM}

    def _update_test_check(self, *_):
        reasons = []
        if not self.connected_port:
            reasons.append("connect first")
        elif not self.cb_homed.isChecked():
            reasons.append("tick 'Drive homed and target placed' in step 0")
        elif self.stroke_written is None:
            reasons.append("stroke not written yet")
        if self.running:
            reasons.append("a test is in progress")
        c = self._travel_check() if self.connected_port else None
        if c is not None and not self.running:
            span = f"{c['lo']:.0f} to {c['hi']:.0f} mm" if abs(c["hi"] - c["lo"]) > 0.5 else f"{c['lo']:.0f} mm"
            if c["ok"]:
                extra = (f" The target may move about ±{c['room']:.0f} mm before the LinMot reaches a limit."
                         if self.test_type.currentData() == "free" else "")
                self._set_banner(self.test_check, f"✓ LinMot travel {span} (distance at 0 mm: {c['d0']:.0f} mm; "
                                                  f"allowed 0–{TRAVEL_MAX_MM} mm).{extra}", "ok")
            else:
                self._set_banner(self.test_check, f"These setpoints need LinMot travel {span}, outside 0–"
                                                  f"{TRAVEL_MAX_MM} mm (distance at 0 mm: {c['d0']:.0f} mm). Change "
                                                  "the setpoints or move the target.", "error")
                reasons.append("setpoints outside the LinMot's travel")
        elif not self.running:
            self._set_banner(self.test_check, "", "info")
        self.btn_run.setEnabled(not reasons)
        self.btn_run.setToolTip("; ".join(reasons) if reasons else "Start the test")
        return reasons

    def _run_clicked(self):
        reasons = self._update_test_check()
        if reasons:
            self._message("warn", "Cannot run: " + "; ".join(reasons))
            return False
        p = self.test_params()
        p["gains"] = self.gains()
        p["preset"] = self.preset_key()
        self.running = True
        self.live = {"t": [], "y": [], "lin": [], "test_at": None, "p": p}
        self._set_banner(self.run_banner, "", "info")
        self.run_phase.setText("Starting…")
        self._set_step(3)
        self._update_test_check()
        self.tabs.setCurrentIndex(0)
        self._redraw()
        self.link.request("test", p)
        self._message("info", f"Test started: {TYPES[p['type']]}.")
        return True

    def _on_progress(self, pr):
        names = {"start": "Starting running mode", "settle": f"Settling at r₀ (mean |e| < {SETTLE_TOL_MM:.0f} mm over "
                 f"{SETTLE_HOLD_S} s)", "test": "Test: recording", "upload": "Uploading the recording",
                 "back": "Driving back to 0 mm"}
        self.run_phase.setText(names.get(pr["phase"], pr["phase"]))
        since = pr.get("since_test_s")
        frac = 0.0 if since is None else max(0.0, min(1.0, since / pr["duration_s"]))
        self.run_bar.setValue(int(1000 * (1.0 if pr["phase"] in ("upload", "back") else frac)))
        self.run_info.setText(f"elapsed {pr['elapsed_s']:.1f} s · distance {pr.get('distance_mm')} mm · LinMot "
                              f"{(pr.get('linmot_mm') or 0):.1f} mm")
        if self.live is not None and since is not None and self.live["test_at"] is None:
            self.live["test_at"] = pr["elapsed_s"] - since
        if pr.get("distance_mm") is not None:
            self._badge("distance", f"{pr['distance_mm']} mm")
            self._badge("linmot", f"{(pr.get('linmot_mm') or 0):.1f} mm")
            self._badge("state", STATE_NAMES.get(pr.get("state"), "–"), OK)

    def _on_samples(self, rows):
        if self.live is None:
            return
        for r in rows:
            self.live["t"].append(r[0])
            self.live["y"].append(r[1])
            self.live["lin"].append(r[2])
        self._plot_live()

    def _on_run_done(self, res):
        self.running = False
        self.live = None
        if not res.get("ok"):
            msg = "; ".join(res.get("warnings", [])) or "test failed"
            self._set_banner(self.run_banner, f"Test aborted: {msg}", "error")
            self.run_phase.setText("Aborted")
            self._message("error", f"Test aborted: {msg}")
            self._update_test_check()
            self._redraw()
            return
        p = res["params"]
        rid = max(self.runs, default=0) + 1
        r = PidRun(rid)
        r.type, r.gains, r.preset = p["type"], dict(p["gains"], Tf=TF_FIXED), p.get("preset", "")
        r.params = {k: v for k, v in p.items() if k in ("r0", "r1", "speed", "duration_s")}
        r.ended, r.warnings = res["ended"], list(res["warnings"])
        r.plant = {"K": self.model.K, "tau_mean_s": self.model.tau_mean, "tau_design_s": self.model.tau_design,
                   "tau_pess_s": self.model.tau_pess, "file": str(self.model.path) if self.model.path else None}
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
        ok = r.ended == "done"
        self._set_banner(self.run_banner, ("✓ Done, saved as " + r.path.name) if ok else
                         f"Ended: {r.ended}; " + "; ".join(r.warnings), "ok" if ok and not r.warnings else "warn")
        if ok and r.warnings:
            self._set_banner(self.run_banner, "Done with warnings: " + "; ".join(r.warnings), "warn")
        self.run_phase.setText("Done" if ok else "Ended early")
        self._set_step(4)
        self._update_test_check()
        self._message("info", f"Run #{rid} finished: {r.ended}.")

    # ---------------------------------------------------------------- runs, table, files
    def _add_list_item(self, r):
        self.run_list.blockSignals(True)
        it = QtWidgets.QListWidgetItem(r.label())
        it.setData(Qt.UserRole, r.id)
        it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
        it.setCheckState(Qt.Unchecked)
        pmap = QtGui.QPixmap(14, 14)
        pmap.fill(Qt.transparent)
        painter = QtGui.QPainter(pmap)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.setBrush(QtGui.QColor(r.colour))
        painter.setPen(Qt.NoPen)
        painter.drawEllipse(1, 1, 12, 12)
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
                   "Td_ms": 1000 * g["Td"], "PM_deg": m.get("pm_deg"),
                   "PM_pess_deg": m.get("pm_pess_deg"), "GM": m.get("gm"), "wc_rad_s": m.get("wc_rad_s"),
                   "DM_ms": None if m.get("dm_s") is None else 1000 * m["dm_s"], "ended": r.ended,
                   "file": r.path.name if r.path else ""}
            for k, *_ in pm.FIELDS[r.type]:
                row[k] = r.metrics.get(k)
                row[k + "_sim"] = r.sim_metrics.get(k)
            rows.append(row)
        return rows

    def _update_table(self):
        runs = sorted(self.runs.values(), key=lambda r: r.id)
        cols = ["#", "Test", "Kp", "Ti [s]", "Td [ms]", "PM", "PM pess."]
        mcols = []
        for t in ("step", "ramp", "free"):
            if any(r.type == t for r in runs):
                mcols += [(t, k, label, unit, sc) for k, label, unit, sc in pm.FIELDS[t]]
        heads = cols + [f"{label}\n[{unit}]" for _, _, label, unit, _ in mcols]
        self.table.setColumnCount(len(heads))
        self.table.setHorizontalHeaderLabels(heads)
        self.table.setRowCount(len(runs))
        for i, r in enumerate(runs):
            g, m = r.gains, r.margins or {}
            vals = [f"#{r.id}", r.title() + (f" · {r.preset}" if r.preset else ""), f"{g['Kp']:.2f}", f"{g['Ti']:.3f}",
                    f"{1000 * g['Td']:.0f}", fmt(m.get("pm_deg"), 1, 1, "°"),
                    fmt(m.get("pm_pess_deg"), 1, 1, "°")]
            for t, k, _, unit, sc in mcols:
                if r.type != t:
                    vals.append("")
                    continue
                d = 0 if unit in ("ms", "%") else 1
                vals.append(f"{fmt(r.metrics.get(k), sc, d)} / {fmt(r.sim_metrics.get(k), sc, d)}")
            for j, v in enumerate(vals):
                it = QtWidgets.QTableWidgetItem(v)
                it.setTextAlignment(Qt.AlignCenter if j != 1 else Qt.AlignLeft | Qt.AlignVCenter)
                if j == 0:
                    it.setForeground(QtGui.QColor(r.colour))
                if j in (5, 6):                     # PM and PM at the pessimistic dead time
                    it.setForeground(QtGui.QColor(pm_colour(m.get("pm_deg" if j == 5 else "pm_pess_deg"))))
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

    # ---------------------------------------------------------------- metrics panel
    def _show_metrics(self, r):
        while self.met_grid.count():
            w = self.met_grid.takeAt(0).widget()
            if w:
                w.deleteLater()
        self.met_title.setText(f"Run #{r.id}: {r.title()}. Measured / simulated"
                               + (" (no simulation: the target motion is unknown)" if r.type == "free" else ""))
        for i, (k, label, unit, sc) in enumerate(pm.FIELDS[r.type]):
            self.met_grid.addWidget(QtWidgets.QLabel(label), i, 0)
            d = 0 if unit in ("ms", "%") else 1
            v = QtWidgets.QLabel(f"{fmt(r.metrics.get(k), sc, d)} / {fmt(r.sim_metrics.get(k), sc, d)} {unit}")
            v.setStyleSheet("font-weight: 600;")
            self.met_grid.addWidget(v, i, 1)
        m = r.margins or {}
        i = len(pm.FIELDS[r.type])
        self.met_grid.addWidget(QtWidgets.QLabel("PM (design / pessimistic τ)"), i, 0)
        v = QtWidgets.QLabel(f"{fmt(m.get('pm_deg'), 1, 1, '°')} / {fmt(m.get('pm_pess_deg'), 1, 1, '°')}")
        v.setStyleSheet(f"font-weight: 600; color: {pm_colour(m.get('pm_deg'))};")
        self.met_grid.addWidget(v, i, 1)
        self._set_banner(self.met_banner, "; ".join(r.warnings), "warn")

    # ---------------------------------------------------------------- plotting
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
        self.plot_title.setText(f"Test in progress: {TYPES[L['p']['type']]}")
        if L["t"]:
            t = np.array(L["t"]) - (L["test_at"] or 0.0)
            y = np.array(L["y"], dtype=float)
            ok = (y >= DIST_VALID[0]) & (y <= DIST_VALID[1])
            self.p_dist.addItem(pg.ScatterPlotItem(t[ok], y[ok], size=4, pen=None, brush=pg.mkBrush(37, 99, 235, 160),
                                                   name="distance (live, PC polling)"))
        self.p_speed.setVisible(False)
        self.p_err.setVisible(False)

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
            self.plot_title.setText("Select a run on the left" if self.runs else "No run yet")
            self.p_speed.setVisible(False)
            self.p_err.setVisible(False)
        for lg in self.legends:
            lg.setVisible(bool(lg.items))

    def _draw_run(self, r):
        self.plot_title.setText(f"Run #{r.id}: {r.title()}" + (f" · {r.preset}" if r.preset else ""))
        self.plot_title.setToolTip(r.gains_text())
        t, y, lin, u = r.rec[:, 0], r.rec[:, 1], r.rec[:, 3], r.rec[:, 4]
        col = QtGui.QColor(r.colour)
        rr = np.array([r.r_fun()(x) for x in t]) if r.type == "ramp" else r.r_of(t)
        sim = r.sim(self.model) if self.show_opts["simulation"] else None
        if self.show_opts["setpoint"]:
            self.p_dist.plot(t, rr, pen=pg.mkPen("#111827", width=1.4, style=Qt.DashLine), name="setpoint r")
        if self.show_opts["measured"]:
            self.p_dist.addItem(pg.ScatterPlotItem(t, y, size=4, pen=None, brush=pg.mkBrush(col.red(), col.green(),
                                                                                          col.blue(), 110),
                                                   name="sensor reading y"))
            self.p_err.addItem(pg.ScatterPlotItem(t, y - rr, size=4, pen=None,
                                                  brush=pg.mkBrush(col.red(), col.green(), col.blue(), 110),
                                                  name="sensor"))
            yt = r.true_distance(self.model)
            if yt is not None:
                self.p_dist.plot(t, yt, pen=pg.mkPen(col, width=2.2), name="real distance (LinMot position)")
                self.p_err.plot(t, yt - rr, pen=pg.mkPen(col, width=1.8), name="real")
        if sim is not None:
            st, sy, su = sim
            sr = np.array([r.r_fun()(x) for x in st]) if r.type == "ramp" else r.r_of(st)
            pen = pg.mkPen("#f59e0b", width=2.0)
            self.p_dist.plot(st, sy, pen=pen, name="simulated")
            self.p_err.plot(st, sy - sr, pen=pen, name="simulated")
            if self.show_opts["speed"]:
                self.p_speed.plot(st, su, pen=pg.mkPen("#f59e0b", width=1.6), name="simulated command")
        if self.show_opts["speed"]:
            self.p_speed.plot(t, u, pen=pg.mkPen(col, width=1.6), name="speed command (recorded)")
            if len(t) > 3:
                lv = np.gradient(lin, t)
                self.p_speed.plot(t, lv, pen=pg.mkPen("#9ca3af", width=1.0), name="LinMot (pulse rate)")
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
            rr = np.array([r.r_fun()(x) for x in t]) if r.type == "ramp" else r.r_of(t)
            name = f"#{r.id} {r.preset or ''} {r.key_text()}".replace("  ", " ")
            key = (r.type, tuple(sorted(r.params.items())))
            if self.show_opts["setpoint"] and key not in drawn_r:
                drawn_r.add(key)
                self.p_dist.plot(t, rr, pen=pg.mkPen("#111827", width=1.2, style=Qt.DashLine),
                                 name="setpoint" if len(drawn_r) == 1 else None)
            if self.show_opts["measured"]:
                yt = r.true_distance(self.model)
                yy = y if yt is None else yt                # the real distance where the target is fixed
                self.p_dist.plot(t, yy, pen=pg.mkPen(col, width=1.8), name=name)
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
        a("status", "Connection, live status, step, gains with margins, test parameters, runs.", {},
          lambda: g(self._api_status))
        a("ports", "Serial ports, plus 'Simulator'.", {}, lambda: g(self._refresh_ports))
        a("connect", "Connect to the control node or the simulator (waits up to 5 s).", {"port": "str"}, self._api_connect)
        a("disconnect", "Close the port (sends stop first).", {}, lambda: g(self._api_disconnect))
        a("stop", "STOP: command 0 (also aborts a test).", {}, lambda: g(self._stop_clicked))
        a("setup_check", "Live distance against the wanted range; homed=true ticks 'Drive homed and target placed', "
                         "which writes the stroke (only after a person has homed the drive and placed the target).",
          {"homed": "bool, optional", "stroke": "mm, optional"},
          lambda homed=None, stroke=None: g(lambda: self._api_setup(homed, stroke)))
        a("presets", "Presets from variants.json with their margins, and the plant they assume.", {},
          lambda: g(self._api_presets))
        a("set_gains", "Set Kp [1/s], Ti [s], Td [s] (or preset: 'A'...); returns the margins.",
          {"Kp": "optional", "Ti": "optional", "Td": "s, optional", "preset": "str, optional"},
          lambda **kw: g(lambda: self._api_set_gains(**kw)))
        a("margins", "Margins for these gains without changing the UI.", {"Kp": "1/s", "Ti": "s", "Td": "s"},
          lambda Kp, Ti=0.0, Td=0.0: g(lambda: self.model.margins({"Kp": Kp, "Ti": Ti, "Td": Td})))
        a("new_test", "Choose the test: type step (r0, r1), ramp (r0, r1, speed) or free (r0); returns the check.",
          {"type": "step|ramp|free", "r0": "mm", "r1": "mm", "speed": "mm/s"},
          lambda **kw: g(lambda: self._api_new_test(**kw)))
        a("start_test", "Start the test with the current gains (the rig moves!).", {}, lambda: g(self._api_start))
        a("test_state", "Progress of the running test, or the result of the last one.", {}, lambda: g(self._api_state))
        a("runs", "All runs: gains, margins, metrics measured and simulated.", {}, lambda: g(self._table_rows))
        a("run_data", "Recorded samples of a run (t, y, r, u), subsampled to n points, and its metrics.",
          {"id": "int", "n": "int, default 300"}, lambda id, n=300: g(lambda: self._api_run_data(id, n)))
        a("select", "Show one run in detail (clears the overlay).", {"id": "int"}, lambda id: g(lambda: self._api_select(id)))
        a("overlay", "Overlay these runs; [] for the detail view.", {"ids": "list of int"},
          lambda ids: g(lambda: self._api_overlay(ids)))
        a("show", "Show or hide plot items.", {"measured": "bool", "setpoint": "bool", "simulation": "bool",
                                               "speed": "bool"}, lambda **kw: g(lambda: self._api_show(**kw)))
        a("tab", "Show the plots (0) or the comparison table (1).", {"index": "int"},
          lambda index: g(lambda: self.tabs.setCurrentIndex(int(index)) or int(index)))
        a("export_table", "Comparison table as CSV.", {"path": "str"}, lambda path: g(lambda: self.export_table(path)))
        a("export_plot", "The plots as PNG.", {"path": "str"}, lambda path: g(lambda: self.export_plot(path)))
        a("screenshot", "PNG of the window or a part: window, plots, table, setup_card, controller_card, test_card, "
                        "metrics_card.", {"path": "str", "part": "str, default window"},
          lambda path, part="window": g(lambda: self._api_screenshot(path, part)))
        a("log", "Messages since index `since`.", {"since": "int, default 0"}, lambda since=0: g(lambda: self.log[since:]))
        a("quit", "Close the app (sends stop first).", {},
          lambda: g(lambda: (QtCore.QTimer.singleShot(200, self.close), True)[1]))

    def _api_status(self):
        return {"connected": self.connected_port, "live": self.live_status, "step": self.current_step,
                "homed_ticked": self.cb_homed.isChecked(), "stroke_written": self.stroke_written,
                "running": self.running, "gains": self.gains(), "preset": self.preset_key(),
                "margins": self.cur_margins, "test": self.test_params(), "travel_check": self._travel_check(),
                "runs": len(self.runs), "selected": self.selected, "api_port": self.api_port}

    def _api_connect(self, port):
        if port.lower().startswith("sim"):
            port = SIMULATOR

        def go():
            if self.port_combo.findText(port) < 0:
                self.port_combo.addItem(port)
            self.port_combo.setCurrentText(port)
            if not self.connected_port:
                self._connect_clicked()
        self._on_gui(go)
        t_end = time.time() + 5
        while time.time() < t_end:
            if self.connected_port == port:
                return self._on_gui(self._api_status)
            time.sleep(0.05)
        raise TimeoutError(f"no connection to {port}; see log")

    def _api_disconnect(self):
        if self.connected_port:
            self._connect_clicked()
        return True

    def _api_setup(self, homed, stroke):
        if stroke is not None:
            self.sp_stroke.setValue(int(stroke))
        if homed is not None:
            self.cb_homed.setChecked(bool(homed))
        return {"distance_mm": self.live_status.get("distance_mm"), "wanted_mm": list(SETUP_MM),
                "hint": self.setup_hint.text(), "homed_ticked": self.cb_homed.isChecked(),
                "stroke_requested": bool(homed), "stroke_written": self.stroke_written}

    def _api_presets(self):
        return {"file": str(self.model.path) if self.model.path else None, "K": self.model.K,
                "tau_design_s": self.model.tau_design, "tau_pess_s": self.model.tau_pess,
                "presets": {k: dict(v, margins=self.model.margins(v)) for k, v in self.model.variants.items()}}

    def _api_set_gains(self, Kp=None, Ti=None, Td=None, preset=None):
        if preset:
            i = self.preset.findData(preset)
            if i < 0:
                raise ValueError(f"no preset {preset!r}")
            self.preset.setCurrentIndex(i)
        for w, v, sc in [(self.sp_kp, Kp, 1), (self.sp_ti, Ti, 1), (self.sp_td, Td, 1000)]:
            if v is not None:
                w.setValue(float(v) * sc)
        self._set_step(max(self.current_step, 1))
        return {"gains": self.gains(), "preset": self.preset_key(), "margins": self._update_margins()}

    def _api_new_test(self, type, r0=None, r1=None, speed=None):
        i = self.test_type.findData(type)
        if i < 0:
            raise ValueError("type: step, ramp or free")
        self.test_type.setCurrentIndex(i)
        for w, v in [(self.sp_r0, r0), (self.sp_r1, r1), (self.sp_v, speed)]:
            if v is not None:
                w.setValue(int(v))
        self._set_step(2)
        reasons = self._update_test_check()
        return {"test": self.test_params(), "travel_check": self._travel_check(), "can_run": not reasons,
                "reasons": reasons}

    def _api_start(self):
        reasons = self._update_test_check()
        if reasons:
            raise RuntimeError("cannot run: " + "; ".join(reasons))
        self._run_clicked()
        return {"started": True, "test": self.test_params(), "gains": self.gains()}

    def _api_state(self):
        last = self.runs[max(self.runs)] if self.runs else None
        return {"running": self.running, "phase": self.run_phase.text(), "info": self.run_info.text(),
                "banner": self.run_banner.text() if self.run_banner.isVisible() else "",
                "last_run": None if last is None else {"id": last.id, "type": last.type, "ended": last.ended,
                                                       "preset": last.preset, "metrics": last.metrics,
                                                       "sim_metrics": last.sim_metrics, "warnings": last.warnings,
                                                       "samples": int(len(last.rec)),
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

    def _api_screenshot(self, path, part="window"):
        QtWidgets.QApplication.processEvents()
        widgets = {"window": self, "plots": self.plots, "table": self.table, "setup_card": self.cards[0],
                   "controller_card": self.cards[1], "test_card": self.cards[2], "metrics_card": self.cards[4]}
        if part not in widgets:
            raise ValueError(f"part: one of {', '.join(widgets)}")
        if part == "table":
            self.tabs.setCurrentIndex(1)
            QtWidgets.QApplication.processEvents()
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        widgets[part].grab().save(str(path))
        return str(path)

    def closeEvent(self, e):
        self.link.shutdown()
        self.api.stop()
        super().closeEvent(e)


def main():
    global DATA_DIR
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sim", action="store_true", help="connect to the simulator at start")
    ap.add_argument("--api-port", type=int, default=API_PORT, help=f"local tool API port (default {API_PORT})")
    ap.add_argument("--data", default=str(DATA_DIR), help=f"folder for the run files (default {DATA_DIR})")
    args = ap.parse_args()
    DATA_DIR = Path(args.data)
    QtWidgets.QApplication.setHighDpiScaleFactorRoundingPolicy(Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setFont(QtGui.QFont("Segoe UI", 10))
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
    app.setStyleSheet(STYLE.replace("CHECK_SVG", check.as_posix()).replace("UP_SVG", arrows["up"])
                      .replace("DOWN_SVG", arrows["down"]) +
                      f"QTabWidget::pane {{ border: none; }}"
                      f"QTabBar::tab {{ background: #eef2f7; color: {INK}; border: 1px solid #e3e7ee; border-bottom: none;"
                      f" border-top-left-radius: 7px; border-top-right-radius: 7px; padding: 6px 16px; margin-right: 4px; }}"
                      f"QTabBar::tab:selected {{ background: #ffffff; color: {ACCENT}; font-weight: 600; }}"
                      f"QScrollBar:horizontal {{ background: #f3f5f9; height: 12px; border: none; }}"
                      f"QScrollBar:vertical {{ background: #f3f5f9; width: 12px; border: none; }}"
                      f"QScrollBar::handle {{ background: #c7ced9; border-radius: 5px; min-width: 30px; min-height: 30px; }}"
                      f"QScrollBar::add-line, QScrollBar::sub-line {{ width: 0px; height: 0px; }}")
    w = MainWindow(args.api_port, args.sim)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
