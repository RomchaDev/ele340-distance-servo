"""Open-loop step response of the servo plant: measure, fit K and tau, compare runs.

    python step_app.py [--sim] [--api-port 8771] [--data DIR]

The control node runs the LinMot at a constant test speed (command 4, open loop); the app records the measured
distance, fits the plant model of step_fit.py to it and keeps every run for comparison. Runs are saved to
data/step/<date>/. --sim connects to the simulator at start. The app also serves its functions as tools on
http://127.0.0.1:8771 (api_server.py; GET /tools lists them, api_call.py --port 8771 calls them).

Plan and background: docs/control-design-plan.md, section 4.
"""

import argparse
import csv
import datetime
import io
import json
import math
import queue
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

import step_fit as sf
from api_server import ToolServer
from servo_link import (COMMAND_OPEN_LOOP, COMMAND_STOP, MAX_ACCEL_MM_S2, MAX_SPEED_MM_S, REC_CAPACITY,
                        STATE_ESTOP, STATE_NAMES, STATE_OPEN_LOOP, STATE_STOPPED, ServoLink, upload_recording)
from servo_sim import SimServo

API_PORT = 8771
SIMULATOR = "Simulator"
DATA_DIR = Path(__file__).resolve().parent / "data" / "step"
READ_DELAY_S = 0.0012       # the firmware takes the register values ~1.2 ms after a request starts (8 bytes + 1 ms op)
STROKE_DEFAULT = 210
SETUP_MM = (400, 500)       # target distance at the homed position for the step test
SETUP_TOLERANCE_MM = 30
DIST_VALID = (180, 1150)    # app_handlers.h: the firmware converts only this range
PHASES = {"baseline": 0, "step": 1, "stop": 2, "upload": 3, "return": 4}
POLL_COLUMNS = ["t_s", "sample_count", "distance_mm", "voltage_v", "linmot_mm", "state", "phase"]
REC_COLUMNS_S = ["t_s", "distance_mm", "voltage_v", "linmot_mm", "speed_cmd_mm_s"]
LIVE_POLL_S = 0.010         # live polling (plot, settle detection); the fit uses the control node's recording

INK, MUTED, ACCENT, OK, WARN, DANGER = "#1f2937", "#6b7280", "#2563eb", "#16a34a", "#d97706", "#dc2626"
RUN_COLOURS = ["#2563eb", "#dc2626", "#16a34a", "#9333ea", "#ea580c", "#0891b2", "#be185d", "#65a30d",
               "#4f46e5", "#ca8a04"]

STYLE = f"""
QMainWindow, QWidget#root {{ background: #f3f5f9; }}
QWidget {{ color: {INK}; font-family: "Segoe UI"; font-size: 10pt; }}
QFrame#topbar {{ background: #ffffff; border-bottom: 1px solid #e3e7ee; }}
QLabel#appTitle {{ font-size: 15pt; font-weight: 600; }}
QLabel#appSub {{ color: {MUTED}; }}
QFrame#panel, QFrame#card {{ background: #ffffff; border: 1px solid #e3e7ee; border-radius: 10px; }}
QFrame#card[active="true"] {{ border: 2px solid {ACCENT}; background: #f8faff; }}
QFrame#card[done="true"] QLabel#stepNum {{ background: {OK}; }}
QLabel#stepNum {{ background: #9ca3af; color: white; border-radius: 12px; font-weight: 700;
                  min-width: 24px; max-width: 24px; min-height: 24px; max-height: 24px; qproperty-alignment: AlignCenter; }}
QFrame#card[active="true"] QLabel#stepNum {{ background: {ACCENT}; }}
QLabel#stepTitle {{ font-size: 11pt; font-weight: 600; }}
QLabel#sectionTitle {{ font-size: 11pt; font-weight: 600; }}
QLabel#muted {{ color: {MUTED}; }}
QLabel#badge {{ background: #eef2f7; border-radius: 8px; padding: 4px 10px; }}
QLabel#bigValue {{ font-size: 20pt; font-weight: 600; }}
QLabel#banner {{ border-radius: 8px; padding: 8px 10px; }}
QPushButton {{ background: #ffffff; border: 1px solid #cfd6e0; border-radius: 7px; padding: 6px 14px; }}
QPushButton:hover {{ background: #f1f4f9; }}
QPushButton:disabled {{ color: #a0a8b4; background: #f5f6f8; border-color: #e3e7ee; }}
QPushButton#primary {{ background: {ACCENT}; color: white; border: none; font-weight: 600; }}
QPushButton#primary:hover {{ background: #1d4ed8; }}
QPushButton#primary:disabled {{ background: #a8bdf0; color: #eef2ff; }}
QPushButton#danger {{ background: {DANGER}; color: white; border: none; font-weight: 700; padding: 6px 18px; }}
QPushButton#danger:hover {{ background: #b91c1c; }}
QPushButton#danger:disabled {{ background: #f0b4b4; }}
QListWidget, QTableWidget {{ background: #ffffff; border: 1px solid #e3e7ee; border-radius: 8px; }}
QListWidget::item {{ padding: 6px 4px; border-bottom: 1px solid #f0f2f6; }}
QListWidget::item:selected {{ background: #e8efff; color: {INK}; }}
QHeaderView::section {{ background: #f6f8fb; border: none; border-bottom: 1px solid #e3e7ee; padding: 4px; font-weight: 600; }}
QSpinBox, QDoubleSpinBox, QComboBox {{ background: #ffffff; border: 1px solid #cfd6e0; border-radius: 6px; padding: 3px 6px; min-height: 22px; }}
QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{ subcontrol-origin: border; width: 20px; background: #f6f8fb;
    border-left: 1px solid #e3e7ee; }}
QAbstractSpinBox::up-button {{ subcontrol-position: top right; border-top-right-radius: 6px; }}
QAbstractSpinBox::down-button {{ subcontrol-position: bottom right; border-bottom-right-radius: 6px; }}
QAbstractSpinBox::up-button:hover, QAbstractSpinBox::down-button:hover {{ background: #e8efff; }}
QAbstractSpinBox::up-arrow {{ image: url(UP_SVG); width: 9px; height: 9px; }}
QAbstractSpinBox::down-arrow {{ image: url(DOWN_SVG); width: 9px; height: 9px; }}
QComboBox::drop-down {{ border: none; width: 22px; }}
QComboBox QAbstractItemView {{ background: #ffffff; color: {INK}; border: 1px solid #cfd6e0; outline: 0;
    selection-background-color: #e8efff; selection-color: {INK}; }}
QComboBox QAbstractItemView::item {{ min-height: 24px; padding: 2px 8px; color: {INK}; background: #ffffff; }}
QComboBox QAbstractItemView::item:selected, QComboBox QAbstractItemView::item:hover {{ background: #e8efff; color: {INK}; }}
QToolTip {{ background: #ffffff; color: {INK}; border: 1px solid #cfd6e0; padding: 4px; }}
QComboBox::down-arrow {{ image: url(DOWN_SVG); width: 10px; height: 10px; }}
QTableWidget {{ font-size: 9pt; }}
QProgressBar {{ border: 1px solid #cfd6e0; border-radius: 6px; background: #eef2f7; text-align: center; height: 16px; }}
QProgressBar::chunk {{ background: {ACCENT}; border-radius: 6px; }}
QToolButton#fold {{ border: none; color: {ACCENT}; font-weight: 600; }}
QCheckBox {{ spacing: 7px; }}
QCheckBox::indicator {{ width: 16px; height: 16px; border: 1px solid #9ca3af; border-radius: 4px; background: #ffffff; }}
QCheckBox::indicator:hover {{ border-color: {ACCENT}; }}
QCheckBox::indicator:checked {{ background: {ACCENT}; border-color: {ACCENT}; image: url(CHECK_SVG); }}
QListWidget::indicator {{ width: 15px; height: 15px; border: 1px solid #9ca3af; border-radius: 4px; background: #ffffff; }}
QListWidget::indicator:checked {{ background: {ACCENT}; border-color: {ACCENT}; image: url(CHECK_SVG); }}
QStatusBar {{ background: #ffffff; border-top: 1px solid #e3e7ee; }}
QScrollArea {{ border: none; background: transparent; }}
"""


# ====================================================================================== data
class Run:
    """One step run: the raw polls (times relative to the speed step), the settings, the fits."""

    def __init__(self, rid):
        self.id = rid
        self.created = datetime.datetime.now().isoformat(timespec="seconds")
        self.speed = 100.0
        self.travel_limit = 200.0
        self.stroke = STROKE_DEFAULT
        self.baseline_s = 1.0
        self.hold_s = 0.5
        self.rel_tol = 0.05
        self.port = ""
        self.ended = ""
        self.settled_at = None
        self.t_stop = None
        self.poll_ms = (None, None)
        self.polls = np.zeros((0, len(POLL_COLUMNS)))      # live polls (PC time), for display only
        self.rec = np.zeros((0, 5))                         # the control node's recording, t from the step [s]
        self.event_step_ms = None
        self.event_stop_ms = None
        self.p0 = None
        self.fit = None
        self.fit_p = None
        self.warnings = []
        self.path = None
        self._frames = None

    @property
    def colour(self):
        return RUN_COLOURS[(self.id - 1) % len(RUN_COLOURS)]

    def label(self):
        s = f"#{self.id}   {self.speed:.0f} mm/s   ·   {self.ended or 'not finished'}"
        if self.fit:
            f = self.fit
            c = self.corrected()
            s += f"\nK {f['K']:.3f}   τ {1000 * f['tau']:.0f} ms"
            if c:
                s += f"   after pulses {1000 * c['tau_drive']:.0f} ms"
        else:
            s += "\nnot fitted yet"
        return s

    def frames(self):
        """(t, y) of every recorded distance frame inside the valid range, t from the speed step (firmware time).
        Files without a recording fall back to the live polls."""
        if self._frames is None and len(self.rec):
            ok = np.isfinite(self.rec[:, 1])
            self._frames = (self.rec[ok, 0], self.rec[ok, 1])
        if self._frames is None:
            p = self.polls
            if len(p) < 3:
                self._frames = (np.zeros(0), np.zeros(0))
            else:
                first, tf = sf.frame_times(p[:, 0], p[:, 1])
                y = p[first, 2]
                ok = (y >= DIST_VALID[0]) & (y <= DIST_VALID[1])
                self._frames = (tf[ok], y[ok])
        return self._frames

    def fit_frames(self):
        t, y = self.frames()
        keep = t <= (self.t_stop if self.t_stop is not None else np.inf)
        return t[keep], y[keep]

    def linmot(self, until_stop=True):
        """Commanded LinMot position (the firmware's pulse count) over t."""
        if len(self.rec):
            t = self.rec[:, 0]
            keep = t <= self.t_stop if (until_stop and self.t_stop is not None) else np.ones(len(t), bool)
            return t[keep], self.rec[keep, 3]
        p = self.polls
        if len(p) == 0:
            return np.zeros(0), np.zeros(0)
        keep = p[:, 6] <= PHASES["step"] if until_stop else p[:, 6] <= PHASES["stop"]
        return p[keep, 0], p[keep, 4]

    def baseline(self):
        t, y = self.frames()
        b = y[t < 0]
        return float(np.mean(b)) if len(b) else (float(y[0]) if len(y) else 0.0)

    def y0(self):
        return self.fit["y0"] if self.fit else self.baseline()

    def guess(self):
        t, y = self.fit_frames()
        return sf.guess(t, y, self.speed)

    def do_fit(self, p0=None):
        t, y = self.fit_frames()
        self.p0 = {k: v for k, v in p0.items() if k in ("K", "tau", "y0")} if p0 else None
        self.fit = sf.fit(t, y, self.speed, p0=self.p0)
        try:
            lt, lp = self.linmot()
            self.fit_p = sf.fit_linmot(lt, lp, self.speed, t_max=self.t_stop)
        except Exception as e:      # noqa: BLE001 - the distance fit is still useful
            self.fit_p = None
            self.warnings.append(f"LinMot fit failed: {e}")
        return self.fit

    def corrected(self):
        return sf.corrected(self.fit, self.fit_p)

    def to_json(self):
        return {"version": 1, "id": self.id, "created": self.created, "speed_mm_s": self.speed,
                "travel_limit_mm": self.travel_limit, "stroke_mm": self.stroke, "baseline_s": self.baseline_s,
                "hold_s": self.hold_s, "rel_tol": self.rel_tol, "port": self.port, "ended": self.ended,
                "settled_at_s": self.settled_at, "t_stop_s": self.t_stop,
                "poll_ms_mean": self.poll_ms[0], "poll_ms_max": self.poll_ms[1],
                "model": "P(s) = K exp(-tau s)/s: y = y0 for t < tau, y0 - K u (t - tau) for t >= tau; "
                         "t = 0 when the control node received the speed step",
                "p0": self.p0, "fit": self.fit, "fit_linmot": self.fit_p,
                "corrected": self.corrected() or None, "warnings": self.warnings,
                "recording": {"note": "recorded by the control node, one sample per 10 ms frame; t from the speed "
                                      "step (REG_REC_EVENT_MS); distance null = no valid distance",
                              "event_step_ms": self.event_step_ms, "event_stop_ms": self.event_stop_ms,
                              "columns": REC_COLUMNS_S,
                              "rows": [[round(float(r[0]), 4), None if not np.isfinite(r[1]) else float(r[1]),
                                        float(r[2]), float(r[3]), float(r[4])] for r in self.rec]},
                "live_polls": {"columns": POLL_COLUMNS, "rows": [[round(float(v), 6) for v in r] for r in self.polls]}}

    @staticmethod
    def from_json(d, rid=None):
        r = Run(rid if rid is not None else int(d["id"]))
        r.created = d.get("created", r.created)
        r.speed, r.travel_limit, r.stroke = float(d["speed_mm_s"]), float(d["travel_limit_mm"]), d["stroke_mm"]
        r.baseline_s, r.hold_s, r.rel_tol = d.get("baseline_s", 1.0), d.get("hold_s", 0.5), d.get("rel_tol", 0.05)
        r.port, r.ended = d.get("port", ""), d.get("ended", "")
        r.settled_at, r.t_stop = d.get("settled_at_s"), d.get("t_stop_s")
        r.poll_ms = (d.get("poll_ms_mean"), d.get("poll_ms_max"))
        polls = d.get("live_polls") or d.get("polls") or {"rows": []}
        r.polls = np.array(polls["rows"], dtype=float).reshape(-1, len(POLL_COLUMNS))
        rec = d.get("recording")
        if rec:
            rows = [[np.nan if v is None else v for v in row] for row in rec["rows"]]
            r.rec = np.array(rows, dtype=float).reshape(-1, 5)
            r.event_step_ms, r.event_stop_ms = rec.get("event_step_ms"), rec.get("event_stop_ms")
        r.warnings = d.get("warnings", [])
        r.p0, r.fit, r.fit_p = d.get("p0"), d.get("fit"), d.get("fit_linmot")
        if r.fit and "T" in r.fit:          # file from the model with a time constant: fit again
            r.fit, r.fit_p, r.p0 = None, None, None
            r.warnings = r.warnings + ["the old fit (with T) was dropped: fit again"]
            try:
                r.do_fit()
            except Exception:               # noqa: BLE001 - shown as not fitted
                pass
        return r


class RunAborted(Exception):
    pass


# ====================================================================================== serial thread
class LinkThread(QtCore.QThread):
    """Owns the link: connects, polls the status while idle and runs the step test. The GUI talks to it through
    its queue and the stop flag, and it answers with signals."""

    status = Signal(dict)
    connected = Signal(str, dict)
    disconnected = Signal(str)
    failed = Signal(str)
    progress = Signal(dict)
    samples = Signal(object)
    run_done = Signal(dict)
    message = Signal(str, str)
    stroke_done = Signal(bool, int, str)    # ok, stroke [mm], error text
    SIM_KW = {"target_distance_mm": 450}    # the simulator's target for this app

    def __init__(self):
        super().__init__()
        self.q = queue.Queue()
        self.link = None
        self.port = ""
        self.alive = True
        self.stop_flag = threading.Event()
        self.busy = False
        self._last_count = None
        self._last_t = None

    # ---------------------------------------------------------------- requests from the GUI thread
    def request(self, *cmd):
        self.q.put(cmd)

    def request_stop(self):
        self.stop_flag.set()
        if not self.busy:
            self.q.put(("stop",))

    def shutdown(self):
        self.alive = False
        self.stop_flag.set()
        self.wait(3000)

    # ---------------------------------------------------------------- thread
    def run(self):
        next_poll = 0.0
        while self.alive:
            try:
                cmd = self.q.get(timeout=0.02)
            except queue.Empty:
                cmd = None
            try:
                if cmd:
                    self._handle(cmd)
                elif self.link is not None and time.perf_counter() >= next_poll:
                    next_poll = time.perf_counter() + 0.1
                    self._poll_status()
            except Exception as e:      # noqa: BLE001 - shown to the user, the thread goes on
                self.message.emit("error", f"{type(e).__name__}: {e}")
        if self.link is not None:
            try:
                self.link.set_command(COMMAND_STOP)
            except Exception:           # noqa: BLE001
                pass
            self.link.close()

    def _handle(self, cmd):
        kind = cmd[0]
        if kind == "connect":
            port = cmd[1]
            if self.link is not None:
                self.link.close()
                self.link = None
            try:
                if port == SIMULATOR:
                    link = SimServo(realtime_factor=1.0, direction=-1, direct_distance=True, **self.SIM_KW)
                else:
                    link = ServoLink(port, timeout_s=0.2)
                st = link.read_status()
            except Exception as e:      # noqa: BLE001
                self.failed.emit(f"{port}: {type(e).__name__}: {e}")
                return
            self.link, self.port = link, port
            self._last_count = None
            self.connected.emit(port, self._status_dict(st, 0.0))
        elif kind == "disconnect":
            if self.link is not None:
                try:
                    self.link.set_command(COMMAND_STOP)
                except Exception:       # noqa: BLE001
                    pass
                self.link.close()
            self.link = None
            self.disconnected.emit(self.port)
        elif kind == "stop":
            if self.link is not None:
                self.link.set_command(COMMAND_STOP)
                self.message.emit("info", "Stop sent (command 0).")
            self.stop_flag.clear()
        elif kind == "stroke":
            # Writing the stroke (only while stopped) takes the LinMot's position as the zero and sets the soft
            # limits 0 .. stroke - 5 mm: done once, when the person confirms that the drive is homed.
            if self.link is None:
                self.stroke_done.emit(False, cmd[1], "not connected")
                return
            try:
                self.link.set_stroke(cmd[1])
                self.stroke_done.emit(True, cmd[1], "")
            except Exception as e:      # noqa: BLE001
                self.stroke_done.emit(False, cmd[1], f"{type(e).__name__}: {e} (only accepted while stopped)")
        elif kind == "run":
            self._run_test(cmd[1])

    def _status_dict(self, st, poll_ms):
        now = time.perf_counter()
        fps = None
        if self._last_count is not None and now > self._last_t:
            fps = ((st.sample_count - self._last_count) & 0xFFFF) / (now - self._last_t)
        self._last_count, self._last_t = st.sample_count, now
        return {"state": st.state, "state_name": st.state_name, "distance_mm": st.distance_mm,
                "linmot_mm": st.linmot_mm, "voltage_v": st.voltage_v, "sample_count": st.sample_count,
                "stroke_mm": st.stroke_mm, "curve_count": st.curve_count, "fps": fps, "poll_ms": poll_ms,
                "errors": st.errors, "controller": st.controller}

    def _poll_status(self):
        t = time.perf_counter()
        st = self.link.read_status()
        self.status.emit(self._status_dict(st, 1000 * (time.perf_counter() - t)))

    # ---------------------------------------------------------------- the step test
    def _run_test(self, p):
        """The step test. The control node records every 10 ms frame itself (registers 64-187); the PC polls only
        for the live plot and the settle detection, then uploads the recording, which is what the fit uses."""
        link, v = self.link, float(p["speed"])
        if link is None:
            self.run_done.emit({"ended": "error", "error": "not connected"})
            return
        self.busy = True
        self.stop_flag.clear()
        polls, batch, poll_ms = [], [], []
        t0 = time.perf_counter()
        state = {"phase": "baseline", "t_cmd": None, "t_stop": None, "settled_at": None, "ended": "",
                 "warnings": [], "last": None, "event_step": None, "event_stop": None, "recording": False,
                 "rec": None, "rec_full": False}
        last_emit = [0.0]

        def emit(force=False):
            now = time.perf_counter()
            if force or now - last_emit[0] > 0.05:
                last_emit[0] = now
                if batch:
                    self.samples.emit(list(batch))
                    batch.clear()
                d = state["last"] or {}
                self.progress.emit({"phase": state["phase"], "elapsed_s": now - t0, "settled": state["settled_at"],
                                    "since_step_s": None if state["t_cmd"] is None else now - t0 - state["t_cmd"],
                                    "linmot_mm": d.get("linmot_mm"), "distance_mm": d.get("distance_mm"),
                                    "state": d.get("state"), "travel_limit": p["travel"],
                                    "poll_ms": float(np.mean(poll_ms[-50:])) if poll_ms else None})

        def poll():
            ts = time.perf_counter()
            d = link.read_fast()
            te = time.perf_counter()
            poll_ms.append(1000 * (te - ts))
            row = [ts - t0 + READ_DELAY_S, d["sample_count"], d["distance_mm"], d["voltage_v"], d["linmot_mm"],
                   d["state"], PHASES[state["phase"]]]
            polls.append(row)
            batch.append(row)
            state["last"] = d
            emit()
            rest = LIVE_POLL_S - (time.perf_counter() - ts)
            if rest > 0:
                time.sleep(rest)
            return d

        def check(d, expect=STATE_OPEN_LOOP):
            if self.stop_flag.is_set():
                link.set_command(COMMAND_STOP)
                raise RunAborted("stopped by the user")
            if d["state"] != expect:
                if d["state"] == STATE_ESTOP:
                    raise RunAborted("emergency stop (SW1)")
                raise RunAborted(f"the control node left open-loop mode (state {STATE_NAMES.get(d['state'], d['state'])}:"
                                 " PC watchdog, USER button or e-stop)")

        def finish_recording():
            """Stops the recorder and uploads it (phase 'upload'); keeps working after an abort."""
            if not state["recording"]:
                return
            state["recording"] = False
            link.rec_stop()
            st = link.rec_status()
            state["phase"] = "upload"
            emit(force=True)
            state["rec_full"] = st["count"] > REC_CAPACITY     # the ring keeps the last 8 s
            state["rec"] = upload_recording(link, st["count"])

        try:
            st = link.read_status()
            if st.state != STATE_STOPPED:
                raise RunAborted(f"the control node is {st.state_name}; it must be stopped")
            link.set_command(COMMAND_OPEN_LOOP)       # the stroke (zero and limits) was written in step 0
            t_cmd = time.perf_counter()             # the firmware takes commands every 10 ms
            d = poll()
            while d["state"] != STATE_OPEN_LOOP and time.perf_counter() - t_cmd < 0.2:
                d = poll()
            if d["state"] != STATE_OPEN_LOOP:
                raise RunAborted("open-loop mode (command 4) refused: e-stop active, stroke not written since "
                                 "power-up, or a firmware without command 4")
            link.rec_start()
            state["recording"] = True
            t_rec = time.perf_counter()
            while time.perf_counter() - t_rec < p["baseline_s"]:
                check(poll())
            state["t_cmd"] = time.perf_counter() - t0
            state["phase"] = "step"
            link.set_test_speed(v)
            state["event_step"] = link.rec_status()["event_ms"]
            if state["event_step"] is None:
                raise RunAborted("the recorder did not stamp the speed step (REG_REC_EVENT_MS): firmware without "
                                 "the recorder?")
            next_settle = 0.0
            limit_t = max(3.0, p["travel"] / max(v, 1.0) + 1.5)
            rec_left_s = (REC_CAPACITY * 0.010) - p["baseline_s"] - 0.6     # room for the stop in the recording
            while True:
                d = poll()
                check(d)
                since = time.perf_counter() - t0 - state["t_cmd"]
                brake = v * v / (2 * MAX_ACCEL_MM_S2) + v * 0.02
                if d["linmot_mm"] + brake >= p["travel"]:
                    state["ended"] = "settled" if state["settled_at"] is not None else "travel limit"
                    break
                if since > min(limit_t + p["extend_s"], rec_left_s):
                    state["ended"] = "settled" if state["settled_at"] is not None else "timeout"
                    break
                if state["settled_at"] is None and since >= next_settle:
                    next_settle = since + 0.05
                    ts = self._settled(polls, state["t_cmd"], v, p)
                    if ts is not None:          # keep measuring the ramp: more points, better K and tau
                        state["settled_at"] = ts
                if state["settled_at"] is not None and since >= state["settled_at"] + p["extend_s"]:
                    state["ended"] = "settled"
                    break
            state["t_stop"] = time.perf_counter() - t0
            state["phase"] = "stop"
            link.set_test_speed(0)
            state["event_stop"] = link.rec_status()["event_ms"]
            t_end = time.perf_counter() + 0.4                 # the stop is recorded too
            while time.perf_counter() < t_end:
                check(poll())
            finish_recording()
            state["phase"] = "return"
            link.set_test_speed(-min(abs(p["return_speed"]), MAX_SPEED_MM_S))
            t_end = time.perf_counter() + max(4.0, p["travel"] / max(p["return_speed"], 10) + 3)
            while True:
                d = poll()
                check(d)
                if d["linmot_mm"] <= 0.05:
                    break
                if time.perf_counter() > t_end:
                    state["warnings"].append("the way back did not reach 0 mm in time")
                    break
            link.set_test_speed(0)
            t_end = time.perf_counter() + 0.15
            while time.perf_counter() < t_end:
                poll()
            link.set_command(COMMAND_STOP)
        except RunAborted as e:
            state["ended"] = "aborted"
            state["warnings"].append(str(e))
            self._safe_stop(link)
            self._salvage(finish_recording, state)
        except Exception as e:          # noqa: BLE001
            state["ended"] = "error"
            state["warnings"].append(f"{type(e).__name__}: {e}")
            self._safe_stop(link)
            self._salvage(finish_recording, state)
        finally:
            self.busy = False
            self.stop_flag.clear()
            emit(force=True)
        t_cmd = state["t_cmd"] or 0.0
        arr = np.array(polls, dtype=float).reshape(-1, len(POLL_COLUMNS))
        if len(arr):
            arr[:, 0] -= t_cmd
        if state["rec_full"]:
            state["warnings"].append("the recording was longer than 8 s: the control node's ring kept its last 8 s, "
                                     "the start of the run is missing")
        self.run_done.emit({
            "params": p, "polls": arr, "rec": state["rec"], "event_step_ms": state["event_step"],
            "event_stop_ms": state["event_stop"], "settled_at": state["settled_at"],
            "ended": state["ended"] if state["event_step"] is not None else "aborted",
            "stepped": state["event_step"] is not None and state["rec"] is not None and len(state["rec"]) > 10,
            "warnings": state["warnings"],
            "poll_ms": (float(np.mean(poll_ms)) if poll_ms else None, float(np.max(poll_ms)) if poll_ms else None),
            "port": self.port})

    def _salvage(self, finish_recording, state):
        try:
            finish_recording()
        except Exception as e:          # noqa: BLE001
            state["warnings"].append(f"recording not uploaded: {type(e).__name__}: {e}")

    @staticmethod
    def _settled(polls, t_cmd, v, p):
        a = np.array(polls, dtype=float)
        if len(a) < 20:
            return None
        first, tf = sf.frame_times(a[:, 0], a[:, 1])
        tf = tf - t_cmd
        y = a[first, 2]
        m = (tf >= 0) & (y >= DIST_VALID[0]) & (y <= DIST_VALID[1])
        return sf.settled_time(tf[m], y[m], v, hold_s=p["hold_s"], rel_tol=p["rel_tol"])

    def _safe_stop(self, link):
        for _ in range(3):
            try:
                link.set_command(COMMAND_STOP)
                return
            except Exception:           # noqa: BLE001
                time.sleep(0.05)
        self.message.emit("error", "Could not send stop: press SW1 if the LinMot still moves.")


# ====================================================================================== widgets
def equation_pixmap(tex, size=13):
    """Renders a mathtext formula (matplotlib) into a QPixmap; None if matplotlib is missing."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        from matplotlib.mathtext import math_to_image
        buf = io.BytesIO()
        math_to_image(tex, buf, dpi=220, format="png", prop=matplotlib.font_manager.FontProperties(size=size),
                      color=INK)
        pm = QtGui.QPixmap()
        pm.loadFromData(buf.getvalue(), "PNG")
        return pm
    except Exception:                   # noqa: BLE001
        return None


class EquationLabel(QtWidgets.QLabel):
    """A formula image that scales down to the available width, sharp on high-DPI screens."""

    def __init__(self, tex, fallback_html, size=13):
        super().__init__()
        self._pm = equation_pixmap(tex, size)
        self.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        if self._pm is None:
            self.setText(fallback_html)
            self.setTextFormat(Qt.RichText)
        self.setMinimumWidth(50)

    def resizeEvent(self, e):
        super().resizeEvent(e)
        if self._pm is not None:
            w = min(self.width(), int(self._pm.width() / 2.2 * 1.0))
            dpr = self.devicePixelRatioF()
            pm = self._pm.scaledToWidth(int(w * dpr), Qt.SmoothTransformation)
            pm.setDevicePixelRatio(dpr)
            self.setPixmap(pm)
            self.setFixedHeight(int(pm.height() / dpr) + 4)


class StepCard(QtWidgets.QFrame):
    def __init__(self, number, title):
        super().__init__()
        self.setObjectName("card")
        self.setProperty("active", False)
        self.setProperty("done", False)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(14, 12, 14, 14)
        lay.setSpacing(8)
        head = QtWidgets.QHBoxLayout()
        num = QtWidgets.QLabel(str(number))
        num.setObjectName("stepNum")
        t = QtWidgets.QLabel(title)
        t.setObjectName("stepTitle")
        head.addWidget(num)
        head.addWidget(t, 1)
        lay.addLayout(head)
        self.body = QtWidgets.QVBoxLayout()
        self.body.setSpacing(8)
        lay.addLayout(self.body)

    def set_state(self, active, done):
        self.setProperty("active", active)
        self.setProperty("done", done)
        for w in [self] + self.findChildren(QtWidgets.QLabel):
            w.style().unpolish(w)
            w.style().polish(w)


def muted(text):
    lbl = QtWidgets.QLabel(text)
    lbl.setObjectName("muted")
    lbl.setWordWrap(True)
    lbl.setTextFormat(Qt.RichText)
    return lbl


def banner(text, kind):
    colours = {"ok": ("#e9f8ee", "#166534"), "warn": ("#fff4e5", "#92400e"), "error": ("#fdecec", "#991b1b"),
               "info": ("#eef4ff", "#1e3a8a")}
    bg, fg = colours[kind]
    return f"QLabel#banner {{ background: {bg}; color: {fg}; }}", text


def fmt(v, scale=1.0, digits=1, unit=""):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "–"
    return f"{v * scale:.{digits}f}{unit}"


def fmt_pm(v, e, scale=1.0, digits=1):
    if v is None:
        return "–"
    s = f"{v * scale:.{digits}f}"
    if e is None or not math.isfinite(e) or abs(e * scale) > 1e4:
        return s + " ± ?"
    return f"{s} ± {e * scale:.{digits}f}"


# ====================================================================================== main window
class MainWindow(QtWidgets.QMainWindow):
    gui_call = Signal(object)

    def __init__(self, api_port=API_PORT, auto_sim=False):
        super().__init__()
        self.setWindowTitle("ELE340 servo: open-loop step response")
        self.resize(1560, 940)
        self.runs = {}                  # id -> Run
        self.selected = None
        self.overlay_ids = []
        self.live = None                # live plot data while a run is in progress
        self.live_status = {}
        self.connected_port = None
        self.running = False
        self.current_step = 0
        self.log = []
        self.last_run_message = ""
        self.stroke_written = None          # stroke [mm] written since the homed tick, None = not written
        self.show_opts = {"points": True, "fit": True, "residuals": True, "linmot": True, "speed": True}

        self.link = LinkThread()
        self.link.status.connect(self._on_status)
        self.link.connected.connect(self._on_connected)
        self.link.disconnected.connect(self._on_disconnected)
        self.link.failed.connect(lambda m: self._message("error", f"Connection failed: {m}"))
        self.link.progress.connect(self._on_progress)
        self.link.samples.connect(self._on_samples)
        self.link.run_done.connect(self._on_run_done)
        self.link.message.connect(self._message)
        self.link.stroke_done.connect(self._on_stroke_done)
        self.link.start()
        self.gui_call.connect(self._do_gui_call, Qt.QueuedConnection)

        self._build()
        self._load_today()
        self._refresh_ports()
        self._update_check()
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
        split.setStretchFactor(0, 0)
        split.setStretchFactor(1, 1)
        split.setStretchFactor(2, 0)
        split.setSizes([440, 760, 400])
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
        t = QtWidgets.QLabel("Step response")
        t.setObjectName("appTitle")
        s = QtWidgets.QLabel("Open-loop plant identification: K, τ")
        s.setObjectName("appSub")
        titles.addWidget(t)
        titles.addWidget(s)
        lay.addLayout(titles)
        lay.addSpacing(24)
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(170)
        lay.addWidget(self.port_combo)
        rb = QtWidgets.QPushButton("Refresh")
        rb.setToolTip("Refresh the list of serial ports")
        rb.clicked.connect(self._refresh_ports)
        lay.addWidget(rb)
        self.btn_connect = QtWidgets.QPushButton("Connect")
        self.btn_connect.setObjectName("primary")
        self.btn_connect.clicked.connect(self._connect_clicked)
        lay.addWidget(self.btn_connect)
        lay.addSpacing(12)
        self.badges = {}
        for key, title in [("state", "State"), ("distance", "Distance"), ("linmot", "LinMot"), ("fps", "Frames"),
                           ("poll", "Poll")]:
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
        panel.setMinimumWidth(410)
        lay = QtWidgets.QVBoxLayout(panel)
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(8)
        h = QtWidgets.QLabel("Runs")
        h.setObjectName("sectionTitle")
        lay.addWidget(h)
        lay.addWidget(muted("Click a run to see it. Tick runs to overlay them (distance change from y<sub>0</sub>)."))
        self.run_list = QtWidgets.QListWidget()
        self.run_list.setWordWrap(True)
        self.run_list.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.run_list.itemSelectionChanged.connect(self._list_selection)
        self.run_list.itemChanged.connect(self._list_checked)
        lay.addWidget(self.run_list, 3)
        row = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("+  New run")
        b.setObjectName("primary")
        b.clicked.connect(self._new_run_clicked)
        row.addWidget(b)
        b = QtWidgets.QPushButton("Open…")
        b.clicked.connect(self._open_clicked)
        row.addWidget(b)
        b = QtWidgets.QPushButton("Remove")
        b.setToolTip("Remove from the list (the file stays)")
        b.clicked.connect(self._remove_clicked)
        row.addWidget(b)
        lay.addLayout(row)
        lay.addSpacing(6)
        h = QtWidgets.QLabel("Comparison")
        h.setObjectName("sectionTitle")
        lay.addWidget(h)
        self.table = QtWidgets.QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(["#", "u", "K", "τ", "τₚ", "τ−τₚ", "RMS"])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.table.horizontalHeader().setMinimumSectionSize(28)
        self.table.verticalHeader().setDefaultSectionSize(24)
        lay.addWidget(self.table, 2)
        lay.addWidget(muted("u in mm/s; τ (dead time), τₚ (firmware ramp) and τ−τₚ (after the pulses) in ms; "
                            "RMS residual in mm."))
        self.table_mean = muted("")
        lay.addWidget(self.table_mean)
        b = QtWidgets.QPushButton("Export table (CSV)…")
        b.clicked.connect(self._export_table_clicked)
        lay.addWidget(b)
        return panel

    def _build_center(self):
        panel = QtWidgets.QFrame()
        panel.setObjectName("panel")
        lay = QtWidgets.QVBoxLayout(panel)
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(6)
        head = QtWidgets.QHBoxLayout()
        self.plot_title = QtWidgets.QLabel("No run yet")
        self.plot_title.setObjectName("sectionTitle")
        head.addWidget(self.plot_title, 1)
        self.show_boxes = {}
        for key, title in [("points", "Measured points"), ("fit", "Fitted curve"), ("residuals", "Residuals"),
                           ("linmot", "LinMot motion"), ("speed", "Speed plot")]:
            cb = QtWidgets.QCheckBox(title)
            cb.setChecked(self.show_opts[key])
            cb.toggled.connect(lambda on, k=key: self._show_toggled(k, on))
            self.show_boxes[key] = cb
            head.addWidget(cb)
        b = QtWidgets.QPushButton("Save PNG…")
        b.clicked.connect(self._export_plot_clicked)
        head.addWidget(b)
        lay.addLayout(head)

        pg.setConfigOptions(antialias=True, background="w", foreground="#374151")
        self.plots = QtWidgets.QSplitter(Qt.Vertical)
        self.p_dist = pg.PlotWidget()
        self.p_speed = pg.PlotWidget()
        self.p_res = pg.PlotWidget()
        for pw, ylab in [(self.p_dist, "distance y [mm]"), (self.p_speed, "speed [mm/s]"),
                         (self.p_res, "res. [mm]")]:
            pw.showGrid(x=True, y=True, alpha=0.15)
            pw.setLabel("left", ylab)
            pw.setLabel("bottom", "time since the speed step t [s]")
            pw.getAxis("left").setWidth(60)
            self.plots.addWidget(pw)
        self.p_speed.setXLink(self.p_dist)
        self.p_res.setXLink(self.p_dist)
        self.plots.setSizes([500, 250, 190])
        lay.addWidget(self.plots, 1)
        self.legend = self.p_dist.addLegend(offset=(-10, 10), labelTextSize="9pt", brush=pg.mkBrush(255, 255, 255, 215),
                                            pen=pg.mkPen("#e3e7ee"))
        self.legend_speed = self.p_speed.addLegend(offset=(10, 10), labelTextSize="9pt",
                                                   brush=pg.mkBrush(255, 255, 255, 215), pen=pg.mkPen("#e3e7ee"))
        self.legend_speed.setColumnCount(2)
        # crosshair
        self.cross_v = pg.InfiniteLine(angle=90, pen=pg.mkPen("#9ca3af", width=1, style=Qt.DashLine))
        self.cross_h = pg.InfiniteLine(angle=0, pen=pg.mkPen("#9ca3af", width=1, style=Qt.DashLine))
        self.cross_txt = pg.TextItem(color="#374151", anchor=(0, 1), fill=pg.mkBrush(255, 255, 255, 220))
        for it in (self.cross_v, self.cross_h, self.cross_txt):
            self.p_dist.addItem(it, ignoreBounds=True)
        self._mouse_proxy = pg.SignalProxy(self.p_dist.scene().sigMouseMoved, rateLimit=60, slot=self._mouse_moved)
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

        # 0: setup
        c = StepCard("0", "Set up the rig")
        c.body.addWidget(muted(
            "1. Press <b>Home</b> on the LinMot drive: the slider stops at the drive's 0 mm.<br>"
            f"2. Put the target (white board) upright in front of the sensor, about <b>{SETUP_MM[0]}–{SETUP_MM[1]} mm</b> "
            "away, and keep it still. Precision does not matter: the Sharp sensor is less noisy at short "
            "distances, and a run moves the sensor up to 200 mm closer, so the distance must stay above ~250 mm.<br>"
            "3. Keep a hand near <b>SW1</b> (e-stop on the control node)."))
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
        self.cb_homed = QtWidgets.QCheckBox("Drive homed and target placed")
        self.cb_homed.toggled.connect(self._homed_toggled)
        c.body.addWidget(self.cb_homed)
        c.body.addWidget(muted("Ticking it writes the stroke to the control node: the LinMot's position becomes "
                               "the zero, with soft limits 0 to stroke − 5 mm. Untick and tick again after homing."))
        self.cards.append(c)

        # 1: new run
        c = StepCard("1", "New run")
        c.body.addWidget(muted("Each run is kept in the list on the left and saved to "
                               "<code>data/step/&lt;date&gt;/</code>. Repeat runs and vary the speed to compare."))
        b = QtWidgets.QPushButton("+  New run")
        b.setObjectName("primary")
        b.clicked.connect(self._new_run_clicked)
        c.body.addWidget(b)
        self.cards.append(c)

        # 2: parameters
        c = StepCard("2", "Speed and travel")
        form = QtWidgets.QFormLayout()
        form.setLabelAlignment(Qt.AlignLeft)
        form.setHorizontalSpacing(12)
        self.sp_speed = self._spin(10, MAX_SPEED_MM_S, 100, 10, " mm/s")
        self.sp_travel = self._spin(20, 205, 200, 5, " mm")
        self.sp_stroke = self._spin(50, 1000, STROKE_DEFAULT, 5, " mm")
        form.addRow("Speed step u", self.sp_speed)
        form.addRow("Travel limit", self.sp_travel)
        form.addRow("Stroke", self.sp_stroke)
        c.body.addLayout(form)
        fold = QtWidgets.QToolButton()
        fold.setObjectName("fold")
        fold.setText("▸ Advanced: baseline and settle criteria")
        fold.setCheckable(True)
        c.body.addWidget(fold)
        adv = QtWidgets.QWidget()
        af = QtWidgets.QFormLayout(adv)
        af.setContentsMargins(12, 0, 0, 0)
        self.sp_base = self._dspin(0.3, 5.0, 1.0, 0.1, " s", 1)
        self.sp_hold = self._dspin(0.2, 2.0, 0.5, 0.05, " s", 2)
        self.sp_tol = self._dspin(1, 30, 5, 1, " %", 0)
        self.sp_return = self._spin(20, MAX_SPEED_MM_S, 100, 10, " mm/s")
        self.sp_extend = self._dspin(0.0, 3.0, 1.0, 0.1, " s", 1)
        af.addRow("Baseline before the step", self.sp_base)
        af.addRow("Constant speed held for", self.sp_hold)
        af.addRow("Keep measuring after that", self.sp_extend)
        af.addRow("Slope tolerance", self.sp_tol)
        af.addRow("Speed back to 0 mm", self.sp_return)
        adv.setVisible(False)
        fold.toggled.connect(lambda on: (adv.setVisible(on), fold.setText(
            ("▾" if on else "▸") + " Advanced: baseline and settle criteria")))
        c.body.addWidget(adv)
        self.check_label = QtWidgets.QLabel()
        self.check_label.setObjectName("banner")
        self.check_label.setWordWrap(True)
        c.body.addWidget(self.check_label)
        for w in (self.sp_speed, self.sp_travel, self.sp_stroke, self.sp_hold):
            w.valueChanged.connect(self._update_check)
        self.sp_stroke.valueChanged.connect(lambda v: self.sp_travel.setMaximum(max(20, v - 5)))
        self.sp_stroke.editingFinished.connect(self._stroke_changed)
        row = QtWidgets.QHBoxLayout()
        self.btn_run = QtWidgets.QPushButton("▶  Run")
        self.btn_run.setObjectName("primary")
        self.btn_run.clicked.connect(self._run_clicked)
        row.addWidget(self.btn_run, 1)
        c.body.addLayout(row)
        self.cards.append(c)

        # 3: running
        c = StepCard("3", "Run")
        c.body.addWidget(muted("The control node records every 10 ms frame (distance, voltage, LinMot position, "
                               "speed) and the exact time of the speed step. 1 s standing still (baseline), then the "
                               "step. Once the distance has fallen at a constant speed for the hold time, the run "
                               "measures on for up to 1 s (while the travel lasts), stops, the app uploads the "
                               "recording and the LinMot returns to 0 mm. <b>STOP</b> at the top stops at once."))
        self.run_phase = QtWidgets.QLabel("Waiting")
        self.run_phase.setObjectName("stepTitle")
        c.body.addWidget(self.run_phase)
        self.run_bar = QtWidgets.QProgressBar()
        self.run_bar.setRange(0, 1000)
        self.run_bar.setFormat("travel %p %")
        c.body.addWidget(self.run_bar)
        self.run_info = muted("")
        c.body.addWidget(self.run_info)
        self.run_banner = QtWidgets.QLabel()
        self.run_banner.setObjectName("banner")
        self.run_banner.setWordWrap(True)
        self.run_banner.setVisible(False)
        c.body.addWidget(self.run_banner)
        self.cards.append(c)

        # 4: fit
        c = StepCard("4", "Fit the model")
        c.body.addWidget(muted("Plant P(s) and its response to a speed step u at t = 0:"))
        c.body.addWidget(EquationLabel(r"$P(s)=\dfrac{K\,e^{-\tau s}}{s}$", "P(s) = K e<sup>−τs</sup> / s", 12))
        c.body.addWidget(EquationLabel(r"$y(t)=y_0-K\,u\,(t-\tau),\quad t\geq\tau$",
                                       "y(t) = y<sub>0</sub> − K u (t − τ), t ≥ τ", 12))
        c.body.addWidget(EquationLabel(r"$y(t)=y_0,\quad t<\tau$", "y(t) = y<sub>0</sub>, t &lt; τ", 12))
        c.body.addWidget(muted("K: gain, τ: dead time (lecture 11-04), y<sub>0</sub>: distance "
                               "before the step. Least squares over all recorded points up to the stop command "
                               "(scipy curve_fit); t = 0 when the control node received the speed step."))
        sp = QtWidgets.QLabel("Starting point")
        sp.setObjectName("stepTitle")
        c.body.addWidget(sp)
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        self.sp_K = self._dspin(0.2, 5.0, 1.0, 0.01, "", 3)
        self.sp_tau = self._dspin(0, 500, 60, 1, " ms", 1)
        self.sp_y0 = self._dspin(0, 2000, 450, 1, " mm", 1)
        for i, (name, w) in enumerate([("K", self.sp_K), ("τ", self.sp_tau), ("y₀", self.sp_y0)]):
            grid.addWidget(QtWidgets.QLabel(name), i, 0)
            grid.addWidget(w, i, 1)
        grid.setColumnStretch(1, 1)
        c.body.addLayout(grid)
        row = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("Auto")
        b.setToolTip("Starting point from the data: baseline, and a line through the second half of the ramp")
        b.clicked.connect(self._auto_clicked)
        row.addWidget(b)
        self.btn_fit = QtWidgets.QPushButton("Fit")
        self.btn_fit.setObjectName("primary")
        self.btn_fit.clicked.connect(self._fit_clicked)
        row.addWidget(self.btn_fit, 1)
        c.body.addLayout(row)
        self.cards.append(c)

        # 5: results
        c = StepCard("5", "Results")
        self.res_grid = QtWidgets.QGridLayout()
        self.res_grid.setHorizontalSpacing(14)
        self.res_grid.setVerticalSpacing(4)
        self.res_labels = {}
        rows = [("K", "K  (gain)"), ("tau", "τ  (dead time)"), ("y0", "y₀"), ("rms", "RMS residual"), ("r2", "R²"),
                ("n", "points"), ("tau_p", "τ_p  (pulses)"), ("tau_drive", "τ − τ_p  (after the pulses)")]
        for i, (k, title) in enumerate(rows):
            self.res_grid.addWidget(QtWidgets.QLabel(title), i, 0)
            v = QtWidgets.QLabel("–")
            v.setTextInteractionFlags(Qt.TextSelectableByMouse)
            v.setStyleSheet("font-weight: 600;")
            self.res_labels[k] = v
            self.res_grid.addWidget(v, i, 1)
        c.body.addLayout(self.res_grid)
        c.body.addWidget(muted("τ is the lecture's dead time: where the ramp's line crosses y<sub>0</sub>. The "
                               "firmware's acceleration ramp is in τ_p (the same fit to the firmware's "
                               "pulse count); τ − τ_p is what happens after the pulses (drive, sensor, filter, ADC, "
                               "RS-422)."))
        self.res_banner = QtWidgets.QLabel()
        self.res_banner.setObjectName("banner")
        self.res_banner.setWordWrap(True)
        self.res_banner.setVisible(False)
        c.body.addWidget(self.res_banner)
        b = QtWidgets.QPushButton("+  Next run")
        b.setObjectName("primary")
        b.clicked.connect(self._new_run_clicked)
        c.body.addWidget(b)
        self.cards.append(c)

        for c in self.cards:
            lay.addWidget(c)
        lay.addStretch(1)
        scroll.setWidget(holder)
        scroll.setMinimumWidth(380)
        self.step_scroll = scroll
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

    # ---------------------------------------------------------------- steps
    def _set_step(self, n):
        self.current_step = n
        for i, c in enumerate(self.cards):
            c.set_state(i == n, i < n)
        QtCore.QTimer.singleShot(0, lambda: self.step_scroll.ensureWidgetVisible(self.cards[n], 0, 10))

    def _advance_from_setup(self):
        if self.cb_homed.isChecked() and self.current_step == 0:
            self._set_step(1)

    def _homed_toggled(self, on):
        """Ticked: write the stroke, which makes the LinMot's position the zero (the drive is homed now)."""
        self.stroke_written = None
        if on and self.connected_port and not self.running:
            self.link.request("stroke", int(self.sp_stroke.value()))
        self._update_check()
        self._advance_from_setup()

    def _stroke_changed(self):
        if self.cb_homed.isChecked() and self.connected_port and not self.running and \
                self.stroke_written != int(self.sp_stroke.value()):
            self.stroke_written = None
            self.link.request("stroke", int(self.sp_stroke.value()))
            self._update_check()

    def _on_stroke_done(self, ok, mm, err):
        if ok:
            self.stroke_written = mm
            self._message("info", f"Stroke {mm} mm written: the LinMot's position is the zero now, soft limits "
                                  f"0-{mm - 5} mm.")
        else:
            self.stroke_written = None
            self._message("error", f"Stroke not written: {err}")
        self._update_check()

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

    # ---------------------------------------------------------------- connection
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
                self._message("warn", "Stop the run before disconnecting.")
                return
            self.link.request("disconnect")
        else:
            self.btn_connect.setEnabled(False)
            self.btn_connect.setText("Connecting…")
            self.link.request("connect", self.port_combo.currentText())

    def _on_connected(self, port, st):
        self.connected_port = port
        self.stroke_written = None
        self.btn_connect.setEnabled(True)
        self.btn_connect.setText("Disconnect")
        self.btn_connect.setObjectName("")
        self.btn_connect.style().unpolish(self.btn_connect)
        self.btn_connect.style().polish(self.btn_connect)
        self.port_combo.setEnabled(False)
        self.cb_homed.setChecked(False)
        extra = ""
        if port == SIMULATOR:
            s = self.link.link
            extra = f" (simulated plant: K {s.K}, dead time {1000 * s.tau:.0f} ms, sensor noise and drift)"
        elif not st.get("curve_count"):
            self._message("warn", "No calibration curve is stored: the distance register stays 0.")
        self._message("info", f"Connected to {port}{extra}.")
        self._on_status(st)
        self._update_check()

    def _on_disconnected(self, port):
        self.connected_port = None
        self.btn_connect.setEnabled(True)
        self.btn_connect.setText("Connect")
        self.btn_connect.setObjectName("primary")
        self.btn_connect.style().unpolish(self.btn_connect)
        self.btn_connect.style().polish(self.btn_connect)
        self.port_combo.setEnabled(True)
        for b, title in self.badges.values():
            b.setText(f"{title}  –")
        self._message("info", f"Disconnected from {port}.")
        self._update_setup(None)
        self._update_check()

    def _badge(self, key, value, colour=None):
        b, title = self.badges[key]
        c = f"color:{colour};" if colour else ""
        b.setText(f"<span style='color:{MUTED}'>{title}</span>&nbsp; <b style='{c}'>{value}</b>")

    def _on_status(self, st):
        self.live_status = st
        state = st.get("state")
        colour = {STATE_STOPPED: MUTED, STATE_OPEN_LOOP: ACCENT, STATE_ESTOP: DANGER}.get(state, OK)
        self._badge("state", st.get("state_name", "–"), colour)
        d = st.get("distance_mm")
        self._badge("distance", f"{d} mm" if d else "–")
        self._badge("linmot", f"{st.get('linmot_mm', 0):.1f} mm")
        if st.get("fps") is not None:
            self._badge("fps", f"{st['fps']:.0f}/s", OK if 90 <= st["fps"] <= 110 else WARN)
        if st.get("poll_ms") is not None:
            self._badge("poll", f"{st['poll_ms']:.1f} ms")
        self._update_setup(d)

    def _update_setup(self, d):
        if not self.connected_port or d is None:
            self.setup_dot.setStyleSheet(f"color: {MUTED}; font-size: 20pt;")
            self.setup_value.setText("– mm")
            self.setup_hint.setText("not connected")
            return
        self.setup_value.setText(f"{d} mm" if d else "– mm")
        lo, hi = SETUP_MM
        if not d:
            colour, hint = DANGER, "no valid distance (target missing or out of 180–1150 mm)"
        elif lo - SETUP_TOLERANCE_MM <= d <= hi + SETUP_TOLERANCE_MM:
            colour, hint = OK, "good distance"
        elif d < lo:
            colour, hint = WARN, f"move the target away, to about {lo}–{hi} mm"
        else:
            colour, hint = WARN, f"move the target closer, to about {lo}–{hi} mm"
        self.setup_dot.setStyleSheet(f"color: {colour}; font-size: 20pt;")
        self.setup_hint.setText(hint)

    def _stop_clicked(self):
        self.link.request_stop()
        self._message("warn", "STOP pressed.")

    # ---------------------------------------------------------------- run
    def _params(self):
        return {"speed": float(self.sp_speed.value()), "travel": float(self.sp_travel.value()),
                "stroke": int(self.sp_stroke.value()), "baseline_s": float(self.sp_base.value()),
                "hold_s": float(self.sp_hold.value()), "rel_tol": float(self.sp_tol.value()) / 100.0,
                "return_speed": float(self.sp_return.value()), "extend_s": float(self.sp_extend.value())}

    def _stroke_check(self, p=None):
        p = p or self._params()
        travel = min(p["travel"], p["stroke"] - 5)
        need = sf.needed_travel(p["speed"], hold_s=p["hold_s"])
        vmax = sf.max_speed(travel, hold_s=p["hold_s"])
        return {"ok": need <= travel, "needed_mm": need, "travel_mm": travel, "max_speed": vmax}

    def _update_check(self, *_):
        c = self._stroke_check()
        if c["ok"]:
            self._set_banner(self.check_label, f"✓ Needs about {c['needed_mm']:.0f} mm of the {c['travel_mm']:.0f} mm "
                                               f"travel (ramp, dead time, {self.sp_hold.value():.2f} s at constant "
                                               "speed, braking).", "ok")
        else:
            self._set_banner(self.check_label, f"Speed too high for the travel: it needs about {c['needed_mm']:.0f} mm "
                                               f"but only {c['travel_mm']:.0f} mm are available. Max usable speed: "
                                               f"about {math.floor(c['max_speed']):.0f} mm/s.", "error")
        reasons = []
        if not self.connected_port:
            reasons.append("connect first")
        if not self.cb_homed.isChecked():
            reasons.append("tick 'Drive homed and target placed' in step 0")
        elif self.connected_port and self.stroke_written is None:
            reasons.append("stroke not written yet (step 0)")
        if not c["ok"]:
            reasons.append("lower the speed or raise the travel")
        if self.running:
            reasons.append("a run is in progress")
        self.btn_run.setEnabled(not reasons)
        self.btn_run.setToolTip("; ".join(reasons) if reasons else "Start the run")
        return c, reasons

    def _new_run_clicked(self):
        if self.running:
            return
        self._set_step(2 if self.cb_homed.isChecked() else 0)
        if not self.cb_homed.isChecked():
            self._message("info", "Set up the rig first (step 0), then tick the box.")
        self._update_check()

    def _run_clicked(self):
        c, reasons = self._update_check()
        if reasons:
            self._message("warn", "Cannot run: " + "; ".join(reasons))
            return False
        p = self._params()
        self.running = True
        self._update_check()
        self.live = {"t": [], "y": [], "lin": [], "count": [], "speed": p["speed"], "base": None}
        self._set_banner(self.run_banner, "", "info")
        self.run_phase.setText("Starting…")
        self._set_step(3)
        self._plot_live()
        self.link.request("run", p)
        self._message("info", f"Run started: {p['speed']:.0f} mm/s, travel limit {p['travel']:.0f} mm.")
        return True

    def _on_progress(self, pr):
        names = {"baseline": "Baseline: standing still (recording)", "step": "Speed step: waiting for a constant speed",
                 "stop": "Stopping", "upload": "Uploading the recording", "return": "Returning to 0 mm"}
        name = names.get(pr["phase"], pr["phase"])
        if pr["phase"] == "step" and pr.get("settled") is not None:
            name = f"Constant speed since {pr['settled']:.2f} s: measuring the ramp"
        self.run_phase.setText(name)
        lin = pr.get("linmot_mm") or 0.0
        self.run_bar.setValue(int(1000 * max(0.0, min(1.0, lin / max(pr["travel_limit"], 1)))))
        since = pr.get("since_step_s")
        self.run_info.setText(
            f"elapsed {pr['elapsed_s']:.1f} s" + (f" · {since:.2f} s since the step" if since is not None else "") +
            f" · LinMot {lin:.1f} mm · distance {pr.get('distance_mm')} mm" +
            (f" · poll {pr['poll_ms']:.1f} ms" if pr.get("poll_ms") else ""))
        if pr.get("distance_mm") is not None:
            self._badge("distance", f"{pr['distance_mm']} mm")
            self._badge("linmot", f"{lin:.1f} mm")
            self._badge("state", STATE_NAMES.get(pr.get("state"), "–"), ACCENT)
        self.last_run_message = self.run_phase.text()

    def _on_samples(self, rows):
        if self.live is None:
            return
        for r in rows:
            if r[6] > PHASES["stop"]:
                continue
            self.live["t"].append(r[0])
            self.live["y"].append(r[2])
            self.live["lin"].append(r[4])
            self.live["count"].append(r[1])
        self._plot_live()

    def _on_run_done(self, res):
        self.running = False
        self.live = None
        if not res.get("stepped"):
            msg = "; ".join(res.get("warnings", [])) or res.get("error", "run failed")
            self._set_banner(self.run_banner, f"Run aborted before the speed step: {msg}", "error")
            self.run_phase.setText("Aborted")
            self._message("error", f"Run aborted: {msg}")
            self.cb_homed.setChecked(False)
            self._update_check()
            self._set_step(0)
            return
        p = res["params"]
        rid = max(self.runs, default=0) + 1
        r = Run(rid)
        r.speed, r.travel_limit, r.stroke = p["speed"], p["travel"], p["stroke"]
        r.baseline_s, r.hold_s, r.rel_tol = p["baseline_s"], p["hold_s"], p["rel_tol"]
        r.port, r.ended, r.settled_at = res["port"], res["ended"], res["settled_at"]
        r.polls, r.poll_ms, r.warnings = res["polls"], res["poll_ms"], list(res["warnings"])
        ev, ev2 = res["event_step_ms"], res["event_stop_ms"]
        r.event_step_ms, r.event_stop_ms = ev, ev2
        rec = np.array(res["rec"], dtype=float)
        rec[:, 0] = (rec[:, 0] - ev) / 1000.0
        r.rec = rec
        r.t_stop = (ev2 - ev) / 1000.0 if ev2 is not None and ev2 != ev else float(rec[-1, 0])
        self.runs[rid] = r
        g = r.guess()
        self._set_starting_point(g)
        self._save(r)
        self._add_list_item(r)
        self._select(rid)
        self._update_table()
        if r.ended == "settled":
            self._set_banner(self.run_banner, f"✓ Settled: constant speed reached {r.settled_at:.2f} s after the "
                                              f"step. Saved as {r.path.name}.", "ok")
            self.run_phase.setText("Done")
            self._set_step(4)
        elif r.ended == "travel limit":
            c = self._stroke_check(p)
            self._set_banner(self.run_banner, "The stroke was too short: the distance did not settle at a constant "
                                              f"speed before the travel limit ({r.travel_limit:.0f} mm). Use a lower "
                                              f"speed (about {math.floor(c['max_speed'] * 0.8):.0f} mm/s) or more "
                                              "travel. The points are kept, but the fit is less reliable.", "warn")
            self.run_phase.setText("Stopped at the travel limit")
            self._set_step(4)
        else:
            msg = "; ".join(r.warnings) or r.ended
            self._set_banner(self.run_banner, f"Run ended early ({r.ended}): {msg}. Press Home on the drive before "
                                              "the next run.", "error")
            self.run_phase.setText("Ended early")
            self.cb_homed.setChecked(False)
            self._set_step(4)
        self._update_check()
        self._message("info", f"Run #{rid} finished: {r.ended}.")

    # ---------------------------------------------------------------- runs list and table
    def _add_list_item(self, r):
        self.run_list.blockSignals(True)
        it = QtWidgets.QListWidgetItem(r.label())
        it.setData(Qt.UserRole, r.id)
        it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
        it.setCheckState(Qt.Unchecked)
        pm = QtGui.QPixmap(14, 14)
        pm.fill(Qt.transparent)
        painter = QtGui.QPainter(pm)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.setBrush(QtGui.QColor(r.colour))
        painter.setPen(Qt.NoPen)
        painter.drawEllipse(1, 1, 12, 12)
        painter.end()
        it.setIcon(QtGui.QIcon(pm))
        self.run_list.addItem(it)
        self.run_list.blockSignals(False)

    def _item(self, rid):
        for i in range(self.run_list.count()):
            if self.run_list.item(i).data(Qt.UserRole) == rid:
                return self.run_list.item(i)
        return None

    def _refresh_item(self, r):
        it = self._item(r.id)
        if it is not None:
            self.run_list.blockSignals(True)
            it.setText(r.label())
            self.run_list.blockSignals(False)

    def _list_selection(self):
        items = self.run_list.selectedItems()
        if items:
            self.selected = items[0].data(Qt.UserRole)
            r = self.runs[self.selected]
            self._set_starting_point(r.p0 if r.p0 else r.guess())
            if r.p0 and r.fit:
                self._set_starting_point(r.p0)
            self._show_results(r)
            self._redraw()

    def _list_checked(self, _item):
        self.overlay_ids = [self.run_list.item(i).data(Qt.UserRole) for i in range(self.run_list.count())
                            if self.run_list.item(i).checkState() == Qt.Checked]
        self._redraw()

    def _select(self, rid):
        it = self._item(rid)
        if it is not None:
            self.run_list.setCurrentItem(it)
        else:
            self.selected = rid
            self._redraw()

    def _update_table(self):
        runs = sorted(self.runs.values(), key=lambda r: r.id)
        self.table.setRowCount(len(runs))
        for i, r in enumerate(runs):
            f, c = r.fit, r.corrected()
            fp = r.fit_p or {}
            vals = [f"#{r.id}", f"{r.speed:.0f}",
                    fmt(f and f["K"], 1, 3), fmt(f and f["tau"], 1000, 0), fmt(fp.get("tau_p"), 1000, 0),
                    fmt(c.get("tau_drive"), 1000, 0), fmt(f and f["rms"], 1, 1)]
            for j, v in enumerate(vals):
                it = QtWidgets.QTableWidgetItem(v)
                it.setTextAlignment(Qt.AlignCenter)
                if j == 0:
                    it.setForeground(QtGui.QColor(r.colour))
                self.table.setItem(i, j, it)
        fitted = [r.fit for r in runs if r.fit]
        if len(fitted) >= 2:
            K = np.array([f["K"] for f in fitted])
            tau = np.array([f["tau"] for f in fitted]) * 1000
            s = np.array([r.corrected().get("tau_drive", np.nan) for r in runs if r.fit]) * 1000
            self.table_mean.setText(f"Mean ± std of {len(fitted)} fits: K {K.mean():.3f} ± {K.std(ddof=1):.3f}, "
                                    f"τ {tau.mean():.0f} ± {tau.std(ddof=1):.0f} ms, τ−τₚ {np.nanmean(s):.0f} ± "
                                    f"{s.std(ddof=1):.0f} ms")
        else:
            self.table_mean.setText("")

    def _table_rows(self):
        out = []
        for r in sorted(self.runs.values(), key=lambda r: r.id):
            f, c, fp = r.fit or {}, r.corrected(), r.fit_p or {}
            out.append({"run": r.id, "file": r.path.name if r.path else "", "speed_mm_s": r.speed, "ended": r.ended,
                        "K": f.get("K"), "K_err": f.get("K_err"), "tau_ms": _ms(f.get("tau")),
                        "tau_err_ms": _ms(f.get("tau_err")), "y0_mm": f.get("y0"), "y0_err_mm": f.get("y0_err"),
                        "rms_mm": f.get("rms"), "r2": f.get("r2"), "n": f.get("n"),
                        "tau_p_ms": _ms(fp.get("tau_p")), "tau_drive_ms": _ms(c.get("tau_drive")),
                        "settled_at_s": r.settled_at, "poll_ms_mean": r.poll_ms[0]})
        return out

    def export_table(self, path):
        rows = self._table_rows()
        path = Path(path)
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ["run"])
            w.writeheader()
            w.writerows(rows)
        self._message("info", f"Table saved to {path}.")
        return str(path)

    def _export_table_clicked(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Export table", str(DATA_DIR / "step-runs.csv"),
                                                        "CSV (*.csv)")
        if path:
            self.export_table(path)

    def export_plot(self, path):
        self.plots.grab().save(str(path))
        self._message("info", f"Plot saved to {path}.")
        return str(path)

    def _export_plot_clicked(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save plot", str(DATA_DIR / "step-plot.png"),
                                                        "PNG (*.png)")
        if path:
            self.export_plot(path)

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

    # ---------------------------------------------------------------- files
    def _save(self, r):
        day = r.created[:10]
        folder = DATA_DIR / day
        folder.mkdir(parents=True, exist_ok=True)
        if r.path is None:
            path = folder / f"run-{r.id}-v{r.speed:.0f}.json"
            k = 2
            while path.exists():
                path = folder / f"run-{r.id}-v{r.speed:.0f}-{k}.json"
                k += 1
            r.path = path
        r.path.write_text(json.dumps(r.to_json(), indent=1), encoding="utf-8")
        return str(r.path)

    def load(self, path):
        path = Path(path)
        d = json.loads(path.read_text(encoding="utf-8"))
        rid = int(d.get("id", 0))
        if rid in self.runs or rid <= 0:
            rid = max(self.runs, default=0) + 1
        r = Run.from_json(d, rid)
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
            if self.runs:
                self._message("info", f"Loaded {len(self.runs)} run(s) from {folder}.")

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

    # ---------------------------------------------------------------- fit
    def _set_starting_point(self, g):
        if not g:
            return
        self.sp_K.setValue(g.get("K", 1.0))
        self.sp_tau.setValue(1000 * g.get("tau", 0.06))
        self.sp_y0.setValue(g.get("y0", 450.0))

    def _auto_clicked(self):
        if self.selected in self.runs:
            self._set_starting_point(self.runs[self.selected].guess())

    def fit_run(self, rid=None, p0=None):
        rid = self.selected if rid is None else rid
        if rid not in self.runs:
            raise ValueError("no run selected")
        r = self.runs[rid]
        if p0 is None:
            p0 = {"K": self.sp_K.value(), "tau": self.sp_tau.value() / 1000,
                  "y0": self.sp_y0.value()}
        r.do_fit(p0)
        self._save(r)
        self._refresh_item(r)
        self._update_table()
        if rid == self.selected:
            self._show_results(r)
        self._redraw()
        self._set_step(5)
        self._message("info", f"Run #{rid}: K {r.fit['K']:.3f}, τ {1000 * r.fit['tau']:.1f} ms, "
                              f"RMS {r.fit['rms']:.2f} mm.")
        return r.fit

    def _fit_clicked(self):
        try:
            self.fit_run()
        except Exception as e:          # noqa: BLE001
            self._message("error", f"Fit failed: {e}")

    def _show_results(self, r):
        f, fp, c = r.fit, r.fit_p, r.corrected()
        L = self.res_labels
        if not f:
            for v in L.values():
                v.setText("–")
            self._set_banner(self.res_banner, "", "info")
            return
        L["K"].setText(fmt_pm(f["K"], f["K_err"], 1, 3))
        L["tau"].setText(fmt_pm(f["tau"], f["tau_err"], 1000, 1) + " ms")
        L["y0"].setText(fmt_pm(f["y0"], f["y0_err"], 1, 1) + " mm")
        L["rms"].setText(fmt(f["rms"], 1, 2, " mm"))
        L["r2"].setText(fmt(f["r2"], 1, 5))
        L["n"].setText(str(f["n"]))
        L["tau_p"].setText(fmt(fp and fp["tau_p"], 1000, 1, " ms") if fp else "–")
        L["tau_drive"].setText(fmt(c.get("tau_drive"), 1000, 1, " ms"))
        warn = []
        if not 0.9 <= f["K"] <= 1.1:
            warn.append(f"K = {f['K']:.3f} is far from 1: check the calibration curve's slope.")
        if r.ended != "settled":
            warn.append(f"This run ended with '{r.ended}', not settled.")
        self._set_banner(self.res_banner, " ".join(warn), "warn")

    # ---------------------------------------------------------------- plotting
    def _show_toggled(self, key, on):
        self.show_opts[key] = on
        self._redraw()

    def _clear_plots(self):
        for pw in (self.p_dist, self.p_speed, self.p_res):
            for it in list(pw.getPlotItem().items):
                if it not in (self.cross_v, self.cross_h, self.cross_txt):
                    pw.removeItem(it)
        self.legend.clear()
        self.legend_speed.clear()

    def _plot_live(self):
        if self.live is None:
            return
        self._clear_plots()
        L = self.live
        self.plot_title.setText(f"Run in progress: {L['speed']:.0f} mm/s")
        self.p_dist.setLabel("bottom", "time since the start of the run [s]")
        self.p_dist.setLabel("left", "distance y [mm]")
        if L["t"]:
            t = np.array(L["t"])
            y = np.array(L["y"], dtype=float)
            ok = (y >= DIST_VALID[0]) & (y <= DIST_VALID[1])
            self.p_dist.addItem(pg.ScatterPlotItem(t[ok], y[ok], size=5, pen=None, brush=pg.mkBrush(37, 99, 235, 170),
                                                   name="measured distance"))
            if L["base"] is None and ok.sum() > 5:
                L["base"] = float(np.median(y[ok][:20]))
            if L["base"] is not None:
                self.p_dist.plot(t, L["base"] - np.array(L["lin"]), pen=pg.mkPen("#9ca3af", width=1.5, style=Qt.DashLine),
                                 name="y₀ − LinMot position")
            self.p_dist.setTitle("live view (PC polling); the fit uses the control node's recording", size="9pt",
                                 color="#6b7280")
        self.p_speed.setVisible(False)
        self.p_res.setVisible(False)

    def _redraw(self):
        if self.live is not None:
            self._plot_live()
            return
        self._clear_plots()
        self.p_dist.setTitle(None)
        self.p_speed.setVisible(self.show_opts["speed"])
        if self.overlay_ids:
            self._draw_overlay([self.runs[i] for i in self.overlay_ids if i in self.runs])
        elif self.selected in self.runs:
            self._draw_run(self.runs[self.selected])
        else:
            self.plot_title.setText("Select a run on the left" if self.runs else "No run yet: set up the rig, then New run")
            self.p_res.setVisible(False)
            self.p_speed.setVisible(False)
        self.legend.setVisible(bool(self.legend.items))
        self.legend_speed.setVisible(bool(self.legend_speed.items))

    def _draw_run(self, r):
        t, y = r.frames()
        tf, yf = r.fit_frames()
        f = r.fit
        self.plot_title.setText(f"Run #{r.id}: speed step {r.speed:.0f} mm/s  ·  {r.ended or 'not finished'}"
                                + (f"  ·  {r.path.name}" if r.path else ""))
        self.p_dist.setLabel("bottom", "time since the speed step t [s]")
        self.p_dist.setLabel("left", "distance y [mm]")
        col = QtGui.QColor(r.colour)
        tail = t > (r.t_stop if r.t_stop is not None else np.inf)
        if self.show_opts["points"]:
            brush = pg.mkBrush(col.red(), col.green(), col.blue(), 170)
            self.p_dist.addItem(pg.ScatterPlotItem(t[~tail], y[~tail], size=5, pen=None, brush=brush,
                                                   name="measured distance (fitted)"))
            if tail.any():
                self.p_dist.addItem(pg.ScatterPlotItem(t[tail], y[tail], size=4, pen=None,
                                                       brush=pg.mkBrush(156, 163, 175, 150), name="after the stop command"))
        self.p_dist.addItem(pg.InfiniteLine(pos=0, angle=90, pen=pg.mkPen("#111827", width=1, style=Qt.DotLine),
                                            label="step", labelOpts={"position": 0.95, "color": "#111827"}))
        if r.t_stop is not None:
            self.p_dist.addItem(pg.InfiniteLine(pos=r.t_stop, angle=90, pen=pg.mkPen("#9ca3af", width=1, style=Qt.DotLine),
                                                label="stop", labelOpts={"position": 0.05, "color": "#6b7280"}))
        y0 = r.y0()
        if self.show_opts["linmot"]:
            lt, lp = r.linmot(until_stop=False)
            self.p_dist.plot(lt, y0 - lp, pen=pg.mkPen("#6b7280", width=1.5, style=Qt.DashLine),
                             name="y₀ − LinMot position (pulses)")
        if f and self.show_opts["fit"]:
            tt = np.linspace(min(t.min(), -0.2), tf.max(), 800)
            self.p_dist.plot(tt, sf.model(tt, f["K"], f["tau"], f["y0"], r.speed),
                             pen=pg.mkPen("#111827", width=2.2), name="fitted model")
            self.p_dist.addItem(pg.InfiniteLine(pos=f["tau"], angle=90, pen=pg.mkPen(ACCENT, width=1, style=Qt.DashLine),
                                                label="τ", labelOpts={"position": 0.08, "color": ACCENT}))
            self.p_dist.addItem(pg.InfiniteLine(pos=f["y0"], angle=0, pen=pg.mkPen("#d1d5db", width=1)))
        if self.show_opts["speed"]:
            self._draw_speed(r, t, y, col, single=True)
        show_res = bool(f) and self.show_opts["residuals"]
        self.p_res.setVisible(show_res)
        if show_res:
            res = yf - sf.model(tf, f["K"], f["tau"], f["y0"], r.speed)
            self.p_res.addItem(pg.ScatterPlotItem(tf, res, size=4, pen=None, brush=pg.mkBrush(col.red(), col.green(),
                                                                                              col.blue(), 160)))
            for v, style in [(0, Qt.SolidLine), (f["rms"], Qt.DashLine), (-f["rms"], Qt.DashLine)]:
                self.p_res.addItem(pg.InfiniteLine(pos=v, angle=0, pen=pg.mkPen("#9ca3af", width=1, style=style)))
        self.p_dist.enableAutoRange()

    def _draw_speed(self, r, t, y, col, single):
        if len(t) < 15:
            return
        v = -sf.speed_of(t, y, window=21)
        name = "speed, calculated from the distance (smoothed)" if single else f"#{r.id} {r.speed:.0f} mm/s"
        self.p_speed.plot(t, v, pen=pg.mkPen(col, width=1.6), name=name)
        if single:
            if len(r.rec):
                self.p_speed.plot(r.rec[:, 0], r.rec[:, 4], stepMode=None,
                                  pen=pg.mkPen("#111827", width=1.2, style=Qt.DashLine), name="test speed u (recorded)")
            else:
                ts = np.array([t.min(), 0, 0, r.t_stop or t.max(), r.t_stop or t.max(), t.max()])
                us = np.array([0, 0, r.speed, r.speed, 0, 0])
                self.p_speed.plot(ts, us, pen=pg.mkPen("#111827", width=1.2, style=Qt.DashLine), name="commanded u")
            lt, lp = r.linmot(until_stop=False)
            if len(lt) > 15:
                order = np.argsort(lt)
                lt, lp = lt[order], lp[order]
                grid = np.arange(lt[0], lt[-1], 0.002)
                lv = np.gradient(np.interp(grid, lt, lp), grid)
                k = 9
                lv = np.convolve(lv, np.ones(k) / k, mode="same")
                self.p_speed.plot(grid, lv, pen=pg.mkPen("#9ca3af", width=1.2), name="LinMot (pulse rate)")
            f = r.fit
            if f and self.show_opts["fit"]:
                tt = np.linspace(t.min(), r.t_stop or t.max(), 600)
                s = np.clip(tt - f["tau"], 0, None)
                mv = f["K"] * r.speed * (s > 0)
                self.p_speed.plot(tt, mv, pen=pg.mkPen("#111827", width=2.0), name="fitted model")

    def _draw_overlay(self, runs):
        self.plot_title.setText("Comparison: " + ", ".join(f"#{r.id} ({r.speed:.0f} mm/s)" for r in runs))
        self.p_dist.setLabel("left", "y − y₀ [mm]")
        self.p_dist.setLabel("bottom", "time since the speed step t [s]")
        for r in runs:
            t, y = r.frames()
            col = QtGui.QColor(r.colour)
            y0 = r.y0()
            if self.show_opts["points"]:
                self.p_dist.addItem(pg.ScatterPlotItem(t, y - y0, size=4, pen=None,
                                                       brush=pg.mkBrush(col.red(), col.green(), col.blue(), 140),
                                                       name=f"#{r.id}  {r.speed:.0f} mm/s"))
            f = r.fit
            if f and self.show_opts["fit"]:
                tt = np.linspace(t.min(), r.t_stop or t.max(), 600)
                self.p_dist.plot(tt, sf.model(tt, f["K"], f["tau"], 0.0, r.speed), pen=pg.mkPen(col, width=2.2),
                                 name=f"#{r.id} fit: K {f['K']:.3f}, τ {1000 * f['tau']:.0f} ms")
            if self.show_opts["speed"]:
                self._draw_speed(r, t, y, col, single=False)
        self.p_res.setVisible(False)
        self.p_dist.addItem(pg.InfiniteLine(pos=0, angle=90, pen=pg.mkPen("#111827", width=1, style=Qt.DotLine)))
        self.p_dist.enableAutoRange()

    def _mouse_moved(self, evt):
        pos = evt[0]
        vb = self.p_dist.getPlotItem().vb
        if self.p_dist.sceneBoundingRect().contains(pos):
            p = vb.mapSceneToView(pos)
            self.cross_v.setPos(p.x())
            self.cross_h.setPos(p.y())
            self.cross_txt.setText(f"t = {p.x():.3f} s\ny = {p.y():.1f} mm")
            self.cross_txt.setPos(p.x(), p.y())

    # ---------------------------------------------------------------- local tool API (api_server.py)
    def _do_gui_call(self, call):
        call()

    def _on_gui(self, fn, timeout_s=20):
        """Runs fn on the GUI thread (from an API thread) and returns its result."""
        done, box = threading.Event(), {}

        def call():
            try:
                box["r"] = fn()
            except Exception as e:      # noqa: BLE001 - handed back to the API caller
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
        a("status", "App and control node state: connection, live status, current step, runs, run in progress.", {},
          lambda: g(self._api_status))
        a("ports", "Serial ports, plus 'Simulator'.", {}, lambda: g(self._refresh_ports))
        a("connect", "Connect to the control node or the simulator (waits up to 5 s).", {"port": "str: COM7 or 'Simulator'"},
          self._api_connect)
        a("disconnect", "Close the port (sends stop first).", {}, lambda: g(self._api_disconnect))
        a("stop", "STOP: command 0, the LinMot stops at once (also aborts a run).", {}, lambda: g(self._stop_clicked))
        a("target_check", "Live distance and whether it suits the step test; homed=true ticks 'Drive homed and target "
                          "placed' (only after a person has pressed Home and placed the target).",
          {"homed": "bool, optional"}, lambda homed=None: g(lambda: self._api_target(homed)))
        a("new_run", "Open the parameters of a new run; returns the stroke check.",
          {"speed": "mm/s, 10-200", "travel_limit": "mm, optional", "stroke": "mm, optional", "hold_s": "optional",
           "baseline_s": "optional", "rel_tol": "optional, 0.05 = 5 %", "return_speed": "optional mm/s",
           "extend_s": "optional s, measuring time after settling"},
          lambda **kw: g(lambda: self._api_new_run(**kw)))
        a("start_run", "Start the run with the current parameters (the rig moves!).", {}, lambda: g(self._api_start))
        a("run_state", "Progress of the run in progress, or the result of the last one.", {}, lambda: g(self._api_run_state))
        a("runs", "All runs with their fitted constants.", {}, lambda: g(self._table_rows))
        a("run_data", "Distance frames of a run (t from the step, y), subsampled to n points, and its fit.",
          {"id": "int", "n": "int, default 300"}, lambda id, n=300: g(lambda: self._api_run_data(id, n)))
        a("fit", "Fit K e^(-tau s)/s to a run (default: the selected one). Starting point: tau in s; missing values "
                 "from Auto.",
          {"id": "int, optional", "K": "optional", "tau": "s, optional", "y0": "mm, optional"},
          lambda **kw: g(lambda: self._api_fit(**kw)))
        a("select", "Show one run in detail (clears the overlay).", {"id": "int"}, lambda id: g(lambda: self._api_select(id)))
        a("overlay", "Overlay these runs (tick them in the list); [] for the detail view.", {"ids": "list of int"},
          lambda ids: g(lambda: self._api_overlay(ids)))
        a("show", "Show or hide plot items.", {"points": "bool", "fit": "bool", "residuals": "bool", "linmot": "bool",
                                               "speed": "bool"},
          lambda **kw: g(lambda: self._api_show(**kw)))
        a("save", "Save a run again (default: the selected one); returns the file.", {"id": "int, optional"},
          lambda id=None: g(lambda: self._save(self.runs[id if id is not None else self.selected])))
        a("load", "Load a run file; returns its id.", {"path": "str"}, lambda path: g(lambda: self.load(path)))
        a("export_table", "Comparison table as CSV.", {"path": "str"}, lambda path: g(lambda: self.export_table(path)))
        a("export_plot", "The plots as PNG.", {"path": "str"}, lambda path: g(lambda: self.export_plot(path)))
        a("screenshot", "PNG of the window or a part: window, plots, steps, setup_card, params_card, fit_card, "
                        "results_card, runs.", {"path": "str", "part": "str, default window"},
          lambda path, part="window": g(lambda: self._api_screenshot(path, part)))
        a("log", "Messages since index `since`.", {"since": "int, default 0"},
          lambda since=0: g(lambda: self.log[since:]))
        a("quit", "Close the app (sends stop first).", {},
          lambda: g(lambda: (QtCore.QTimer.singleShot(200, self.close), True)[1]))

    def _api_status(self):
        return {"connected": self.connected_port, "live": self.live_status, "step": self.current_step,
                "homed_ticked": self.cb_homed.isChecked(), "running": self.running, "selected": self.selected,
                "overlay": self.overlay_ids, "runs": len(self.runs), "api_port": self.api_port,
                "params": self._params(), "stroke_check": self._stroke_check()}

    def _api_connect(self, port):
        if port.lower().startswith("sim"):
            port = SIMULATOR
        self._on_gui(lambda: (self.port_combo.setCurrentText(port) if self.port_combo.findText(port) >= 0 else
                              (self.port_combo.addItem(port), self.port_combo.setCurrentText(port)),
                              None if self.connected_port else self._connect_clicked()))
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

    def _api_target(self, homed):
        if homed is not None:
            self.cb_homed.setChecked(bool(homed))
        d = self.live_status.get("distance_mm")
        lo, hi = SETUP_MM
        return {"distance_mm": d, "wanted_mm": [lo, hi], "ok": bool(d) and lo - SETUP_TOLERANCE_MM <= d <= hi + SETUP_TOLERANCE_MM,
                "hint": self.setup_hint.text(), "homed_ticked": self.cb_homed.isChecked()}

    def _api_new_run(self, speed, travel_limit=None, stroke=None, hold_s=None, baseline_s=None, rel_tol=None,
                     return_speed=None, extend_s=None):
        if extend_s is not None:
            self.sp_extend.setValue(float(extend_s))
        if stroke is not None:
            self.sp_stroke.setValue(int(stroke))
        self.sp_speed.setValue(int(speed))
        if travel_limit is not None:
            self.sp_travel.setValue(int(travel_limit))
        if hold_s is not None:
            self.sp_hold.setValue(float(hold_s))
        if baseline_s is not None:
            self.sp_base.setValue(float(baseline_s))
        if rel_tol is not None:
            self.sp_tol.setValue(100 * float(rel_tol))
        if return_speed is not None:
            self.sp_return.setValue(int(return_speed))
        self._new_run_clicked()
        c, reasons = self._update_check()
        return {"params": self._params(), "stroke_check": c, "can_run": not reasons, "reasons": reasons,
                "message": self.check_label.text()}

    def _api_start(self):
        c, reasons = self._update_check()
        if reasons:
            raise RuntimeError("cannot run: " + "; ".join(reasons))
        self._run_clicked()
        return {"started": True, "params": self._params()}

    def _api_run_state(self):
        last = self.runs[max(self.runs)] if self.runs else None
        return {"running": self.running, "phase": self.run_phase.text(), "info": self.run_info.text(),
                "banner": self.run_banner.text() if self.run_banner.isVisible() else "",
                "last_run": None if last is None else {"id": last.id, "ended": last.ended, "speed": last.speed,
                                                       "settled_at_s": last.settled_at, "t_stop_s": last.t_stop,
                                                       "frames": int(len(last.frames()[0])),
                                                       "recorded": int(len(last.rec)),
                                                       "poll_ms": last.poll_ms, "warnings": last.warnings,
                                                       "file": str(last.path) if last.path else None}}

    def _api_run_data(self, rid, n):
        r = self.runs[int(rid)]
        t, y = r.frames()
        idx = np.linspace(0, len(t) - 1, min(int(n), len(t))).astype(int) if len(t) else []
        return {"id": r.id, "speed": r.speed, "t": [round(float(t[i]), 4) for i in idx],
                "y": [float(y[i]) for i in idx], "fit": r.fit, "fit_linmot": r.fit_p, "corrected": r.corrected()}

    def _api_fit(self, id=None, K=None, tau=None, y0=None):
        rid = self.selected if id is None else int(id)
        if rid not in self.runs:
            raise ValueError(f"no run {rid}")
        if rid != self.selected:
            self._api_select(rid)
        g0 = self.runs[rid].guess()
        p0 = {"K": K if K is not None else g0["K"], "tau": tau if tau is not None else g0["tau"],
              "y0": y0 if y0 is not None else g0["y0"]}
        self._set_starting_point(p0)
        fit = self.fit_run(rid, p0)
        return {"fit": fit, "fit_linmot": self.runs[rid].fit_p, "corrected": self.runs[rid].corrected()}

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
        widgets = {"window": self, "plots": self.plots, "steps": self.cards[0].parentWidget(),
                   "setup_card": self.cards[0], "params_card": self.cards[2], "fit_card": self.cards[4],
                   "results_card": self.cards[5], "runs": self.run_list.parentWidget()}
        if part not in widgets:
            raise ValueError(f"part: one of {', '.join(widgets)}")
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        widgets[part].grab().save(str(path))
        return str(path)

    # ---------------------------------------------------------------- close
    def closeEvent(self, e):
        self.link.shutdown()
        self.api.stop()
        super().closeEvent(e)


def _ms(v):
    return None if v is None else round(1000 * v, 2)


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
    check = Path(tempfile.gettempdir()) / "ele340_step_check.svg"
    check.write_text('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 16 16"><path d="M3.5 8.5l3 3 6-7" '
                     'fill="none" stroke="white" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"/></svg>')
    arrows = {}
    for name, d in [("up", "M3 10l5-5 5 5"), ("down", "M3 6l5 5 5-5")]:
        p = Path(tempfile.gettempdir()) / f"ele340_step_{name}.svg"
        p.write_text(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 16 16"><path d="{d}" fill="none" '
                     f'stroke="#4b5563" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/></svg>')
        arrows[name] = p.as_posix()
    app.setStyleSheet(STYLE.replace("CHECK_SVG", check.as_posix()).replace("UP_SVG", arrows["up"])
                      .replace("DOWN_SVG", arrows["down"]))
    w = MainWindow(args.api_port, args.sim)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
