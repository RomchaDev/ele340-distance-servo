"""The servo's PC app: Operate (run the servo, switch the demonstration controllers, Measure against the targets)
and Calibrate (the sensor sweep and the curve).

    python pid_app.py [--sim] [--api-port 8773] [--data DIR] [--size 1280x720]

The P4 and P6 targets come from the model in the newest data/model/<date>/variants.json (control_model.py). Operate
sessions are logged to data/operate/<date>/. --sim connects to the simulator at start. The app serves its functions as
tools on http://127.0.0.1:8773 (api_server.py, api_call.py).
"""

import argparse
import collections
import queue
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
from calibrate_screen import CalibrateScreen
from compare_screen import TARGET_ROWS, CompareScreen, SetupForm
from errors_window import BADGE_STYLE, ErrorsDialog, ErrorState
import pid_metrics as pm
from api_server import ToolServer
from servo_link import (ERR_NO_DISTANCE, ERR_NO_ZERO, ERR_SENSOR_LINK, ERR_SETUP, ERRORS, SEV_BLOCK, SEV_HOLD,
                         error_names)
from servo_link import (COMMAND_OPEN_LOOP, COMMAND_RUN, COMMAND_STOP, CTRL_SLOTS, MAX_SPEED_MM_S, STATE_ESTOP,
                        STATE_NAMES, STATE_OPEN_LOOP, STATE_STOPPED, RecStream, setup_name, setup_tip)
from servo_sim import SimServo
from step_app import (ACCENT, DANGER, DIST_VALID, INK, MUTED, OK, SIMULATOR, STYLE, LinkThread, RunAborted, banner,
                      muted)

API_PORT = 8773
HERE = Path(__file__).resolve().parent
MODEL_DIR = HERE / "data" / "model"
STROKE_DEFAULT = 210
TRAVEL_MARGIN_MM = 3.0      # setpoints must leave this much travel to the soft limits
TF_FIXED = 0.05             # measurement low-pass [s] when the firmware's is not known
OP_DIR = HERE / "data" / "operate"     # Operate session logs
NODE_USB_VID = 0x0403                   # FTDI: the USB-serial adapter of the control node's PC link


def model_id(g):
    """control_model's number for a setup: 1 Kalman + Smith, 8 Kalman, 5 low-pass + Smith, 2 low-pass."""
    return {(True, True): 1, (True, False): 8, (False, True): 5, (False, False): 2}[
        (bool(g.get("kalman")), bool(g.get("smith")))]


# ====================================================================================== model and margins
class Model:
    """Plant from the newest data/model/<date>/variants.json (control_model.py)."""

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
        """Delays for the margins (P6): the plant's dead time; with the Smith part only the residual delay."""
        return self.tau_res if g.get("smith") else (self.tau_design, self.tau_worst)

    def lags(self, g):
        """P4: steady lag behind a target at a constant 30 and 100 mm/s, simulated at 500 mm with the sensor's
        noise and output steps: mean real error over the last 1 s of a 3 s move, 3 seeds."""
        key = (g["Kp"], g["Ti"], g["Td"], model_id(g), g.get("sigma_a"), g.get("Tf", TF_FIXED))
        if key not in self._lags:
            v = {"Kp": g["Kp"], "Ti": g["Ti"], "Td": g["Td"], "Tf": g.get("Tf", TF_FIXED),
                 "controller": model_id(g), "sigma_a": g.get("sigma_a")}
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
        v = {"Kp": g["Kp"], "Ti": g["Ti"], "Td": g["Td"], "Tf": g.get("Tf", TF_FIXED), "controller": model_id(g)}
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
                "K": self.K, "tau_design_s": td_, "tau_worst_s": tw_, "controller": g.get("id")}


# ====================================================================================== runs
# ====================================================================================== serial thread
class PidLink(LinkThread):
    """step_app's link thread (connect, status, stroke, stop) plus the closed-loop tests. The recorder is streamed
    while the test runs (RecStream), so a test can last as long as wanted."""

    SIM_KW = {"target_distance_mm": 780}
    cal_event = Signal(str, object)         # calibration.CalibrationRun events, and "written"

    def __init__(self):
        super().__init__()
        self.end_test = threading.Event()   # "Stop test" / Operate "Stop": end normally and save
        self.op_cmds = queue.Queue()        # Operate: setpoint changes while running
        self.cal_run = None

    def _poll_status(self):
        t = time.perf_counter()
        st = self.link.read_status()
        d = self._status_dict(st, 1000 * (time.perf_counter() - t))
        d["errors_latched"] = self.link.read_errors_latched()
        self.status.emit(d)

    def request_stop(self):
        if self.cal_run is not None:
            self.cal_run.cancel.set()
        super().request_stop()

    def emit_cal(self, kind, **d):
        if kind == "status":
            self.status.emit(self._status_dict(d["status"], 0.0))
        else:
            self.cal_event.emit(kind, d)

    def _calibrate(self, run):
        """The sweep in this thread, so nothing else talks to the node meanwhile."""
        self.busy, self.cal_run, run.link = True, run, self.link
        try:
            run._main()
        finally:
            self.busy, self.cal_run = False, None

    def _write_curve(self, curve):
        try:
            back = self.link.write_curve(curve)
            ok = back is not None and back.count == curve.count and                 np.allclose(back.coef, curve.coef, rtol=1e-6, atol=1e-9)
            self.cal_event.emit("written", {"ok": ok, "error": "" if ok else "the read back differs"})
        except Exception as e:      # noqa: BLE001 - shown
            self.cal_event.emit("written", {"ok": False, "error": f"{type(e).__name__}: {e}"})

    def _handle(self, cmd):
        if cmd[0] == "operate":
            self._run_operate(cmd[1])
        elif cmd[0] == "home":
            self._return_home()
        elif cmd[0] in ("read_setups", "select", "write_setup", "delete_setup"):
            self._setups(*cmd)
        elif cmd[0] == "calibrate":
            self._calibrate(cmd[1])
        elif cmd[0] == "write_curve":
            self._write_curve(cmd[1])
        elif cmd[0] == "clear_errors":
            if self.link is not None:
                self.link.clear_errors()
        else:
            super()._handle(cmd)

    def _setups(self, kind, arg=None):
        """The controller list in the firmware: select (also while running), write or delete one (only while
        stopped), then read the list back (op:setups)."""
        link = self.link
        if link is None:
            return
        try:
            if kind == "select":
                link.set_controller(arg)
            elif kind in ("write_setup", "delete_setup"):
                if link.read_status().state != STATE_STOPPED:
                    raise RuntimeError("the servo must be stopped")
                if kind == "write_setup":
                    cid, setup, select = arg
                    link.write_setup(cid, dict(setup, used=True))
                    if select:
                        link.set_controller(cid)
                    self.message.emit("info", f"Controller {cid} saved in the control node")
                else:
                    if link.read_controller() == arg:       # the selected one cannot be deleted: select another
                        others = [x["id"] for x in link.read_setups() if x["used"] and x["id"] != arg]
                        if not others:
                            raise RuntimeError("the last controller cannot be deleted")
                        link.set_controller(others[0])
                    link.delete_setup(arg)
                    self.message.emit("info", f"Controller {arg} deleted")
            self.emit_setups(link)
        except Exception as e:      # noqa: BLE001 - shown
            self.message.emit("error", f"Controller: {type(e).__name__}: {e}")

    def emit_setups(self, link):
        self.message.emit("op:setups", json.dumps({"controller": link.read_controller(),
                                                    "setups": link.read_setups()}))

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
                            st.state if st else "", st.errors if st else ""])
                out.append([r[0] / 1000, sp, r[1], r[3], r[4]])
            res["rows"] += len(out)
            if out:
                self.samples.emit(out)

        try:
            st = link.read_status()
            if st.state == STATE_ESTOP:
                raise RunAborted("emergency stop (SW1) active: release it first")
            try:
                self.emit_setups(link)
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
                why = error_names(st.errors, (SEV_BLOCK,))
                raise RunAborted("running refused by the control node: " + (", ".join(why) if why else
                                 "stroke not written, no calibration curve, sensor node disconnected or e-stop"))
            link.rec_start()
            t_rec, recording = time.perf_counter(), True
            Path(p["csv"]).parent.mkdir(parents=True, exist_ok=True)
            f = open(p["csv"], "w", newline="", encoding="utf-8")
            w = csv.writer(f)
            w.writerow(["t_s", "setpoint_mm", "distance_mm", "deviation_mm", "linmot_mm", "speed_cmd_mm_s", "state",
                        "errors"])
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
                    if kind == "select":
                        link.set_controller(val)
                        self.emit_setups(link)
                    elif kind == "setpoint":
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
                        why = error_names(st.errors, (SEV_BLOCK,))
                        raise RunAborted("stopped by the control node: " + ", ".join(why) if why else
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


class SetupDialog(QtWidgets.QDialog):
    """One controller of the list: its parts and gains. OK returns them (setup()); the caller writes them."""

    def __init__(self, win, setup, title):
        super().__init__(win)
        self.setWindowTitle(title)
        self.setStyleSheet(DIALOG_STYLE)
        self.setMinimumWidth(360)
        v = QtWidgets.QVBoxLayout(self)
        v.setSpacing(10)
        self.form = SetupForm(dspin, setup)
        v.addWidget(self.form)
        self.note = muted("")
        self.note.setWordWrap(True)
        v.addWidget(self.note)
        row = QtWidgets.QHBoxLayout()
        row.addStretch(1)
        cancel = QtWidgets.QPushButton("Cancel")
        cancel.clicked.connect(self.reject)
        self.ok = QtWidgets.QPushButton("OK")
        self.ok.setObjectName("primary")
        self.ok.clicked.connect(self.accept)
        row.addWidget(cancel)
        row.addWidget(self.ok)
        v.addLayout(row)
        self.form.kalman.toggled.connect(lambda *_: self.adjustSize())
        if win.op_running or not win.connected_port:
            self.ok.setEnabled(False)
            self.note.setText("Stop the servo to change the list." if win.connected_port else
                              "The control node is not connected.")

    def setup(self):
        return self.form.setup()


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
        self.live_status = {}
        self.dist_hist = collections.deque()    # (time, distance, LinMot) of the last seconds, for the mean
        self.reach_blocked = None
        self.connected_port = None
        self.stroke_written = None
        self.log = []
        self.screen = "operate"
        self.op_running = False
        self.op_buf = collections.deque(maxlen=4000)
        self.op_warn_text = None
        self.errors = ErrorState()              # the firmware's error bits and the PC's own, for the errors window
        self.errors_dlg = None
        self.user_disconnect = False
        self.op_last = None
        self.op_session_file = None
        self.op_results, self.op_results_when = None, None
        self.fw_setups = []                     # the controller list in the firmware, read on connect
        self.fw_gains = None                    # the selected one (with "id")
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
        pg.setConfigOptions(antialias=True, background="w", foreground="#374151")
        root = QtWidgets.QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        outer = QtWidgets.QVBoxLayout(root)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        outer.addWidget(self._build_topbar())
        self.pages = QtWidgets.QStackedWidget()
        self.pages.addWidget(self._build_operate())
        self.compare = CompareScreen(self, card, dspin, OP_DIR.parent / "compare" / "measurements.json")
        self.pages.addWidget(self.compare)
        self.cal = CalibrateScreen(self, card, dspin)
        self.pages.addWidget(self.cal)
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
                               ("compare", "Compare", "Measure the controllers and compare them: settings, targets, "
                                                      "step responses"),
                               ("calibrate", "Calibrate", "Sensor calibration: sweep, curve, store it in the node")]:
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
            if key == "state":
                b.setCursor(Qt.PointingHandCursor)
                b.setToolTip("Errors and warnings: click for the list")
                b.installEventFilter(self)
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
        sel = QtWidgets.QHBoxLayout()
        sel.setSpacing(4)
        self.op_combo = QtWidgets.QComboBox()
        self.op_combo.setToolTip("The controller list in the control node; a choice is sent at once, also while "
                                 "running")
        self.op_combo.activated.connect(lambda i: self._op_select(self.op_combo.itemData(i)))
        sel.addWidget(self.op_combo, 1)
        list_buttons = {}
        for name, tip, fn in (("Edit", "Change the selected controller (only while stopped)", self._op_edit),
                              ("Add", "Add a controller to the list (only while stopped)", self._op_add),
                              ("Delete", "Remove the selected controller from the list (only while stopped)",
                               self._op_delete)):
            b = QtWidgets.QPushButton(name)
            b.setToolTip(tip)
            b.clicked.connect(lambda _=False, fn=fn: fn())
            list_buttons[name] = b
        sel.addWidget(list_buttons["Edit"])
        cl.addLayout(sel)
        self.op_btn = QtWidgets.QPushButton("▶  Start")
        self.op_btn.setObjectName("primary")
        self.op_btn.setMinimumHeight(40)
        self.op_btn.clicked.connect(self._op_start_stop)
        cl.addWidget(self.op_btn)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(list_buttons["Add"])
        row.addWidget(list_buttons["Delete"])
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
        lines = TARGET_ROWS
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
        if self.op_running or (hasattr(self, "cal") and self.cal.running):
            self._message("warn", "Stop first, then switch the screen.")
            key = self.screen
        self.screen = key
        self.pages.setCurrentIndex({"operate": 0, "compare": 1, "calibrate": 2}[key])
        for k, b in self.mode_btns.items():
            b.setChecked(k == key)

    def _op_event(self, text, level="info"):
        self._message(level if level in ("warn", "error") else "info", text)

    def _op_reasons(self):
        r = []
        err = self.live_status.get("errors") or 0
        if not self.connected_port:
            r.append("the control node is not connected")
        elif self.stroke_written is None and err & ERR_NO_ZERO:
            r.append("tick 'Drive homed, target fixed' (writes the stroke)")
        if self.live_status.get("state") == STATE_ESTOP:
            r.append("e-stop active: release SW1")
        if self.connected_port and err & ERR_SENSOR_LINK:
            r.append("the sensor node is disconnected")
        if self.cal.running:
            r.append("a calibration is running")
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
        self.op_btn.setText("■  Stop")
        self._restyle(self.op_btn, "danger")
        self.op_session_file = str(path)
        self.link.request("operate", {"setpoint": float(self.op_sp.value()), "csv": str(path)})
        return True

    def _op_setpoint_changed(self, v):
        if self.op_running:
            self.link.op_cmds.put(("setpoint", float(v)))

    def _op_select(self, controller):
        if controller is None:
            return
        if self.measure is not None:
            self._message("warn", "Controller: not while measuring")
            self._fill_combo()
            self.compare.refresh_list()
            return
        if not self.connected_port:
            self._fill_combo()
            return
        if self.op_running:
            self.link.op_cmds.put(("select", controller))
        else:
            self.link.request("select", controller)
        s = next((x for x in self.fw_setups if x["id"] == controller), None)
        self._op_event(f"Controller {setup_name(s) if s else controller}", "info")

    def _fill_combo(self):
        """The list as read from the firmware, the selected one shown."""
        self.op_combo.blockSignals(True)
        self.op_combo.clear()
        for x in self.fw_setups:
            if x["used"]:
                self.op_combo.addItem(setup_name(x), x["id"])
                self.op_combo.setItemData(self.op_combo.count() - 1, setup_tip(x), Qt.ToolTipRole)
        sel = self.fw_gains.get("id") if self.fw_gains else None
        self.op_combo.setCurrentIndex(max(0, self.op_combo.findData(sel)))
        self.op_combo.blockSignals(False)

    def _op_list_ready(self, action):
        if not self.connected_port or not self.fw_setups:
            self._message("warn", f"{action}: the control node is not connected")
            return False
        if self.op_running:
            self._message("warn", f"{action}: stop the servo first")
            return False
        return True

    def _op_edit(self):
        if not self._op_list_ready("Edit") or not self.fw_gains:
            return False
        cid = self.fw_gains["id"]
        d = SetupDialog(self, self.fw_gains, f"Edit controller {cid}")
        if d.exec() != QtWidgets.QDialog.Accepted:
            return False
        new = d.setup()
        if any(abs(float(new[k]) - float(self.fw_gains.get(k, -1))) > 1e-6 for k in new):
            self.link.request("write_setup", (cid, new, False))
        return True

    def _op_add(self):
        if not self._op_list_ready("Add"):
            return False
        free = [x["id"] for x in self.fw_setups if not x["used"]]
        if not free:
            self._message("warn", f"Add: the list is full ({CTRL_SLOTS} controllers); delete one first")
            return False
        d = SetupDialog(self, self.fw_gains or {"kalman": True, "smith": True, "Kp": 4.0}, f"Add controller {free[0]}")
        if d.exec() != QtWidgets.QDialog.Accepted:
            return False
        self.link.request("write_setup", (free[0], d.setup(), True))
        return True

    def _op_delete(self, confirm=True):
        if not self._op_list_ready("Delete") or not self.fw_gains:
            return False
        if sum(x["used"] for x in self.fw_setups) <= 1:
            self._message("warn", "Delete: the last controller stays")
            return False
        if confirm and QtWidgets.QMessageBox.question(
                self, "Delete controller", f"Delete controller {setup_name(self.fw_gains)}?") != \
                QtWidgets.QMessageBox.Yes:
            return False
        self.link.request("delete_setup", self.fw_gains["id"])
        return True

    def _op_home(self):
        if self.op_running or not self.connected_port or self.link.busy:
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
        self._op_warn()

    # Measure: the target fixed, the servo holds 500 mm (P5), then steps to 450 mm and back (P1-P3); P4 and P6
    # from the model with the gains in the firmware.
    def _measure_clicked(self):
        reasons = self._op_reasons() + (["stop the servo first"] if self.op_running else [])
        if reasons:
            self._op_banner_set("Cannot measure: " + "; ".join(reasons), "error")
            self._message("warn", "Cannot measure: " + "; ".join(reasons))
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
        self.measure = {"t0": time.monotonic(), "next": 1, "error": None,
                        "setup": dict(self.fw_gains) if self.fw_gains else None}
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
            if ms["setup"]:
                self.compare.add_measurement(ms["setup"], r, list(self.op_buf), self.connected_port)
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
        """The most severe active error of the control node as a banner (logged on change). The setup states (no
        curve, no zero) are listed only in the errors window and when Start is refused."""
        st = self.live_status
        if not self.connected_port or not st:
            return
        err = (st.get("errors") or 0) & ~ERR_SETUP
        text, kind = "", "ok"
        for sev, k in ((SEV_BLOCK, "error"), (SEV_HOLD, "warn")):
            bit = next((b for b, e in ERRORS.items() if err & b and e[1] == sev), None)
            if bit is not None:
                name, _, what = ERRORS[bit]
                text, kind = f"{name}. {what}", k
                break
        if text != self.op_warn_text:
            self.op_warn_text = text
            if text:
                self._op_event(text, "error" if kind == "error" else "warn")
            self._op_banner_set(text, kind)

    # ---------------------------------------------------------------- helpers
    def _message(self, level, text):
        if level.startswith("op:"):             # Operate events from the link thread
            kind = level[3:]
            if kind == "setups":
                d = json.loads(text)
                self.fw_setups = d["setups"]
                c = d["controller"]
                self.fw_gains = next((dict(x) for x in self.fw_setups if x["id"] == c), None)
                self._fill_combo()
                self.compare.refresh_list()
                self.op_combo.setToolTip(setup_tip(self.fw_gains) if self.fw_gains else "")
                self.fw_margins = self.model.margins(self.fw_gains) if self.fw_gains else None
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
        self.link.request("read_setups")
        self.stroke_written = None
        self.cb_homed.setChecked(False)
        self.dist_hist.clear()
        self._message("info", f"Connected to {port}.")
        self._on_status(st)

    def _on_disconnected(self, port):
        if not self.user_disconnect:
            self.errors.pc_event("pc:link")
        self.user_disconnect = False
        self.errors.update(0, 0)
        self._errors_changed()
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

    def eventFilter(self, obj, ev):
        if obj is self.badges["state"][0] and ev.type() == QtCore.QEvent.MouseButtonPress:
            self._errors_show()
            return True
        return super().eventFilter(obj, ev)

    def _errors_show(self):
        if self.errors_dlg is None:
            self.errors_dlg = ErrorsDialog(self, DIALOG_STYLE)
        self.errors_dlg.refresh()
        self.errors_dlg.show()
        self.errors_dlg.raise_()

    def _errors_clear(self):
        self.errors.clear()
        if self.connected_port:
            self.link.request("clear_errors")
        self._errors_changed()

    def _errors_changed(self):
        self.badges["state"][0].setStyleSheet(BADGE_STYLE[self.errors.worst()])
        if self.errors_dlg is not None and self.errors_dlg.isVisible():
            self.errors_dlg.refresh()

    def _on_status(self, st):
        self.live_status = st
        self.errors.update(st.get("errors"), st.get("errors_latched"))
        self._errors_changed()
        state = st.get("state")
        colour = {STATE_STOPPED: MUTED, COMMAND_RUN: OK, STATE_ESTOP: DANGER}.get(state, ACCENT)
        self._badge("state", st.get("state_name", "–"), colour)
        d = st.get("distance_mm")
        valid = d and not ((st.get("errors") or 0) & ERR_NO_DISTANCE)   # the register is stale
        self._badge("distance", f"{d} mm" if valid else "–")
        self._badge("linmot", f"{st.get('linmot_mm', 0):.1f} mm")
        self._add_distance(d, st.get("linmot_mm"))
        self._update_reach()
        self._op_warn()
        c = st.get("controller")
        if c is not None and self.fw_gains is not None and c != self.fw_gains.get("id"):
            self.fw_gains = next((dict(x) for x in self.fw_setups if x["id"] == c), self.fw_gains)
            self._fill_combo()                  # changed on the control node (USER button)
            self.compare.refresh_list()
            self.fw_margins = self.model.margins(self.fw_gains)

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

    def _homed_toggled(self, on):
        self.stroke_written = None
        if on and self.connected_port:
            self.link.request("stroke", int(self.sp_stroke.value()))

    def _on_stroke_done(self, ok, mm, err):
        self.stroke_written = mm if ok else None
        self._message("info" if ok else "error", f"Stroke {mm} mm written: the LinMot's position is the zero now."
                      if ok else f"Stroke not written: {err}")

    def _stop_clicked(self):
        self.link.request_stop()
        self._message("warn", "STOP pressed.")

    # ---------------------------------------------------------------- controller
    def _on_progress(self, pr):
        """Return to start: the live values while the link thread is busy."""
        if pr.get("distance_mm") is not None:
            if pr.get("state") in (COMMAND_RUN, STATE_OPEN_LOOP, STATE_STOPPED):
                self._add_distance(pr["distance_mm"], pr.get("linmot_mm"))
            stale = (self.live_status or {}).get("errors", 0) & ERR_NO_DISTANCE
            self._badge("distance", "–" if stale else f"{pr['distance_mm']} mm")
            self._badge("linmot", f"{(pr.get('linmot_mm') or 0):.1f} mm")
            self._badge("state", STATE_NAMES.get(pr.get("state"), "–"), OK)

    def _on_samples(self, rows):
        if self.op_running:
            self._op_samples(rows)

    def _on_run_done(self, res):
        if res.get("operate"):
            self._op_done(res)

    # ---------------------------------------------------------------- runs, tables, files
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
        a("window", "Resize the window (logical px), e.g. for screenshots; 0 = maximised.", {"w": "int", "h": "int"},
          lambda w=0, h=0: g(lambda: self._api_window(w, h)))
        a("screenshot", "PNG of: window or operate_plot.",
          {"path": "str", "part": "str, default window"},
          lambda path, part="window": g(lambda: self._api_screenshot(path, part)))
        a("screen", "Show the Operate, Compare or Calibrate screen.", {"name": "operate|compare|calibrate"},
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
        a("op_controller", "Operate: select a controller of the list (also while running).", {"controller": "id 1-5"},
          lambda controller: g(lambda: self._api_controller(int(controller))))
        a("setups", "The controller list in the control node and the selected id.", {},
          lambda: g(lambda: {"controller": (self.fw_gains or {}).get("id"), "setups": self.fw_setups}))
        a("setup_write", "Write controller `id` of the list (as Edit or Add; only while stopped); select: also "
                         "select it.", {"id": "1-5", "kalman": "bool", "smith": "bool", "Kp": "1/s", "Ti": "s",
                                        "Td": "s", "Tf": "s", "sigma_a": "mm/s^2", "select": "bool"},
          lambda id, kalman, smith, Kp, Ti=0.0, Td=0.0, Tf=TF_FIXED, sigma_a=300.0, select=False: g(
              lambda: self._api_setup_write(int(id), {"kalman": bool(kalman), "smith": bool(smith), "Kp": float(Kp),
                                                      "Ti": float(Ti), "Td": float(Td), "Tf": float(Tf),
                                                      "sigma_a": float(sigma_a)}, bool(select))))
        a("setup_delete", "Delete controller `id` from the list (only while stopped; a selected one is replaced by "
                          "another first).", {"id": "1-5"}, lambda id: g(lambda: self._api_setup_delete(int(id))))
        a("compare_state", "Compare: the form (selected controller's settings, unsaved edits) and the measurements "
                           "with their targets.", {}, lambda: g(self.compare.api_state))
        a("compare_show", "Compare: show or hide controller `id`'s measurement in the chart and table.",
          {"id": "1-5", "on": "bool"}, lambda id, on=True: g(lambda: self.compare.show_measurement(int(id), on)))
        a("errors", "The errors window: active and latched bits of the control node and the PC's own entries, "
                    "each with name, severity and what to do.", {}, lambda: g(self.errors.api))
        a("errors_clear", "Clear the errors that are no longer active (here and in the control node).", {},
          lambda: g(lambda: (self._errors_clear(), self.errors.api())[1]))
        a("errors_window", "Open the errors window (as clicking the State badge).", {},
          lambda: g(lambda: (self._errors_show(), True)[1]))
        a("op_measure", "Operate: run the Measure sequence (target placed and still; the rig moves!), ~21 s; "
                        "results in op_state.", {}, lambda: g(self._api_op_measure))
        a("cal_state", "Calibrate: sweep progress and instruction, the fit, the curve in the node.", {},
          lambda: g(self.cal.api_state))
        a("cal_start", "Calibrate: start the sweep (the rig moves after the first Continue).",
          {"nearest": "mm, optional", "farthest": "mm, optional", "step": "mm, optional"},
          lambda nearest=None, farthest=None, step=None: g(lambda: self.cal.api_start(nearest, farthest, step)))
        a("cal_continue", "Calibrate: Continue, after a person has done what the instruction says.", {},
          lambda: g(self.cal.api_continue))
        a("cal_cancel", "Calibrate: cancel the sweep and stop the LinMot.", {}, lambda: g(self.cal.cancel) or True)
        a("cal_load", "Calibrate: open a calibration file (name in pc-app/calibrations, or a path).", {"path": "str"},
          lambda path: g(lambda: self.cal.load(path)))
        a("cal_fit", "Calibrate: refit with this polynomial degree.", {"degree": "int 2-10"},
          lambda degree: g(lambda: (self.cal.sp_degree.setValue(int(degree)), self.cal.api_state())[1]))
        a("cal_write", "Calibrate: store the curve in the control node (only while stopped).", {},
          lambda: g(self.cal.write))
        a("sim_target", "Simulator only: put the target at this distance from the sensor [mm].", {"mm": "float"},
          lambda mm: g(lambda: self._api_sim_target(mm)))
        a("sim_target_motion", "Simulator only: a person moving the target (sine, amplitude mm, period s) or off.",
          {"on": "bool", "amplitude": "mm, default 60", "period": "s, default 4"},
          lambda on, amplitude=60.0, period=4.0: g(lambda: self._api_sim_motion(on, amplitude, period)))
        a("log", "Messages since index `since`.", {"since": "int, default 0"}, lambda since=0: g(lambda: self.log[since:]))
        a("quit", "Close the app (sends stop first).", {},
          lambda: g(lambda: (QtCore.QTimer.singleShot(200, self.close), True)[1]))

    def _api_controller(self, c):
        if c not in [x["id"] for x in self.fw_setups if x["used"]]:
            raise ValueError("not in the list: " + ", ".join(setup_name(x) for x in self.fw_setups if x["used"]))
        self._op_select(c)
        return True

    def _api_setup_write(self, cid, setup, select):
        if not 1 <= cid <= CTRL_SLOTS:
            raise ValueError(f"id: 1-{CTRL_SLOTS}")
        if not self._op_list_ready("setup_write"):
            raise RuntimeError("not connected or running")
        self.link.request("write_setup", (cid, setup, select))
        return True

    def _api_setup_delete(self, cid):
        s = next((x for x in self.fw_setups if x["id"] == cid and x["used"]), None)
        if s is None:
            raise ValueError("not in the list")
        if self.fw_gains and self.fw_gains["id"] != cid:
            if not self._op_list_ready("setup_delete"):
                raise RuntimeError("not connected or running")
            self.link.request("delete_setup", cid)
            return True
        return self._op_delete(confirm=False)

    def _api_status(self):
        return {"connected": self.connected_port, "live": self.live_status, "homed_ticked": self.cb_homed.isChecked(),
                "stroke_written": self.stroke_written, "running": self.op_running, "gains": self.fw_gains,
                "reach": self.reach(), "screen": self.screen, "api_port": self.api_port}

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
            self.user_disconnect = True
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
        widgets = {"window": self, "operate_plot": self.op_plot, "compare": self.compare,
                   "errors": self.errors_dlg or self}
        if part not in widgets:
            raise ValueError("part: " + ", ".join(widgets))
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
    global OP_DIR
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sim", action="store_true", help="connect to the simulator at start")
    ap.add_argument("--api-port", type=int, default=API_PORT, help=f"local tool API port (default {API_PORT})")
    ap.add_argument("--data", default=str(OP_DIR), help=f"folder for the session logs (default {OP_DIR})")
    ap.add_argument("--size", default="", help="window size WxH in logical px (default: maximised)")
    args = ap.parse_args()
    OP_DIR = Path(args.data)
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
