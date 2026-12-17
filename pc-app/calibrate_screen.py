"""Calibrate screen of pid_app: the sensor sweep (calibration.py), the curve fit and storing it in the control node.
Procedure: docs/sensor-calibration.md."""

import datetime
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6 import QtWidgets
from PySide6.QtCore import Qt, QTimer

import calibration as cal
from servo_link import INPUT_VOLTAGE
from ui import ACCENT, DANGER, OK, Banner, button, card, dspin, legend, muted, panel, plot, screen

from typing import TYPE_CHECKING

if TYPE_CHECKING:                   # for the editor only: lets Ctrl+click follow self.win
    from pid_app import MainWindow

SAVE_DIR = Path(__file__).resolve().parent / "calibrations"
AWAY = False                    # the rig: positive LinMot travel moves the sensor towards the target
DEGREE, INPUT = 6, INPUT_VOLTAGE
FIT_MAX_MM = 1150.0             # DISTANCE_MAX_MM in the firmware
ROUND_COLOURS = ["#2563eb", "#f59e0b", "#10b981", "#ef4444", "#8b5cf6", "#0ea5e9"]


def fmt_time(seconds):
    """A duration as '3 min 05 s', or '42 s' under a minute."""
    m, s = divmod(int(round(seconds)), 60)
    return f"{m} min {s:02d} s" if m else f"{s} s"


class CalibrateScreen(QtWidgets.QWidget):
    def __init__(self, win: "MainWindow"):
        """Builds the Sweep and Curve cards and the voltage and error plots; connects the worker's signals."""
        super().__init__()
        self.win = win
        self.run = None                 # cal.CalibrationRun while sweeping
        self.waiting = False            # the run waits for Continue
        self.data = None
        self.fit = None
        self.live = {}                  # round -> ([d], [v])
        h = screen(self)
        left = QtWidgets.QWidget()
        left.setFixedWidth(320)
        lv = QtWidgets.QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.setSpacing(6)

        c, cl = card("Sweep")
        form = QtWidgets.QFormLayout()
        self.sp_near = dspin(50, 1400, 100, 5, 0)
        self.sp_far = dspin(100, 1500, 1500, 10, 0)
        self.sp_step = dspin(0.5, 20, 1, 0.5, 1)
        for w, name, tip in ((self.sp_near, "Nearest distance [mm]", "Where the target is placed first: measure it "
                                                                     "carefully, it is the absolute reference"),
                             (self.sp_far, "Farthest distance [mm]", "The sweep covers nearest to farthest in rounds "
                                                                     "of one stroke each"),
                             (self.sp_step, "Step [mm]", "One point per step")):
            w.setToolTip(tip)
            w.valueChanged.connect(self._update_estimate)
            form.addRow(name, w)
        cl.addLayout(form)
        self.estimate = muted("")
        self.estimate.setWordWrap(True)
        cl.addWidget(self.estimate)
        self.instr = Banner()
        cl.addWidget(self.instr)
        self.btn = button("Start", slot=self._primary, kind="primary", height=40)
        cl.addWidget(self.btn)
        row = QtWidgets.QHBoxLayout()
        self.bar = QtWidgets.QProgressBar()
        self.bar.setRange(0, 1000)
        self.bar.setTextVisible(False)
        row.addWidget(self.bar, 1)
        self.btn_cancel = button("Cancel", slot=self.cancel)
        row.addWidget(self.btn_cancel)
        cl.addLayout(row)
        self.bar_text = muted("")
        cl.addWidget(self.bar_text)
        lv.addWidget(c)

        c, cl = card("Curve")
        self.result = QtWidgets.QLabel("No calibration loaded")
        self.result.setObjectName("bigValue")
        self.result.setWordWrap(True)
        cl.addWidget(self.result)
        self.result_detail = muted("")
        self.result_detail.setWordWrap(True)
        cl.addWidget(self.result_detail)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("Degree"))
        self.sp_degree = QtWidgets.QSpinBox()
        self.sp_degree.setRange(2, 10)
        self.sp_degree.setValue(DEGREE)
        self.sp_degree.setToolTip("Polynomial degree of the curve: higher follows the points closer, but may wiggle")
        self.sp_degree.valueChanged.connect(self.refit)
        row.addWidget(self.sp_degree)
        row.addStretch(1)
        self.btn_open = button("Open file…", "A saved calibration (pc-app/calibrations)", self._open)
        row.addWidget(self.btn_open)
        cl.addLayout(row)
        self.btn_write = button("Write to control node", "Stores the curve in the control node's flash (only while "
                                "stopped)", self._write_clicked, "primary", 36)
        cl.addWidget(self.btn_write)
        self.node_curve = muted("")
        self.node_curve.setTextFormat(Qt.RichText)
        cl.addWidget(self.node_curve)
        lv.addWidget(c)
        lv.addStretch(1)
        h.addWidget(left)

        plots, pl = panel()
        split = QtWidgets.QSplitter(Qt.Vertical)
        self.p_v, self.p_e = plot("voltage [V]"), plot("curve error [mm]", "distance [mm]")
        for p in (self.p_v, self.p_e):
            split.addWidget(p)
        self.p_e.setXLink(self.p_v)
        split.setSizes([500, 220])
        legend(self.p_v)
        pl.addWidget(split)
        h.addWidget(plots, 1)

        self.redraw = QTimer(self)
        self.redraw.setInterval(500)
        self.redraw.timeout.connect(self._draw_live)
        win.worker.cal_event.connect(self._on_event)
        win.worker.status.connect(self._on_status)
        self._update_estimate()
        self._draw()
        self._update_buttons()

    # ---------------------------------------------------------------- sweep
    @property
    def running(self):
        """True while a calibration sweep runs."""
        return self.run is not None

    def settings(self):
        """The sweep settings from the form and the main window's stroke; raises ValueError if they are invalid."""
        s = cal.Settings(stroke_mm=float(self.win.stroke), start_mm=self.sp_near.value(),
                         end_mm=self.sp_far.value(), step_mm=self.sp_step.value(), away=AWAY)
        s.check()
        return s

    def _update_estimate(self, *_):
        """Shows the number of rounds and the estimated sweep time, or why the settings are invalid."""
        try:
            s = self.settings()
            n = len(cal.plan_rounds(s))
            self.estimate.setText(f"{n} round{'s' * (n > 1)} of {s.usable_stroke():.0f} mm, about "
                                  f"{fmt_time(cal.estimate_s(s))} plus moving the target between rounds")
        except (ValueError, ZeroDivisionError) as e:
            self.estimate.setText(str(e))

    def _primary(self):
        """Start/Continue button: lets a waiting sweep go on, or starts a new one (a refusal shown as a warning)."""
        if self.waiting:
            self.waiting = False
            self.run.proceed.set()
            self._update_buttons()
        elif not self.running:
            try:
                self.start()
            except (RuntimeError, ValueError) as e:
                self.win.message("warn", str(e))

    def start(self):
        """Starts a sweep in the worker; raises RuntimeError if not connected, the servo runs or the link is busy."""
        w = self.win
        why = ("the control node is not connected" if not w.connected_port else
               "the servo is running" if w.operate.running or w.step.running else
               "the link is busy" if w.worker.busy else None)
        if why:
            raise RuntimeError(f"cannot calibrate: {why}")
        s = self.settings()
        self.data, self.fit, self.live = None, None, {}
        self.run = cal.CalibrationRun(None, s, w.worker.emit_cal)
        self.bar.setValue(0)
        self.bar_text.setText("")
        self._draw()
        w.worker.request("calibrate", self.run)
        w.message("info", f"Calibration started: {s.start_mm:.0f}-{s.end_mm:.0f} mm, step {s.step_mm:g} mm")
        self.redraw.start()
        self._update_buttons()

    def cancel(self):
        """Asks the running sweep to cancel; it then stops the LinMot."""
        if self.run is not None:
            self.run.cancel.set()

    def _set_instr(self, text, kind="info"):
        """Shows text in the instruction banner, styled by kind (info, warn, error)."""
        self.instr.show_text(text, kind)

    def _on_event(self, kind, d):
        """Handles the sweep's events (instruction, progress, point, warning, end) and the curve write's result."""
        if kind == "instruction":
            self.waiting = d["wait"]
            self._set_instr(d["text"] if d["wait"] else "Sweeping: keep the target still.")
        elif kind == "progress":
            self.bar.setValue(int(1000 * d["fraction"]))
            self.bar_text.setText(f"{100 * d['fraction']:.0f} %, about {fmt_time(d['eta_s'])} left")
        elif kind == "point":
            ds, vs = self.live.setdefault(d["round"], ([], []))
            ds.append(d["distance_mm"])
            vs.append(d["voltage_v"])
        elif kind == "warning":
            self._set_instr(d["text"], "warn")
            self.win.message("warn", d["text"])
        elif kind in ("done", "cancelled", "error"):
            self.run, self.waiting = None, False
            self.redraw.stop()
            if kind == "done":
                self.data = d["data"]
                path = self._save()
                self._set_instr(f"Done. Check the curve, then write it to the control node. Saved as {path.name}.")
                self.bar.setValue(1000)
                self.bar_text.setText("done")
                self.refit()
                self.win.message("info", f"Calibration done: {len(self.data.points)} points, {path.name}")
            elif kind == "cancelled":
                self._set_instr("Cancelled: the LinMot is stopped.", "warn")
                self.win.message("warn", "Calibration cancelled")
            else:
                self._set_instr(d["text"], "error")
                self.win.message("error", f"Calibration: {d['text']}")
        elif kind == "written":
            if d["ok"]:
                path = self._save(self.fit)
                self.win.message("info", f"Curve stored in the control node; copy {path.name}")
            else:
                self.win.message("error", f"Curve not stored: {d['error']}")
        self._update_buttons()

    def _update_buttons(self):
        """Labels, enables and shows the buttons and inputs for the idle, sweeping or waiting state."""
        idle = not self.running
        self.btn.setText("Continue" if self.waiting else "Start" if idle else "Sweeping…")
        self.btn.setEnabled(self.waiting or idle)
        self.btn_cancel.setVisible(not idle)
        self.bar.setVisible(not idle or self.bar.value() > 0)
        for w in (self.sp_near, self.sp_far, self.sp_step, self.sp_degree, self.btn_open):
            w.setEnabled(idle)
        self.btn_write.setEnabled(idle and self.fit is not None)

    def _on_status(self, st):
        """Shows from the status whether the control node holds a curve, and its degree."""
        n = st.get("curve_count") or 0
        self.node_curve.setText(f"Control node: <span style='color:{OK}'>curve stored</span> (degree {n - 1})" if n
                                else f"Control node: <span style='color:{DANGER}'>no curve</span>, the servo "
                                     "will not run")

    # ---------------------------------------------------------------- fit and curve
    def refit(self, *_):
        """Fits the curve at the chosen degree, from above the clipped near-end plateau up to 1150 mm."""
        if self.data is None:
            return
        d, v = self.data.arrays()
        top = d[v >= v.max() - 0.005]           # the clipped plateau at the near end
        lo = top.max() + 5.0 if top.size and top.max() < d.max() - 50 else d.min()
        hi = min(cal.usable_d_max(self.data), FIT_MAX_MM)
        try:
            self.fit = cal.fit_curve(self.data, self.sp_degree.value(), INPUT, lo, hi)
        except ValueError as e:
            self.fit = None
            self.win.message("error", f"Fit: {e}")
        self._draw()
        self._update_buttons()

    def write(self):
        """Asks the worker to store the fit's curve in the node; RuntimeError without a fit or unless stopped."""
        if self.fit is None:
            raise RuntimeError("no curve: run or open a calibration first")
        if self.win.live_status.get("state") != 0:
            raise RuntimeError("the control node stores the curve only while stopped")
        self.win.worker.request("write_curve", self.fit.curve)
        return True

    def _write_clicked(self):
        """Write button: writes the curve, a refusal shown as a warning."""
        try:
            self.write()
        except RuntimeError as e:
            self.win.message("warn", str(e))

    def _open(self):
        """Open button: picks a calibration file in calibrations/ and loads it."""
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open calibration", str(SAVE_DIR), "Calibration (*.json)")
        if path:
            self.load(path)

    def load(self, path):
        """Loads a calibration file (name in calibrations/ or a path) and refits; returns the path and point count."""
        p = Path(path)
        if not p.is_absolute():
            p = SAVE_DIR / p
        self.data, curve = cal.load(str(p))
        if curve is not None:
            self.sp_degree.blockSignals(True)
            self.sp_degree.setValue(curve.count - 1)
            self.sp_degree.blockSignals(False)
        self.live = {}
        self._set_instr("")
        self.bar.setValue(0)
        self.bar_text.setText("")
        self.refit()
        return {"loaded": str(p), "points": len(self.data.points)}

    def _save(self, fit=None):
        """Saves the data (and the fit, if given) as calibrations/calibration-<date>-<time>.json; returns the path."""
        SAVE_DIR.mkdir(exist_ok=True)
        path = SAVE_DIR / f"calibration-{datetime.datetime.now():%Y%m%d-%H%M%S}.json"
        cal.save(str(path), self.data, fit)
        return path

    # ---------------------------------------------------------------- plots
    def _draw_live(self):
        """Plots the sweep's points so far, one colour per round."""
        self.p_v.clear()
        for k, (ds, vs) in sorted(self.live.items()):
            self.p_v.plot(ds, vs, pen=None, symbol="o", symbolSize=3, symbolPen=None,
                          symbolBrush=ROUND_COLOURS[k % len(ROUND_COLOURS)], name=f"round {k + 1}")

    def _draw(self):
        """Plots the measured points, the fitted curve and its error, and shows the error in the Curve card."""
        self.p_v.clear()
        self.p_e.clear()
        self.p_e.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#9ca3af", width=1)))
        if self.data is None:
            self.result.setText("No calibration loaded")
            self.result_detail.setText("")
            return
        d, v = self.data.arrays()
        self.p_v.plot(d, v, pen=None, symbol="o", symbolSize=3, symbolPen=None, symbolBrush="#9aa5b1",
                      name="measured")
        f = self.fit
        if f is None:
            return
        use = (d >= f.d_range[0]) & (d <= f.d_range[1])
        vv = np.linspace(v[use].min(), v[use].max(), 400)
        self.p_v.plot(f.curve.distance_mm(vv), vv, pen=pg.mkPen(ACCENT, width=2), name="curve")
        self.p_e.plot(d[use], f.curve.distance_mm(v[use]) - d[use], pen=None, symbol="o", symbolSize=3,
                      symbolPen=None, symbolBrush=ACCENT)
        lim = max(5.0, 3 * f.rms_mm)
        self.p_e.setYRange(-lim, lim)
        self.result.setText(f"Error {f.rms_mm:.1f} mm rms, {f.max_mm:.0f} mm max")
        self.result_detail.setText(f"{f.d_range[0]:.0f}-{f.d_range[1]:.0f} mm, {len(self.data.points)} points, "
                                   f"calibrated {self.data.date[:16].replace('T', ' ')}")

    # ---------------------------------------------------------------- API
    def api_state(self):
        """The screen's state for the tool API: sweep progress, instruction, fit and the node's curve."""
        f = self.fit
        return {"running": self.running, "waiting_for_continue": self.waiting,
                "instruction": self.instr.text() if self.instr.isVisible() else "",
                "progress": self.bar.value() / 1000, "progress_text": self.bar_text.text(),
                "estimate": self.estimate.text(), "points": sum(len(x[0]) for x in self.live.values()),
                "fit": None if f is None else {"degree": f.curve.count - 1, "d_range": list(f.d_range),
                                               "rms_mm": f.rms_mm, "max_mm": f.max_mm},
                "node_curve": self.node_curve.text()}

    def api_start(self, nearest=None, farthest=None, step=None):
        """API cal_start: puts the given distances and step into the form and starts the sweep; returns api_state."""
        for w, x in ((self.sp_near, nearest), (self.sp_far, farthest), (self.sp_step, step)):
            if x is not None:
                w.setValue(float(x))
        self.start()
        return self.api_state()

    def api_continue(self):
        """API cal_continue: presses Continue; RuntimeError if the sweep is not waiting for it."""
        if not self.waiting:
            raise RuntimeError("the calibration is not waiting for Continue")
        self._primary()
        return True
