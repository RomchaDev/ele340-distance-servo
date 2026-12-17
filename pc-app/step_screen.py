"""Step response screen: open-loop speed steps of the LinMot from 0 mm, the fit of the plant K e^(-τs)/s to each run
(step_fit.py), their mean, and the mean as the model's plant (control_model.design). Runs are saved to
data/step/<date>/run-<n>-v<speed>.json."""

import contextlib
import datetime
import io
import json
import threading
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6 import QtGui, QtWidgets
from PySide6.QtCore import Qt, QTimer, Signal

import control_model as cm
import step_fit as sf
from ui import COLOURS, DANGER, MUTED, OK, Banner, button, card, dspin, left_column, legend, muted, panel, plot, screen

from typing import TYPE_CHECKING

if TYPE_CHECKING:                   # for the editor only: lets Ctrl+click follow self.win
    from pid_app import MainWindow

COLUMNS = ["t_s", "distance_mm", "voltage_v", "linmot_mm", "speed_cmd_mm_s"]
NEAREST_MM, FARTHEST_MM = 200.0, 1100.0  # the whole run stays inside the curve's valid range


def target_range(travel):
    """Allowed target distance with the slider at 0 mm: the run ends `travel` closer."""
    return NEAREST_MM + travel, FARTHEST_MM
MIN_RUNS = 3


class StepRun:
    """One run: the control node's recording (t from the speed step) and the fits of distance and pulses."""

    def __init__(self, speed, rec, t_stop, created=None, warnings=(), path=None):
        """Keeps the recording and fits it: distance (sf.fit), LinMot position (fit_linmot), dead time (delay_fit)."""
        self.speed, self.rec, self.t_stop, self.path = float(speed), rec, t_stop, path
        self.created = created or datetime.datetime.now().isoformat(timespec="seconds")
        self.warnings, self.use = list(warnings), True
        self.fit = self.fit_p = self.delay = self.error = None
        t, y, lin = rec[:, 0], rec[:, 1], rec[:, 3]
        m = t <= (t_stop if t_stop is not None else np.inf)
        try:
            k = m & np.isfinite(y)
            self.fit = sf.fit(t[k], y[k], self.speed)
            self.fit_p = sf.fit_linmot(t[m], lin[m], self.speed)
            self.delay = sf.delay_fit(t, y, lin)        # the whole run, stop included
        except Exception as e:          # noqa: BLE001 - shown as not fitted
            self.error = str(e)

    @property
    def tau_drive(self):
        """The dead time after the pulses, from the whole run (step_fit.delay_fit)."""
        return self.delay["tau"] if self.delay else None

    def label(self):
        """The run's line in the list: speed, K and the dead times, or why it was not fitted."""
        if self.fit is None:
            return f"{self.speed:.0f} mm/s · not fitted: {self.error}"
        return (f"{self.speed:.0f} mm/s · K {self.fit['K']:.3f}\nτ after the pulses {1000 * self.tau_drive:.0f} ms "
                f"(ramp fit {1000 * self.fit['tau']:.0f} ms)")

    def to_json(self):
        """The run as a JSON-ready dict: settings, fits and the recording (NaN as null)."""
        rows = [[None if not np.isfinite(v) else round(float(v), 4) for v in r] for r in self.rec]
        return {"version": 2, "created": self.created, "speed_mm_s": self.speed, "t_stop_s": self.t_stop,
                "model": "y = y0 for t < tau, y0 - K u (t - tau) after; t = 0 at the speed step",
                "fit": self.fit, "fit_linmot": self.fit_p, "delay": self.delay, "corrected": {"tau_drive": self.tau_drive},
                "warnings": self.warnings, "recording": {"columns": COLUMNS, "rows": rows}}

    @staticmethod
    def load(path):
        """Reads a saved run-*.json back into a StepRun (the fits are computed again)."""
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        rows = [[np.nan if v is None else v for v in r] for r in d["recording"]["rows"]]
        return StepRun(d["speed_mm_s"], np.array(rows, dtype=float).reshape(-1, len(COLUMNS)), d.get("t_stop_s"),
                       d.get("created"), d.get("warnings", []), path)


def plant(runs):
    """K and the dead times of the runs, as control_model takes them: τ after the pulses (mean, std, max) and the
    largest raw τ."""
    K = np.array([r.fit["K"] for r in runs])
    td = np.array([r.tau_drive for r in runs])
    return {"K": float(K.mean()), "K_std": float(K.std(ddof=1)) if len(K) > 1 else 0.0, "tau_mean": float(td.mean()),
            "tau_std": float(td.std(ddof=1)) if len(td) > 1 else 0.0, "tau_max": float(td.max()),
            "tau_raw_mean": float(np.mean([r.fit["tau"] for r in runs])),
            "tau_raw_max": float(max(r.fit["tau"] for r in runs)), "n": len(runs)}


class StepScreen(QtWidgets.QWidget):
    designed = Signal(str)          # "" or the error of control_model.design

    def __init__(self, win: "MainWindow"):
        """Builds the Step response screen: the step test settings, the runs list, the Plant card and the plot."""
        super().__init__()
        self.win = win
        self.runs = []
        self.todo = 0                   # runs still to do in this series
        self.series = None              # (speed, travel) while a series runs
        self.designed.connect(self._designed)
        h = screen(self)
        scroll, lv = left_column(330)

        c, cl = card("Step test")
        cl.addWidget(muted("The LinMot runs open loop from 0 mm at a constant speed; the measured distance is fitted "
                           "with y = y0 − K·u·(t − τ)."))
        form = QtWidgets.QFormLayout()
        self.sp_speed = dspin(20, 400, 100, 10, 0)
        self.sp_travel = dspin(30, 200, 150, 10, 0)
        self.sp_runs = QtWidgets.QSpinBox()
        self.sp_runs.setRange(1, 20)
        self.sp_runs.setValue(5)
        for w, name, tip in ((self.sp_speed, "Speed [mm/s]", "u: the commanded LinMot speed"),
                             (self.sp_travel, "Travel [mm]", "How far the LinMot moves; it brakes before"),
                             (self.sp_runs, "Runs", "Runs in a series; each starts and ends at 0 mm")):
            w.setToolTip(tip)
            form.addRow(name, w)
        cl.addLayout(form)
        self.target = QtWidgets.QLabel()
        self.target.setTextFormat(Qt.RichText)
        self.target.setToolTip("The target's distance with the slider at 0 mm; the run ends one travel closer, "
                               f"and the whole run must stay within {NEAREST_MM:.0f}-{FARTHEST_MM:.0f} mm")
        cl.addWidget(self.target)
        self.btn = button("Start", "Run the series (the rig moves)", self._start_stop, "primary", 40)
        cl.addWidget(self.btn)
        self.progress = muted()
        cl.addWidget(self.progress)
        self.banner = Banner()
        cl.addWidget(self.banner)
        lv.addWidget(c)

        c, cl = card("Runs", fold=True)
        self.list = QtWidgets.QListWidget()
        self.list.setToolTip("Ticked runs are averaged and drawn")
        self.list.itemChanged.connect(self._ticked)
        self.list.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.list.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.list.setWordWrap(True)
        cl.addWidget(self.list)
        self.empty = muted("None yet")
        cl.addWidget(self.empty)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(button("Open…", "Add saved runs (data/step)", self._open))
        row.addStretch(1)
        self.btn_clear = button("Clear", "Remove the runs from the list (the files stay)", self.clear)
        row.addWidget(self.btn_clear)
        cl.addLayout(row)
        lv.addWidget(c)

        c, cl = card("Plant")
        self.result = QtWidgets.QLabel("–")
        self.result.setObjectName("bigValue")
        self.result.setWordWrap(True)
        cl.addWidget(self.result)
        self.detail = muted()
        cl.addWidget(self.detail)
        self.btn_model = button("Use for the model", "Design the model (control_model.py) from these runs: the P4 and P6 "
                                "targets and the simulator use it", self.use_for_model, "primary", 34)
        cl.addWidget(self.btn_model)
        self.model_note = muted()
        cl.addWidget(self.model_note)
        lv.addWidget(c)
        lv.addStretch(1)
        h.addWidget(scroll)

        right, rl = panel()
        self.p = plot("distance change [mm]", "t [s] from the speed step")
        self.legend = legend(self.p)
        rl.addWidget(self.p)
        h.addWidget(right, 1)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(250)
        self.redraw()

    # ---------------------------------------------------------------- series
    @property
    def running(self):
        """True while a series runs."""
        return self.series is not None

    def _tick(self):
        """Every 250 ms: shows the target's distance against the allowed range; locks the inputs while running."""
        home = self.win.target_home_mm()
        lo, hi = target_range(self.sp_travel.value())
        ok = home is not None and lo <= home <= hi
        self.target.setText(f"Target at 0 mm: <span style='color:{MUTED}'>no distance</span>" if home is None else
                            f"Target at 0 mm: <b style='color:{OK if ok else DANGER}'>{home:.0f} mm</b> "
                            f"<span style='color:{MUTED}'>({lo:.0f}-{hi:.0f})</span>")
        for w in (self.sp_speed, self.sp_travel, self.sp_runs):
            w.setEnabled(not self.running)
        self.btn_clear.setEnabled(bool(self.runs) and not self.running)

    def why_not(self):
        """Reasons a series cannot start now (empty if it can): servo state, target position, or a run too long."""
        w = self.win
        home = w.target_home_mm()
        reasons = w.start_reasons() + (["stop the servo first"] if w.operate.running or w.worker.busy else [])
        lo, hi = target_range(self.sp_travel.value())
        if home is not None and not lo <= home <= hi:
            reasons.append(f"place the target {lo:.0f}-{hi:.0f} mm from the sensor")
        if self.sp_travel.value() / self.sp_speed.value() > 5.5:
            reasons.append("the run would outlast the recorder (8 s): raise the speed or shorten the travel")
        return reasons

    def _start_stop(self):
        """Start/Stop button: stops the running series, or starts a new one."""
        if self.running:
            self.todo = 0
            self.win.worker.request_stop()
            return True
        return self.start()

    def start(self):
        """Starts a series with the set speed, travel and number of runs, or shows why it cannot start."""
        reasons = self.why_not()
        if reasons:
            self.banner.show_text("Cannot start: " + "; ".join(reasons), "error")
            return False
        self.banner.show_text("")
        self.series, self.todo = (self.sp_speed.value(), self.sp_travel.value()), self.sp_runs.value()
        self.btn.setText("Stop")
        self._next()
        return True

    def _next(self):
        """Starts the next run of the series on the worker and updates the progress line."""
        n = self.sp_runs.value()
        self.progress.setText(f"Run {n - self.todo + 1} of {n}…")
        self.todo -= 1
        self.win.worker.request("step", *self.series)

    def run_done(self, res):
        """Called when a run ends: fits and saves it, then starts the next run after 0.5 s or ends the series."""
        if res["rec"] is not None and len(res["rec"]) > 20:
            run = StepRun(res["speed"], res["rec"], res["t_stop"], warnings=res["warnings"])
            run.path = self._save(run)
            self.runs.append(run)
            self.redraw()
        if res["warnings"]:
            self.todo = 0
            self.banner.show_text("; ".join(res["warnings"]), "error")
        if self.todo > 0:
            QTimer.singleShot(500, self._next)
            return
        self.series = None
        self.btn.setText("Start")
        self.progress.setText("")
        self.win.message("info", f"Step series ended; {len(self.runs)} runs in the list")

    def _save(self, run):
        """Writes the run to data/step/<date>/run-<n>-v<speed>.json and returns the path."""
        folder = self.win.data / "step" / datetime.date.today().isoformat()
        folder.mkdir(parents=True, exist_ok=True)
        n = 1 + max([int(f.stem.split("-")[1]) for f in folder.glob("run-*-v*.json")] or [0])
        path = folder / f"run-{n}-v{run.speed:.0f}.json"
        path.write_text(json.dumps(run.to_json()), encoding="utf-8")
        return path

    # ---------------------------------------------------------------- runs
    def _open(self):
        """Open button: adds the runs picked in a file dialog."""
        paths, _ = QtWidgets.QFileDialog.getOpenFileNames(self, "Open runs", str(self.win.data / "step"),
                                                          "Step runs (run-*.json)")
        self.load(paths)

    def load(self, paths):
        """Adds saved runs from these files to the list; returns the number of runs in the list."""
        for p in paths:
            try:
                self.runs.append(StepRun.load(p))
            except (OSError, ValueError, KeyError) as e:
                self.win.message("warn", f"{Path(p).name}: {e}")
        self.redraw()
        return len(self.runs)

    def clear(self):
        """Clear button: removes all runs from the list (the files stay)."""
        self.runs = []
        self.redraw()

    def used(self):
        """The ticked runs that have a fit."""
        return [r for r in self.runs if r.use and r.fit is not None]

    def _ticked(self, item):
        """Takes a run into or out of the mean when its tick changes, and redraws the plot."""
        self.runs[item.data(Qt.UserRole)].use = item.checkState() == Qt.Checked
        self._draw()

    def redraw(self):
        """Rebuilds the runs list with ticks and colours, then redraws the plot."""
        self.list.blockSignals(True)
        self.list.clear()
        for i, r in enumerate(self.runs):
            it = QtWidgets.QListWidgetItem(f"#{i + 1}  {r.label()}")
            it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
            it.setCheckState(Qt.Checked if r.use else Qt.Unchecked)
            it.setForeground(QtGui.QColor(COLOURS[i % len(COLOURS)]))
            it.setToolTip(f"{r.path or 'not saved'}" + (f"\n{'; '.join(r.warnings)}" if r.warnings else ""))
            it.setData(Qt.UserRole, i)
            self.list.addItem(it)
        self.list.blockSignals(False)
        n = len(self.runs)
        self.list.setVisible(n > 0)
        self.empty.setVisible(n == 0)
        if n:
            self.list.setFixedHeight(sum(self.list.sizeHintForRow(i) for i in range(n)) + 2 * self.list.frameWidth() + 2)
        self._draw()

    def _draw(self):
        """Plots each ticked run's distance change and fit, the mean line if all share one speed, the plant numbers."""
        self.p.clear()
        self.legend.clear()
        runs = self.used()
        t_end = 0.0
        for i, r in enumerate(self.runs):
            if not (r.use and r.fit):
                continue
            t, y = r.rec[:, 0], r.rec[:, 1]
            m = np.isfinite(y) & (t <= (r.t_stop or np.inf))
            c = COLOURS[i % len(COLOURS)]
            self.p.plot(t[m], r.fit["y0"] - y[m], pen=None, symbol="o", symbolSize=3, symbolPen=None, symbolBrush=c)
            tt = np.linspace(-0.3, t[m].max(), 200)
            self.p.plot(tt, r.fit["y0"] - sf.model(tt, r.fit["K"], r.fit["tau"], r.fit["y0"], r.speed),
                        pen=pg.mkPen(c, width=1, style=Qt.DashLine))
            t_end = max(t_end, float(t[m].max()))
        speeds = {r.speed for r in runs}
        if runs and len(speeds) == 1:
            p, u = plant(runs), speeds.pop()
            tt = np.linspace(-0.3, t_end, 200)
            self.p.plot(tt, u * p["K"] * np.clip(tt - p["tau_raw_mean"], 0, None), pen=pg.mkPen("#111827", width=2.4),
                        name=f"mean: K {p['K']:.3f}, τ {1000 * p['tau_raw_mean']:.0f} ms (from the speed step)")
        self.legend.setVisible(bool(runs) and not speeds)    # only the mean line has a name
        if runs:
            self.p.setXRange(-0.3, t_end + 0.05, padding=0)
        self._show_plant(runs)

    def _show_plant(self, runs):
        """Shows the current model and the ticked runs' mean K and τ; enables Use for the model from MIN_RUNS runs."""
        m = self.win.model
        self.model_note.setText(f"Model now: K {m.K:.3f}, τ {1000 * m.tau_mean:.0f} ± {1000 * m.tau_std:.0f} ms" +
                                (f" ({m.path.parent.name})" if m.path else " (defaults)"))
        if not runs:
            self.result.setText("–")
            self.detail.setText(f"Tick at least {MIN_RUNS} fitted runs")
            self.btn_model.setEnabled(False)
            return
        p = plant(runs)
        self.result.setText(f"K {p['K']:.3f} ± {p['K_std']:.3f}\nτ {1000 * p['tau_mean']:.0f} ± "
                            f"{1000 * p['tau_std']:.0f} ms")
        self.detail.setText(f"Mean ± std of {p['n']} runs; τ after the pulses, from the whole run (ramp fit "
                            f"{1000 * p['tau_raw_mean']:.0f} ms, largest {1000 * p['tau_raw_max']:.0f} ms)")
        self.btn_model.setEnabled(p["n"] >= MIN_RUNS and not self.running)

    # ---------------------------------------------------------------- model
    def use_for_model(self):
        """Use for the model button: designs the model from the ticked runs' mean plant in a background thread."""
        runs = self.used()
        if len(runs) < MIN_RUNS:
            raise RuntimeError(f"tick at least {MIN_RUNS} fitted runs")
        p = plant(runs)
        out = self.win.data / "model" / datetime.date.today().isoformat()
        self.btn_model.setEnabled(False)
        self.model_note.setText("Designing the model…")

        def work():
            """Runs control_model.design and signals "" or the error."""
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    cm.design(p["K"], p["tau_mean"], p["tau_std"], p["tau_raw_max"], str(out))
                self.designed.emit("")
            except Exception as e:      # noqa: BLE001 - shown
                self.designed.emit(f"{type(e).__name__}: {e}")
        threading.Thread(target=work, daemon=True).start()
        return str(out)

    def _designed(self, err):
        """Called when the model design ends: loads the new model and updates P4 and P6, or reports the error."""
        if err:
            self.win.message("error", f"Model not written: {err}")
        else:
            self.win.model.load()
            self.win.meas.changed.emit()        # P4 and P6 follow the new plant
            self.win.message("info", f"Model written to {self.win.model.path.parent}; the simulator takes it at the "
                                     "next connect")
        self._draw()

    def api_state(self):
        """The Step screen's state for the API (step_state): runs, their fits, the mean plant and the model."""
        runs = self.used()
        return {"running": self.running, "todo": self.todo, "progress": self.progress.text(),
                "banner": self.banner.text() if self.banner.isVisible() else "",
                "runs": [{"speed": r.speed, "use": r.use, "fit": r.fit, "tau_drive": r.tau_drive, "error": r.error,
                          "file": str(r.path) if r.path else None} for r in self.runs],
                "plant": plant(runs) if runs else None, "model": {"K": self.win.model.K,
                                                                  "tau_mean": self.win.model.tau_mean,
                                                                  "file": str(self.win.model.path)},
                "model_note": self.model_note.text()}

    def api_start(self, speed=None, travel=None, runs=None):
        """Sets speed, travel and runs if given and starts a series (API step_start); raises if it cannot start."""
        for w, x in ((self.sp_speed, speed), (self.sp_travel, travel), (self.sp_runs, runs)):
            if x is not None:
                w.setValue(x)
        if self.running:
            raise RuntimeError("a series is running")
        if not self.start():
            raise RuntimeError(self.banner.text())
        return self.api_state()
