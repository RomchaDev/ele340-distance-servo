"""Operate screen: run the servo, pick the controller, and Measure the selected controller against the targets.

Measure: the target fixed, the servo holds 50 mm short of it (P5), then steps 50 mm closer and back (P1-P3)."""

import collections
import datetime
import time

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtWidgets
from PySide6.QtCore import Qt

import pid_metrics as pm
from measurements import MEASURE_TARGET_MM, TARGET_ROWS, measure_plan
from servo_link import (CTRL_SLOTS, ERR_SETUP, ERRORS, MAX_SPEED_MM_S, SEV_BLOCK, SEV_HOLD, STATE_RUNNING, setup_name,
                        setup_tip)
from setup_widgets import SetupDialog, fill_setup_combo
from ui import (ACCENT, DANGER, DIALOG_STYLE, MUTED, OK, Banner, button, card, dspin, left_column, legend, muted, panel,
                plot, restyle, screen)

from typing import TYPE_CHECKING

if TYPE_CHECKING:                   # for the editor only: lets Ctrl+click follow self.win
    from pid_app import MainWindow


def rated(t, v):
    """A target's value with ✓/✗ (rich text)."""
    ok = pm.passes(t, v)
    return pm.fmt_target_value(t, v) + ("" if ok is None else
                                        f" <span style='color:{OK if ok else DANGER}'>{'✓' if ok else '✗'}</span>")


class MeasureDialog(QtWidgets.QDialog):
    """Place the target (Measure only while it is within reach), then about 20 s with the target still."""

    def __init__(self, op: "OperateScreen"):
        """Builds the dialog: the instruction, the live target distance, Cancel and Measure, a 200 ms refresh timer."""
        super().__init__(op.win)
        self.op, self.win = op, op.win
        lo, hi = MEASURE_TARGET_MM
        self.setWindowTitle("Measure the targets")
        self.setStyleSheet(DIALOG_STYLE)
        self.setMinimumWidth(400)
        v = QtWidgets.QVBoxLayout(self)
        v.setSpacing(10)
        self.title = QtWidgets.QLabel(f"Place the target {lo:.0f}-{hi:.0f} mm from the sensor")
        self.title.setObjectName("sectionTitle")
        self.title.setToolTip("With the platform at 0 mm. The servo then holds the target's distance minus 50 mm for "
                              "13 s and steps 50 mm closer and back.")
        self.live = QtWidgets.QLabel()
        self.live.setObjectName("bigValue")
        self.live.setTextFormat(Qt.RichText)
        v.addWidget(self.title)
        v.addWidget(self.live)
        row = QtWidgets.QHBoxLayout()
        row.addStretch(1)
        self.btn_cancel = button("Cancel", slot=self.reject)
        self.btn_go = button("Measure", slot=self._go, kind="primary")
        row.addWidget(self.btn_cancel)
        row.addWidget(self.btn_go)
        v.addLayout(row)
        self.measuring = False          # None: ended with an error, Close shown
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(200)
        self._tick()

    def _tick(self):
        """Shows Measure progress while measuring, else the target's distance, and enables Measure while in reach."""
        if self.measuring:
            p = self.op.measure_progress()
            if p:
                self.live.setText(f"Measuring… {p[0]:.0f} of {p[1]:.0f} s")
            return
        if self.measuring is None:
            return
        home = self.win.target_home_mm()
        ok = home is not None and MEASURE_TARGET_MM[0] <= home <= MEASURE_TARGET_MM[1]
        self.live.setText(f"<span style='color:{MUTED}'>Target: no distance</span>" if home is None else
                          f"Target: <span style='color:{OK if ok else DANGER}'>{home:.0f} mm</span>")
        self.btn_go.setEnabled(ok)

    def _go(self):
        """Measure button: starts Measure and asks to keep the target still; after an error it closes the dialog."""
        if self.measuring is None:
            self.accept()
        elif not self.op.measure_start():
            self.title.setText("The servo did not start: see the banner on Operate.")
        else:
            self.measuring = True
            self.title.setText("Keep the target still")
            self.btn_go.setEnabled(False)

    def reject(self):
        """Cancel: cancels a running Measure, then closes the dialog."""
        if self.measuring:
            self.op.measure_cancel()
        super().reject()

    def ended(self, err):
        """Called when Measure ends: closes the dialog on success, else shows the error and a Close button."""
        if err is None:
            self.accept()
            return
        self.measuring = None
        self.title.setText(f"Not measured: {err}")
        self.live.setText("")
        self.btn_go.setText("Close")
        self.btn_go.setEnabled(True)
        self.btn_cancel.setVisible(False)


class OperateScreen(QtWidgets.QWidget):
    def __init__(self, win: "MainWindow"):
        """Builds the Operate screen: Servo card (setpoint, controller, Start), Targets card with Measure, plots."""
        super().__init__()
        self.win = win
        self.running = False
        self.ended_at = 0.0          # when the last run here ended (time.monotonic)
        self.buf = collections.deque(maxlen=4000)   # (t, setpoint, distance, LinMot, speed command)
        self.session_file, self.last = None, None
        self.warn_text = None
        self.measure, self.measure_dlg, self.measure_result = None, None, None
        self.measure_timer = QtCore.QTimer(self)
        self.measure_timer.timeout.connect(self._measure_tick)
        h = screen(self)
        scroll, lv = left_column(320)

        c, cl = card("Servo")
        form = QtWidgets.QFormLayout()
        self.sp = dspin(300, 1000, 700, 5, 0)
        self.sp.setToolTip("Setpoint 300-1000 mm; a change while running is sent at once")
        self.sp.valueChanged.connect(self._setpoint_changed)
        form.addRow("Desired distance [mm]", self.sp)
        cl.addLayout(form)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(4)
        self.combo = QtWidgets.QComboBox()
        self.combo.setToolTip("The controller list in the control node; a choice is sent at once, also while running")
        self.combo.activated.connect(lambda i: win.select(self.combo.itemData(i)))
        row.addWidget(self.combo, 1)
        row.addWidget(button("Edit", "Change the selected controller (only while stopped)", self.edit))
        cl.addLayout(row)
        self.btn = button("▶  Start", slot=self.start_stop, kind="primary", height=40)
        cl.addWidget(self.btn)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(button("Add", "Add a controller to the list (only while stopped)", self.add))
        row.addWidget(button("Delete", "Remove the selected controller (only while stopped)", self.delete))
        row.addStretch(1)
        row.addWidget(button("Return to start", "Drive the LinMot back to 0 mm (open loop, -100 mm/s)", self.home))
        cl.addLayout(row)
        self.banner = Banner()
        cl.addWidget(self.banner)
        lv.addWidget(c)

        c, cl = card("Targets", fold=True)
        g = QtWidgets.QGridLayout()
        g.setHorizontalSpacing(8)
        g.setVerticalSpacing(3)
        for j, head in enumerate(("target", "limit", "value")):
            g.addWidget(muted(head), 0, j, Qt.AlignRight if j else Qt.AlignLeft)
        self.values = {}
        tk = {t["key"]: t for t in pm.TARGETS}
        for i, (k, name, how) in enumerate(TARGET_ROWS, start=1):
            a, lm, v = QtWidgets.QLabel(name), muted(pm.limit_text(tk[k])), QtWidgets.QLabel("–")
            v.setStyleSheet("font-weight: 600;")
            v.setTextFormat(Qt.RichText)
            lm.setWordWrap(False)
            for wdg in (a, lm, v):
                wdg.setToolTip(f"{tk[k]['tip']}. Here: {how}")
                wdg.setMinimumHeight(wdg.fontMetrics().height() + 4)
            g.addWidget(a, i, 0)
            g.addWidget(lm, i, 1, Qt.AlignRight)
            g.addWidget(v, i, 2, Qt.AlignRight)
            self.values[k] = v
        g.setColumnStretch(2, 1)
        cl.addLayout(g)
        self.measured = muted()
        cl.addWidget(self.measured)
        self.btn_measure = button("Measure", "Measure the selected controller: place the target, then the servo "
                                  "holds 50 mm short of the target for 13 s and steps 50 mm closer and back (about 20 s)",
                                  self.measure_clicked, "primary", 34)
        cl.addWidget(self.btn_measure)
        lv.addWidget(c)
        lv.addStretch(1)
        h.addWidget(scroll)

        right, rl = panel()
        self.plots = QtWidgets.QSplitter(Qt.Vertical)
        self.pd = plot("distance [mm]")
        self.pu = plot("speed command [mm/s]", "t [s] (control node time)")
        self.pu.setYRange(-1.1 * MAX_SPEED_MM_S, 1.1 * MAX_SPEED_MM_S)
        self.pu.getAxis("left").setTicks([[(v, str(v)) for v in (-int(MAX_SPEED_MM_S), 0, int(MAX_SPEED_MM_S))]])
        self.pu.setXLink(self.pd)
        for p in (self.pd, self.pu):
            self.plots.addWidget(p)
        self.plots.setSizes([500, 220])
        legend(self.pd)
        self.curves = {"r": self.pd.plot([], [], pen=pg.mkPen("#111827", width=1.4, style=Qt.DashLine),
                                         name="desired"),
                       "y": self.pd.plot([], [], pen=pg.mkPen(ACCENT, width=1.6), name="actual"),
                       "u": self.pu.plot([], [], pen=pg.mkPen("#6b7280", width=1.2))}
        self.pu.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#9ca3af", width=1)))
        rl.addWidget(self.plots)
        h.addWidget(right, 1)
        win.setups_changed.connect(self.refresh)
        win.meas.changed.connect(self.show_targets)
        self.show_targets()

    # ---------------------------------------------------------------- controller list
    def refresh(self):
        """Fills the controller dropdown from the control node's list and updates the targets."""
        w = self.win
        fill_setup_combo(self.combo, w.fw_setups, (w.fw_gains or {}).get("id"))
        self.combo.setToolTip(setup_tip(w.fw_gains) if w.fw_gains else "")
        self.show_targets()

    def edit(self):
        """Edit button: opens the settings dialog for the selected controller and writes the changes to the node."""
        w = self.win
        if not w.list_ready("Edit") or not w.fw_gains:
            return False
        d = SetupDialog(w, w.fw_gains, f"Edit controller {w.fw_gains['id']}", own_id=w.fw_gains["id"])
        if d.exec() != QtWidgets.QDialog.Accepted:
            return False
        w.worker.request("write_setup", w.fw_gains["id"], d.setup(), False)
        return True

    def add(self):
        """Add button: opens the settings dialog and writes a new controller into the first free slot."""
        w = self.win
        if not w.list_ready("Add"):
            return False
        free = w.free_slot()
        if free is None:
            w.message("warn", f"Add: the list is full ({CTRL_SLOTS}); delete one first")
            return False
        d = SetupDialog(w, w.fw_gains or {"kalman": True, "smith": True, "Kp": 4.0}, f"Add controller {free}")
        if d.exec() != QtWidgets.QDialog.Accepted:
            return False
        w.worker.request("write_setup", free, d.setup(), True)
        return True

    def delete(self, confirm=True):
        """Delete button: after a confirmation, removes the selected controller from the control node's list."""
        w = self.win
        if not w.list_ready("Delete") or not w.fw_gains:
            return False
        if confirm and QtWidgets.QMessageBox.question(
                self, "Delete controller", f"Delete controller {setup_name(w.fw_gains)}?") != QtWidgets.QMessageBox.Yes:
            return False
        w.worker.request("delete_setup", w.fw_gains["id"])
        return True

    def home(self):
        """Return to start button: drives the LinMot back to 0 mm (open loop), only while stopped."""
        if self.running or not self.win.connected_port or self.win.worker.busy:
            self.win.message("warn", "Return to start: stop first")
            return False
        self.win.worker.request("home")
        return True

    # ---------------------------------------------------------------- running
    def start_stop(self):
        """Start/Stop button: stops a running servo, or checks it may start and starts a run with a new CSV log."""
        w = self.win
        if self.running:
            w.worker.end_run.set()
            self.btn.setText("Stopping…")
            return True
        reasons = w.start_reasons()
        if reasons:
            self.banner.show_text("Cannot start: " + "; ".join(reasons), "error")
            return False
        now = datetime.datetime.now()
        self.session_file = str(w.data / "operate" / now.date().isoformat() / f"session-{now:%H-%M-%S}.csv")
        self.running, self.warn_text = True, None
        self.banner.show_text("")
        self.buf.clear()
        self.btn.setText("■  Stop")
        restyle(self.btn, "danger")
        w.worker.request("operate", float(self.sp.value()), self.session_file)
        w.message("info", f"Started at {self.sp.value():.0f} mm")
        return True

    def follow_node(self, st):
        """Started on the control node (USER button): run here too, at the node's setpoint, so the plot and the
        log follow it and Stop works from the PC."""
        w = self.win
        if (st.get("state") != STATE_RUNNING or w.busy() or w.worker.busy
                or time.monotonic() - self.ended_at < 1.0):      # the node may still report our own last run
            return
        sp = st.get("setpoint_mm")
        if sp:
            self.sp.blockSignals(True)
            self.sp.setValue(float(sp))
            self.sp.blockSignals(False)
        w.set_mode("operate")
        if self.start_stop():
            w.message("info", "Started on the control node")

    def _setpoint_changed(self, v):
        """Sends a new setpoint to the running servo at once."""
        if self.running:
            self.win.worker.op_cmds.put(("setpoint", float(v)))

    def done(self, res):
        """Called when a run ends: resets the Start button, reports the log file and warnings, finishes a Measure."""
        self.running, self.ended_at = False, time.monotonic()
        self.btn.setText("▶  Start")
        restyle(self.btn, "primary")
        warn = "; ".join(res["warnings"])
        self.win.message("error" if warn else "info", f"{res['ended'].capitalize()}; {res['rows']} samples in "
                         f"{res['file'].replace(chr(92), '/').split('/')[-1]}" + (f"; {warn}" if warn else ""))
        if warn:
            self.banner.show_text(warn, "error")
        self.last = res
        if self.measure is not None:
            self._measure_done(res)

    def on_samples(self, rows):
        """Adds new samples to the buffer and plots the last 30 s of desired and actual distance and speed command."""
        if not self.running:
            return
        self.buf.extend(rows)
        a = np.array(self.buf, dtype=float)
        t = a[:, 0]
        m = t >= t[-1] - 30.0
        self.curves["r"].setData(t[m], a[m, 1])
        self.curves["y"].setData(t[m], a[m, 2], connect="finite")
        self.curves["u"].setData(t[m], a[m, 4])
        self.pd.setXRange(max(t[-1] - 30.0, t[0]), t[-1] + 0.5, padding=0)

    def show_warning(self):
        """The most severe active error as the banner; no curve / no zero only when Start is refused."""
        st = self.win.live_status
        if not self.win.connected_port or not st:
            return
        err = (st.get("errors") or 0) & ~ERR_SETUP
        text, kind = "", "ok"
        for sev, k in ((SEV_BLOCK, "error"), (SEV_HOLD, "warn")):
            bit = next((b for b, e in ERRORS.items() if err & b and e[1] == sev), None)
            if bit is not None:
                text, kind = f"{ERRORS[bit][0]}. {ERRORS[bit][2]}", k
                break
        if text != self.warn_text:
            self.warn_text = text
            if text:
                self.win.message("error" if kind == "error" else "warn", text)
            self.banner.show_text(text, kind)

    # ---------------------------------------------------------------- Measure
    def show_targets(self):
        """Shows the selected controller's target values with ✓/✗ and when it was measured."""
        w = self.win
        r = w.meas.results(w.fw_gains)
        for t in pm.TARGETS:
            self.values[t["key"]].setText(rated(t, pm.target_value(t, r)))
        m = w.meas.get(w.fw_gains)
        if m is None:
            self.measured.setText("Not measured: P4 and P6 from the model" if w.fw_gains else "No controller")
        else:
            n = sum(1 for t in pm.TARGETS if pm.passes(t, pm.target_value(t, r)) is False)
            self.measured.setText(f"Measured {m['when'].replace('T', ' ')} · " +
                                  ("all targets met" if n == 0 else f"{n} not met"))

    def measure_clicked(self):
        """Measure button: checks the servo may start, then opens the Measure dialog."""
        reasons = self.win.start_reasons() + (["stop the servo first"] if self.running else [])
        if reasons:
            self.banner.show_text("Cannot measure: " + "; ".join(reasons), "error")
            self.win.message("warn", "Cannot measure: " + "; ".join(reasons))
            return False
        self.measure_dlg = MeasureDialog(self)
        self.measure_dlg.exec()
        self.measure_dlg = None
        return True

    def measure_start(self, p4_only=False):
        """Starts Measure (or P4 only, with the target rig) at the plan's first setpoint, and its 100 ms timer."""
        rig = self.win.target_rig_port()        # the second rig's serial port (P4), or None if there is none
        if p4_only and not rig:
            return False
        # the timed plan: [(time from start, setpoint / ("target", speed) / None = stop), ...] (measure_plan)
        plan = measure_plan(self.win.target_home_mm(), target_rig=bool(rig), p4_only=p4_only)
        if rig:                                 # P4: a second rig moves the target; opened once the run is going
            # 0.5 s after the start, tell the worker to connect to the second rig (the worker clears its command
            # queue when a run starts, so this must come after the start, not before)
            plan.insert(1, (0.5, ("target_open", rig)))
        self.sp.setValue(plan[0][1])            # the first setpoint (plan[0] = first entry, [1] = its "what")
        if not self.start_stop():               # start our servo running; refused -> no Measure
            return False
        # what _measure_tick needs: start time, index of the next plan entry, the controller being measured
        self.measure = {"t0": time.monotonic(), "next": 1, "error": None, "setup": dict(self.win.fw_gains or {}),
                        "plan": plan, "p4_only": p4_only}
        self.measure_result = None
        self.measure_timer.start(100)           # call _measure_tick every 100 ms
        return True

    def _measure_tick(self):
        """Every 100 ms: sends the plan's next setpoint or target-rig command when due; stops the servo at the end."""
        if self.measure is None or not self.running:
            self.measure_timer.stop()
            return
        i, plan = self.measure["next"], self.measure["plan"]    # i: the next plan entry not done yet
        # is that entry due? (seconds since the start >= its time plan[i][0])
        if i < len(plan) and time.monotonic() - self.measure["t0"] >= plan[i][0]:
            self.measure["next"] += 1
            if plan[i][1] is None:              # None: the plan is over
                self.measure_timer.stop()
                self.start_stop()               # stop the run; done() then evaluates the targets
            elif isinstance(plan[i][1], tuple):  # ("target_open", port) or ("target", speed): for the second rig
                self.win.worker.op_cmds.put(plan[i][1])     # into the worker's queue (worker._operate sends it)
            else:                               # a number: our new setpoint; the setpoint box passes it to the
                self.sp.setValue(plan[i][1])    # worker as ("setpoint", value) (_setpoint_changed)

    def measure_cancel(self):
        """Marks Measure as cancelled and stops the servo."""
        if self.measure is not None:
            self.measure["error"] = "cancelled"
            self.measure_timer.stop()
            if self.running:
                self.start_stop()

    def measure_progress(self):
        """(seconds done, seconds in all), or None."""
        if self.measure is None:
            return None
        end = self.measure["plan"][-1][0]
        return min(time.monotonic() - self.measure["t0"], end), end

    def _measure_done(self, res):
        """Evaluates the ended Measure: stores it (or the P4 run) if it ran to the end cleanly; tells the dialog."""
        ms, self.measure = self.measure, None
        self.measure_timer.stop()
        err = ms["error"] or ("; ".join(res["warnings"]) or None)
        if err is None and ms["next"] < len(ms["plan"]):
            err = "the servo stopped before the end"
        if err is None and not ms["setup"]:
            err = "no controller selected"
        if err is None and ms.get("p4_only"):
            self.win.meas.add_p4(ms["setup"], list(self.buf), self.win.connected_port, res.get("target"))
        elif err is None:
            self.win.meas.add(ms["setup"], list(self.buf), self.win.connected_port, res.get("target"))
        self.measure_result = err or "ok"
        if self.measure_dlg is not None:
            self.measure_dlg.ended(err)

    def api_state(self):
        """The Operate screen's state for the API (op_state): running, banner, targets, Measure progress, log file."""
        return {"running": self.running, "banner": self.warn_text or "", "measured": self.measured.text(),
                "results": self.win.meas.results(self.win.fw_gains), "gains": self.win.fw_gains,
                "measuring": self.measure_progress(), "measure_result": self.measure_result,
                "samples": len(self.buf), "file": self.session_file, "last": self.last,
                "linmot_mm": self.win.live_status.get("linmot_mm"), "log": self.win.log[-10:]}
