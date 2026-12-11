"""Compare screen of pid_app: the selected controller's settings, Measure, and the measurements of the controllers
side by side (targets table, step responses). The latest measurement of each controller id is kept; rig
measurements are saved in data/compare/measurements.json, simulator ones only while the app runs."""

import datetime
import json
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCore import Qt, Signal

import pid_metrics as pm
from servo_link import CTRL_SLOTS, MAX_SPEED_MM_S, setup_name, setup_tip
from step_app import DANGER, MUTED, OK, RUN_COLOURS, SIMULATOR, muted

TF_DEFAULT = 0.05
SETUP_KEYS = ("kalman", "smith", "Kp", "Ti", "Td", "Tf", "sigma_a")
# The targets as Measure rates them: (key, name, how it is measured)
TARGET_ROWS = [("rise_s", "P1 rise time", "the slower of the two steps"),
               ("overshoot_mm", "P2 overshoot", "the larger of the two steps"),
               ("settle_s", "P3 settling", "the slower of the two steps"),
               ("lag30_mm", "P4 lag at 30 mm/s", "model: simulation of the gains in the firmware"),
               ("lag100_mm", "P4 lag at 100 mm/s", "model: simulation of the gains in the firmware"),
               ("sse_mm", "P5 steady error", "10 s at 500 mm, target still"),
               ("std_u_mm_s", "P5 speed jitter", "10 s at 500 mm, target still"),
               ("pm_deg", "P6 PM, design delay", "model: margins of the gains in the firmware"),
               ("pm_worst_deg", "P6 PM, largest delay", "model: margins of the gains in the firmware"),
               ("amp_peak", "P6 target amplification", "model: the gains in the firmware")]
STEP_VIEW_S = (12.5, 21.0)              # the two steps of the Measure sequence


def colour(cid):
    return RUN_COLOURS[(int(cid) - 1) % len(RUN_COLOURS)]


def same_setup(a, b):
    return bool(a) and bool(b) and all(
        (bool(a[k]) == bool(b[k])) if k in ("kalman", "smith") else abs(float(a[k]) - float(b[k])) < 1e-6
        for k in SETUP_KEYS)


def travel_distance(t, y, lin, K, hold=(3.0, 12.8)):
    """The distance from the own travel, d = D0 − K × LinMot: exact for a fixed target and free of the sensor's noise
    and steps; D0 from the reading over the hold at 500 mm."""
    w = (t >= hold[0]) & (t <= hold[1]) & np.isfinite(y)
    if w.sum() < 20:
        return y
    return float(np.median(y[w] + K * lin[w])) - K * lin


def now_hm():
    return datetime.datetime.now().strftime("%H:%M")


class SetupForm(QtWidgets.QWidget):
    """A controller's parts and gains (inline on Compare, and in the Operate dialogs)."""
    changed = Signal()

    def __init__(self, dspin, setup=None):
        super().__init__()
        form = QtWidgets.QFormLayout(self)
        form.setContentsMargins(0, 0, 0, 0)
        form.setHorizontalSpacing(14)
        self.kalman = QtWidgets.QCheckBox("Kalman filter")
        self.kalman.setToolTip("On the Kalman estimate of distance and target speed, with the target's speed fed "
                               "forward and the setpoint profile; off: on the reading through the low-pass Tf")
        self.smith = QtWidgets.QCheckBox("Smith predictor")
        self.smith.setToolTip("Takes out the own travel the reading does not show yet (dead time ~70 ms)")
        form.addRow("Parts", self.kalman)
        form.addRow("", self.smith)
        self.kp = dspin(0.0, 50.0, 4.0, 0.1, 3)
        self.ti = dspin(0.0, 10.0, 0.0, 0.01, 3)
        self.td = dspin(0.0, 500.0, 0.0, 1.0, 1)
        self.tf = dspin(0.0, 500.0, 1000.0 * TF_DEFAULT, 1.0, 0)
        self.sig = dspin(10.0, 5000.0, 300.0, 50.0, 0)
        for w, name, tip in ((self.kp, "Kp [1/s]", "proportional gain"), (self.ti, "Ti [s]", "integral time; 0 = no I"),
                             (self.td, "Td [ms]", "derivative time; 0 = no D"),
                             (self.tf, "Tf [ms]", "low-pass of the reading"),
                             (self.sig, "σA [mm/s²]", "Kalman: how suddenly the hand may move; larger follows faster "
                                                      "but jitters more")):
            w.setToolTip(tip)
            form.addRow(name, w)
            w.valueChanged.connect(self.changed)
        self.tf_label, self.sig_label = form.labelForField(self.tf), form.labelForField(self.sig)
        for b in (self.kalman, self.smith):
            b.toggled.connect(self.changed)
        self.kalman.toggled.connect(self._parts_changed)
        if setup:
            self.set_setup(setup)
        self._parts_changed()

    def _parts_changed(self, *_):
        kalman = self.kalman.isChecked()
        for w in (self.sig, self.sig_label):
            w.setVisible(kalman)
        for w in (self.tf, self.tf_label):
            w.setVisible(not kalman)

    def _widgets(self):
        return (self.kalman, self.smith, self.kp, self.ti, self.td, self.tf, self.sig)

    def set_setup(self, s):
        for w in self._widgets():
            w.blockSignals(True)
        self.kalman.setChecked(bool(s.get("kalman")))
        self.smith.setChecked(bool(s.get("smith")))
        self.kp.setValue(s.get("Kp", 4.0))
        self.ti.setValue(s.get("Ti", 0.0))
        self.td.setValue(1000.0 * s.get("Td", 0.0))
        self.tf.setValue(1000.0 * (s.get("Tf") or TF_DEFAULT))
        self.sig.setValue(s.get("sigma_a") or 300.0)
        for w in self._widgets():
            w.blockSignals(False)
        self._parts_changed()

    def setup(self):
        return {"kalman": self.kalman.isChecked(), "smith": self.smith.isChecked(), "Kp": float(self.kp.value()),
                "Ti": float(self.ti.value()), "Td": self.td.value() / 1000.0, "Tf": self.tf.value() / 1000.0,
                "sigma_a": float(self.sig.value())}


def fold_button(text, target, open_=True):
    """A ▾/▸ header that shows or hides `target`."""
    b = QtWidgets.QToolButton()
    b.setObjectName("fold")
    b.setCheckable(True)

    def show(on):
        b.setText(("▾ " if on else "▸ ") + text)
        target.setVisible(on)
    b.toggled.connect(show)
    b.setChecked(open_)
    show(open_)
    return b


class CompareScreen(QtWidgets.QWidget):
    def __init__(self, win, card, dspin, save_path):
        super().__init__()
        self.win = win
        self.setObjectName("root")
        self.save_path = Path(save_path)
        self.meas = {}                      # controller id -> its latest measurement (add_measurement)
        self.form_id = None                 # the controller the form was loaded from
        self.loaded = None                  # its settings in the firmware when loaded
        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(6, 6, 6, 6)
        h.setSpacing(6)

        left = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.setSpacing(6)
        c, cl = card("Controller")
        self.combo = QtWidgets.QComboBox()
        self.combo.setToolTip("The controller list in the control node; a choice is sent at once")
        self.combo.activated.connect(lambda i: self.win._op_select(self.combo.itemData(i)))
        cl.addWidget(self.combo)
        self.form = SetupForm(dspin)
        self.form.changed.connect(self._update)
        settings = QtWidgets.QWidget()
        sv = QtWidgets.QVBoxLayout(settings)
        sv.setContentsMargins(0, 0, 0, 0)
        sv.addWidget(self.form)
        row = QtWidgets.QHBoxLayout()
        self.btn_save = QtWidgets.QPushButton("Save")
        self.btn_save.setToolTip("Write these settings into the selected controller (only while stopped)")
        self.btn_save.clicked.connect(self._save)
        self.btn_new = QtWidgets.QPushButton("Save as new")
        self.btn_new.setToolTip("Add these settings to the list as a new controller and select it")
        self.btn_new.clicked.connect(self._save_new)
        self.btn_revert = QtWidgets.QPushButton("Revert")
        self.btn_revert.setToolTip("Back to the settings in the firmware")
        self.btn_revert.clicked.connect(lambda: self._load(force=True))
        for b in (self.btn_save, self.btn_new, self.btn_revert):
            row.addWidget(b)
        sv.addLayout(row)
        self.note = muted("")
        sv.addWidget(self.note)
        cl.addWidget(fold_button("Settings", settings))
        cl.addWidget(settings)
        self.btn_measure = QtWidgets.QPushButton("Measure")
        self.btn_measure.setObjectName("primary")
        self.btn_measure.setMinimumHeight(34)
        self.btn_measure.setToolTip("Measure the selected controller: place the target, then the servo holds 500 mm "
                                    "for 10 s and steps to 450 mm and back (about 20 s)")
        self.btn_measure.clicked.connect(lambda: self.win._measure_clicked())
        cl.addWidget(self.btn_measure)
        self.progress = muted("")
        cl.addWidget(self.progress)
        lv.addWidget(c)

        c, cl = card("Measurements")
        box = QtWidgets.QWidget()
        bv = QtWidgets.QVBoxLayout(box)
        bv.setContentsMargins(0, 0, 0, 0)
        self.list = QtWidgets.QListWidget()
        self.list.setToolTip("Ticked: in the chart and the table. One per controller: measuring again replaces it")
        self.list.itemChanged.connect(self._ticked)
        self.list.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        bv.addWidget(self.list)
        self.empty = muted("None yet: Measure adds the selected controller")
        bv.addWidget(self.empty)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(fold_button("Shown in chart and table", box))
        row.addStretch(1)
        self.btn_clear = QtWidgets.QPushButton("Clear")
        self.btn_clear.setToolTip("Forget all measurements")
        self.btn_clear.clicked.connect(self.clear)
        row.addWidget(self.btn_clear)
        cl.addLayout(row)
        cl.addWidget(box)
        lv.addWidget(c)
        lv.addStretch(1)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(left)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setFixedWidth(340 + 14)
        scroll.setStyleSheet("QScrollArea { background: transparent; }")
        scroll.viewport().setAutoFillBackground(False)
        left.setFixedWidth(340)
        h.addWidget(scroll)
        self.scroll = scroll

        right = QtWidgets.QFrame()
        right.setObjectName("panel")
        rv = QtWidgets.QVBoxLayout(right)
        rv.setContentsMargins(6, 6, 6, 6)
        self.split = QtWidgets.QSplitter(Qt.Vertical)
        self.pd, self.pu = pg.PlotWidget(), pg.PlotWidget()
        for p, lab in ((self.pd, "distance [mm]"), (self.pu, "speed [mm/s]")):
            p.showGrid(x=True, y=True, alpha=0.15)
            p.setLabel("left", lab)
            p.getAxis("left").setWidth(52)
            self.split.addWidget(p)
        self.pd.setToolTip("Distance from the own travel (fixed target: exact, without the sensor's noise and steps)")
        self.pu.setLabel("bottom", "t [s] from the start of Measure")
        self.pu.setYRange(-1.1 * MAX_SPEED_MM_S, 1.1 * MAX_SPEED_MM_S)   # the firmware's speed limit
        self.pu.getAxis("left").setTicks([[(v, str(v)) for v in (-int(MAX_SPEED_MM_S), 0, int(MAX_SPEED_MM_S))]])
        self.pu.setMouseEnabled(y=False)
        self.pu.setXLink(self.pd)
        kw = dict(labelTextSize="8pt", brush=pg.mkBrush(255, 255, 255, 215), pen=pg.mkPen("#e3e7ee"))
        self.legend = self.pd.addLegend(offset=(-8, 8), **kw)
        self.table = QtWidgets.QTableWidget()
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.table.setFocusPolicy(Qt.NoFocus)
        self.table.verticalHeader().setDefaultSectionSize(self.table.fontMetrics().height() + 8)
        self.split.addWidget(self.table)
        self.split.setSizes([280, 170, 330])
        rv.addWidget(self.split)
        h.addWidget(right, 1)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._update)
        self.timer.start(250)
        self._load_file()
        self._redraw()

    # ---------------------------------------------------------------- the controller and its settings
    def showEvent(self, e):
        super().showEvent(e)
        self.scroll.verticalScrollBar().setValue(0)

    def refresh_list(self):
        """The list or the selection in the firmware changed."""
        self.combo.blockSignals(True)
        self.combo.clear()
        for x in self.win.fw_setups:
            if x["used"]:
                self.combo.addItem(setup_name(x), x["id"])
                self.combo.setItemData(self.combo.count() - 1, setup_tip(x), Qt.ToolTipRole)
        g = self.win.fw_gains
        self.combo.setCurrentIndex(max(0, self.combo.findData(g.get("id") if g else None)))
        self.combo.blockSignals(False)
        self._load()

    def _load(self, force=False):
        """The selected controller into the form, unless the form holds unsaved edits of that same controller."""
        g = self.win.fw_gains
        if not g:
            return
        if force or g["id"] != self.form_id or not self.dirty():
            self.form.set_setup(g)
        self.form_id, self.loaded = g["id"], dict(g)
        self._update()

    def dirty(self):
        return self.loaded is not None and not same_setup(self.form.setup(), self.loaded)

    def _update(self):
        w = self.win
        busy = w.op_running or w.measure is not None
        ready = bool(w.connected_port and w.fw_setups) and not busy
        d = self.dirty()
        self.btn_save.setEnabled(ready and d)
        self.btn_revert.setEnabled(d)
        self.btn_new.setEnabled(ready and any(not x["used"] for x in w.fw_setups))
        self.combo.setEnabled(w.measure is None)
        self.note.setText("Unsaved changes: Save, or Save as new to keep both" if d else
                          "Stop the servo to change the settings" if w.op_running else "")
        self.note.setVisible(bool(self.note.text()))
        p = w.measure_progress()
        self.progress.setText(f"Measuring {setup_name(w.fw_gains)}… {p[0]:.0f} of {p[1]:.0f} s"
                              if p and w.fw_gains else "")
        self.progress.setVisible(bool(self.progress.text()))
        self.btn_measure.setEnabled(not busy)

    def _save(self):
        if self.form_id and self.win._op_list_ready("Save"):
            self.win.link.request("write_setup", (self.form_id, self.form.setup(), False))

    def _save_new(self):
        free = [x["id"] for x in self.win.fw_setups if not x["used"]]
        if not free:
            self.win._message("warn", f"Save as new: the list is full ({CTRL_SLOTS}); delete one on Operate")
            return
        if self.win._op_list_ready("Save as new"):
            self.form_id = free[0]          # selected next; its settings are the form's
            self.win.link.request("write_setup", (free[0], self.form.setup(), True))

    # ---------------------------------------------------------------- measurements
    def add_measurement(self, setup, results, rows, source):
        """A finished Measure of controller setup["id"]; rows: (t, setpoint, distance, LinMot, speed command)."""
        a = np.asarray(rows, dtype=float)
        t = a[:, 0] - a[0, 0]
        d = travel_distance(t, a[:, 2], a[:, 3], self.win.model.K)
        k = slice(None, None, 2)                    # every 20 ms is enough for the chart
        self.meas[setup["id"]] = {
            "id": setup["id"], "name": setup_name(setup), "tip": setup_tip(setup), "setup": dict(setup),
            "when": now_hm(), "source": source, "results": results, "shown": True,
            "t": t[k].round(3).tolist(), "r": a[k, 1].tolist(), "d": np.round(d[k], 2).tolist(),
            "u": np.round(a[k, 4], 1).tolist()}
        self._save_file()
        self._redraw()

    def clear(self):
        self.meas.clear()
        self._save_file()
        self._redraw()

    def show_measurement(self, cid, on):
        if cid not in self.meas:
            raise ValueError(f"no measurement of controller {cid}")
        self.meas[cid]["shown"] = bool(on)
        self._save_file()
        self._redraw()
        return True

    def _ticked(self, item):
        cid = item.data(Qt.UserRole)
        if cid in self.meas:
            self.meas[cid]["shown"] = item.checkState() == Qt.Checked
            self._save_file()
            self._redraw(list_too=False)

    def _redraw(self, list_too=True):
        if list_too:
            self.list.blockSignals(True)
            self.list.clear()
            for cid, m in sorted(self.meas.items()):
                it = QtWidgets.QListWidgetItem(f"{m['name']}  ·  {m['when']}" +
                                               ("  (simulator)" if m["source"] == SIMULATOR else ""))
                it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
                it.setCheckState(Qt.Checked if m["shown"] else Qt.Unchecked)
                it.setForeground(QtGui.QColor(colour(cid)))
                it.setToolTip(m["tip"])
                it.setData(Qt.UserRole, cid)
                self.list.addItem(it)
            self.list.blockSignals(False)
            n = self.list.count()
            self.list.setVisible(n > 0)
            self.empty.setVisible(n == 0)
            self.btn_clear.setEnabled(n > 0)
            if n:
                self.list.setFixedHeight(sum(self.list.sizeHintForRow(i) for i in range(n)) +
                                         2 * self.list.frameWidth() + 2)
        shown = [m for _, m in sorted(self.meas.items()) if m["shown"]]
        for p in (self.pd, self.pu):
            p.clear()
        self.legend.clear()
        self.legend.setVisible(bool(shown))
        if shown:
            m0 = shown[0]
            self.pd.plot(m0["t"], m0["r"], pen=pg.mkPen("#111827", width=1.2, style=Qt.DashLine), name="desired")
        for m in shown:
            self.pd.plot(m["t"], m["d"], pen=pg.mkPen(colour(m["id"]), width=1.8), name=m["name"])
            self.pu.plot(m["t"], m["u"], pen=pg.mkPen(colour(m["id"]), width=1.2))
        self.pu.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#9ca3af", width=1)))
        self.pd.setXRange(*STEP_VIEW_S, padding=0)
        self.pd.setYRange(435, 515, padding=0)
        self._fill_table(shown)

    def _fill_table(self, shown):
        tk = {t["key"]: t for t in pm.TARGETS}
        self.table.clear()
        self.table.setRowCount(len(TARGET_ROWS))
        self.table.setColumnCount(2 + len(shown))
        self.table.setHorizontalHeaderLabels(["Target", "Limit"] + [m["name"].replace(", ", "\n", 1) for m in shown])
        for j, m in enumerate(shown, start=2):
            hi = self.table.horizontalHeaderItem(j)
            hi.setForeground(QtGui.QColor(colour(m["id"])))
            hi.setToolTip(f"{m['tip']}; measured {m['when']}")
        for i, (key, name, how) in enumerate(TARGET_ROWS):
            t = tk[key]
            cells = [QtWidgets.QTableWidgetItem(name), QtWidgets.QTableWidgetItem(pm.limit_text(t))]
            cells[1].setForeground(QtGui.QColor(MUTED))
            for m in shown:
                v = pm.target_value(t, m["results"])
                ok = pm.passes(t, v)
                it = QtWidgets.QTableWidgetItem(pm.fmt_target_value(t, v) +
                                                ("" if ok is None else ("  ✓" if ok else "  ✗")))
                it.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                if ok is not None:
                    it.setForeground(QtGui.QColor(OK if ok else DANGER))
                cells.append(it)
            for j, it in enumerate(cells):
                it.setToolTip(f"{t['tip']}. Here: {how}")
                self.table.setItem(i, j, it)
        hh = self.table.horizontalHeader()
        hh.setStretchLastSection(not shown)
        hh.setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        for j in range(2, 2 + len(shown)):
            hh.setSectionResizeMode(j, QtWidgets.QHeaderView.Stretch)

    # ---------------------------------------------------------------- file
    def _save_file(self):
        rig = [m for m in self.meas.values() if m["source"] != SIMULATOR]
        try:
            self.save_path.parent.mkdir(parents=True, exist_ok=True)
            self.save_path.write_text(json.dumps(rig), encoding="utf-8")
        except OSError as e:
            self.win._message("warn", f"Measurements not saved: {e}")

    def _load_file(self):
        try:
            for m in json.loads(self.save_path.read_text(encoding="utf-8")):
                self.meas[int(m["id"])] = m
        except (OSError, ValueError, KeyError):
            pass

    def api_state(self):
        return {"selected": self.form_id, "form": self.form.setup(), "unsaved": self.dirty(),
                "measurements": [{k: m[k] for k in ("id", "name", "when", "source", "shown", "results")}
                                 for _, m in sorted(self.meas.items())]}
