"""Compare screen: the selected controller's settings, Measure, and the stored measurements side by side (targets
table, step responses). Ticked measurements are shown."""

import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCore import Qt

import pid_metrics as pm
from measurements import TARGET_ROWS, same_setup, setup_key
from servo_link import CTRL_SLOTS, MAX_SPEED_MM_S, setup_name, setup_tip
from setup_widgets import SetupForm, fill_setup_combo, why_not_saved
from ui import COLOURS, DANGER, MUTED, OK, button, card, fold_button, left_column, legend, muted, panel, plot, screen

from typing import TYPE_CHECKING

if TYPE_CHECKING:                   # for the editor only: lets Ctrl+click follow self.win
    from pid_app import MainWindow

STEP_VIEW_S = (12.5, 21.0)      # the two steps of Measure


class CompareScreen(QtWidgets.QWidget):
    def __init__(self, win: "MainWindow"):
        """Builds the Compare screen: controller card (settings form, Measure), measurement list, plots and table."""
        super().__init__()
        self.win = win
        self.hidden = set()             # setup keys of unticked measurements
        self.form_id = None             # the controller the form was loaded from
        self.loaded = None              # its settings when loaded
        h = screen(self)
        scroll, lv = left_column(340)
        self.scroll = scroll

        c, cl = card("Controller")
        self.combo = QtWidgets.QComboBox()
        self.combo.setToolTip("The controller list in the control node; a choice is sent at once")
        self.combo.activated.connect(lambda i: win.select(self.combo.itemData(i)))
        cl.addWidget(self.combo)
        settings = QtWidgets.QWidget()
        sv = QtWidgets.QVBoxLayout(settings)
        sv.setContentsMargins(0, 0, 0, 0)
        self.form = SetupForm()
        self.form.changed.connect(self._update)
        sv.addWidget(self.form)
        row = QtWidgets.QHBoxLayout()
        self.btn_save = button("Save", "Write these settings into the selected controller (only while stopped)",
                               self._save)
        self.btn_new = button("Save as new", "Add these settings to the list as a new controller and select it",
                              self._save_new)
        self.btn_revert = button("Revert", "Back to the settings in the control node", lambda: self._load(True))
        for b in (self.btn_save, self.btn_new, self.btn_revert):
            row.addWidget(b)
        sv.addLayout(row)
        self.note = muted()
        sv.addWidget(self.note)
        cl.addWidget(fold_button("Settings", settings))
        cl.addWidget(settings)
        self.btn_measure = button("Measure", "Measure the selected controller: place the target, then the servo "
                                  "holds 50 mm short of the target for 13 s and steps 50 mm closer and back (about 20 s)",
                                  lambda: win.operate.measure_clicked(), "primary", 34)
        cl.addWidget(self.btn_measure)
        self.progress = muted()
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
        self.btn_clear = button("Clear", "Delete all stored measurements", self.clear)
        row.addWidget(self.btn_clear)
        cl.addLayout(row)
        cl.addWidget(box)
        lv.addWidget(c)
        lv.addStretch(1)
        h.addWidget(scroll)

        right, rl = panel()
        self.split = QtWidgets.QSplitter(Qt.Vertical)
        self.pd = plot("distance [mm]")
        self.pd.setToolTip("Distance from the own travel (fixed target: exact, without the sensor's noise and steps)")
        self.pu = plot("speed [mm/s]", "t [s] from the start of Measure")
        self.pu.setYRange(-1.1 * MAX_SPEED_MM_S, 1.1 * MAX_SPEED_MM_S)
        self.pu.getAxis("left").setTicks([[(v, str(v)) for v in (-int(MAX_SPEED_MM_S), 0, int(MAX_SPEED_MM_S))]])
        self.pu.setMouseEnabled(y=False)
        self.pu.setXLink(self.pd)
        self.legend = legend(self.pd)
        self.table = QtWidgets.QTableWidget()
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.table.setFocusPolicy(Qt.NoFocus)
        self.table.verticalHeader().setDefaultSectionSize(self.table.fontMetrics().height() + 8)
        for w in (self.pd, self.pu, self.table):
            self.split.addWidget(w)
        self.split.setSizes([280, 170, 330])
        rl.addWidget(self.split)
        h.addWidget(right, 1)

        win.setups_changed.connect(self.refresh_list)
        win.meas.changed.connect(self.redraw)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._update)
        self.timer.start(250)
        self.redraw()

    def showEvent(self, e):
        """Scrolls the left column back to the top each time the screen is shown."""
        super().showEvent(e)
        self.scroll.verticalScrollBar().setValue(0)

    # ---------------------------------------------------------------- the selected controller
    def refresh_list(self):
        """Refills the controller dropdown, reloads the form and redraws when the controller list changes."""
        w = self.win
        fill_setup_combo(self.combo, w.fw_setups, (w.fw_gains or {}).get("id"))
        self._load()
        self.redraw()                   # the names show the ids in the list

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
        """True if the form holds edits not yet saved to the controller it was loaded from."""
        return self.loaded is not None and not same_setup(self.form.setup(), self.loaded)

    def _update(self):
        """Enables Save, Save as new, Revert and Measure; shows the unsaved-changes note and the Measure progress."""
        w = self.win
        busy = w.operate.running or w.operate.measure is not None
        s = self.form.setup()
        why_save = why_not_saved(w, s, self.form_id)
        why_new = why_not_saved(w, s) or ("" if w.free_slot() else f"The list is full ({CTRL_SLOTS}).")
        d = self.dirty()
        self.btn_save.setEnabled(d and not why_save)
        self.btn_new.setEnabled(not why_new)
        self.btn_new.setToolTip(why_new or "Add these settings to the list as a new controller and select it")
        self.btn_revert.setEnabled(d)
        self.combo.setEnabled(w.operate.measure is None)
        self.note.setText(why_save if d and why_save else "Unsaved changes: Save, or Save as new to keep both" if d
                          else "")
        self.note.setVisible(bool(self.note.text()))
        p = w.operate.measure_progress()
        self.progress.setText(f"Measuring {setup_name(w.fw_gains)}… {p[0]:.0f} of {p[1]:.0f} s"
                              if p and w.fw_gains else "")
        self.progress.setVisible(bool(self.progress.text()))
        self.btn_measure.setEnabled(not busy)

    def _save(self):
        """Save button: writes the form's settings into the selected controller in the control node."""
        if self.form_id and self.win.list_ready("Save"):
            self.win.worker.request("write_setup", self.form_id, self.form.setup(), False)

    def _save_new(self):
        """Save as new button: writes the form's settings into the first free slot and selects it."""
        free = self.win.free_slot()
        if free and self.win.list_ready("Save as new"):
            self.form_id = free             # selected next; its settings are the form's
            self.win.worker.request("write_setup", free, self.form.setup(), True)

    # ---------------------------------------------------------------- measurements
    def entries(self):
        """[(key, label, colour, measurement)]: the list's ids first, then measurements of removed controllers."""
        listed = {setup_key(x): x for x in self.win.fw_setups if x["used"]}
        out = []
        for i, (key, m) in enumerate(sorted(self.win.meas.items.items())):
            x = listed.get(key)
            label = setup_name(x) if x else setup_name(m["setup"]) + " (not in the list)"
            colour = COLOURS[(x["id"] - 1) % len(COLOURS)] if x else COLOURS[CTRL_SLOTS + i % (len(COLOURS) - CTRL_SLOTS)]
            out.append((x["id"] if x else 99, key, label, colour, m))
        return [e[1:] for e in sorted(out, key=lambda e: e[0])]

    def clear(self):
        """Clear button: after a confirmation, deletes all stored measurements."""
        if QtWidgets.QMessageBox.question(self, "Clear", "Delete all stored measurements?") == \
                QtWidgets.QMessageBox.Yes:
            self.win.meas.clear()

    def show_measurement(self, key, on):
        """Shows or hides a measurement by list id or measurement key (API compare_show); raises if there is none."""
        keys = {k: k for k in self.win.meas.items}
        keys.update({str(x["id"]): setup_key(x) for x in self.win.fw_setups if x["used"]})
        if str(key) not in keys or keys[str(key)] not in self.win.meas.items:
            raise ValueError(f"no measurement of {key}")
        (self.hidden.discard if on else self.hidden.add)(keys[str(key)])
        self.redraw()
        return True

    def _ticked(self, item):
        """Shows or hides a measurement in the chart and table when its tick changes."""
        key = item.data(Qt.UserRole)
        (self.hidden.discard if item.checkState() == Qt.Checked else self.hidden.add)(key)
        self._draw([e for e in self.entries() if e[0] not in self.hidden])

    def redraw(self):
        """Rebuilds the measurement list with ticks and colours, then redraws the chart and table."""
        entries = self.entries()
        self.list.blockSignals(True)
        self.list.clear()
        for key, label, colour, m in entries:
            it = QtWidgets.QListWidgetItem(f"{label}  ·  {m['when'][5:].replace('T', ' ')}" +
                                           ("  (simulator)" if m["source"] == "Simulator" else ""))
            it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
            it.setCheckState(Qt.Unchecked if key in self.hidden else Qt.Checked)
            it.setForeground(QtGui.QColor(colour))
            it.setToolTip(setup_tip(m["setup"]))
            it.setData(Qt.UserRole, key)
            self.list.addItem(it)
        self.list.blockSignals(False)
        n = self.list.count()
        self.list.setVisible(n > 0)
        self.empty.setVisible(n == 0)
        self.btn_clear.setEnabled(n > 0)
        if n:
            self.list.setFixedHeight(sum(self.list.sizeHintForRow(i) for i in range(n)) + 2 * self.list.frameWidth() + 2)
        self._draw([e for e in entries if e[0] not in self.hidden])

    def _draw(self, shown):
        """Draws the shown measurements' distance and speed over the two Measure steps, then fills the table."""
        for p in (self.pd, self.pu):
            p.clear()
        self.legend.clear()
        self.legend.setVisible(bool(shown))
        if shown:
            m0 = shown[0][3]
            self.pd.plot(m0["t"], m0["r"], pen=pg.mkPen("#111827", width=1.2, style=Qt.DashLine), name="desired")
        for _, label, colour, m in shown:
            self.pd.plot(m["t"], m["d"], pen=pg.mkPen(colour, width=1.8), name=label)
            self.pu.plot(m["t"], m["u"], pen=pg.mkPen(colour, width=1.2))
        self.pu.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#9ca3af", width=1)))
        self.pd.setXRange(*STEP_VIEW_S, padding=0)
        self.pd.setYRange(435, 515, padding=0)
        self._fill_table(shown)

    def _fill_table(self, shown):
        """Fills the targets table: one column per shown measurement, values with ✓/✗ against the limits."""
        tk = {t["key"]: t for t in pm.TARGETS}
        self.table.clear()
        self.table.setRowCount(len(TARGET_ROWS))
        self.table.setColumnCount(2 + len(shown))
        self.table.setHorizontalHeaderLabels(["Target", "Limit"] + [e[1].replace(", ", "\n", 1) for e in shown])
        results = []
        for j, (_, label, colour, m) in enumerate(shown, start=2):
            hi = self.table.horizontalHeaderItem(j)
            hi.setForeground(QtGui.QColor(colour))
            hi.setToolTip(f"{setup_tip(m['setup'])}; measured {m['when'].replace('T', ' ')}")
            results.append(self.win.meas.results(m["setup"]))
        for i, (key, name, how) in enumerate(TARGET_ROWS):
            t = tk[key]
            cells = [QtWidgets.QTableWidgetItem(name), QtWidgets.QTableWidgetItem(pm.limit_text(t))]
            cells[1].setForeground(QtGui.QColor(MUTED))
            for r in results:
                v = pm.target_value(t, r)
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

    def api_state(self):
        """The Compare screen's state for the API: the form, unsaved edits, Save buttons and the measurements."""
        return {"selected": self.form_id, "form": self.form.setup(), "unsaved": self.dirty(),
                "save_enabled": self.btn_save.isEnabled(), "save_new_enabled": self.btn_new.isEnabled(),
                "note": self.note.text(),
                "measurements": [{"key": key, "name": label, "when": m["when"], "source": m["source"],
                                  "shown": key not in self.hidden, "results": self.win.meas.results(m["setup"])}
                                 for key, label, _, m in self.entries()]}
