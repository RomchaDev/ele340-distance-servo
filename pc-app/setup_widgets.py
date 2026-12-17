"""Widgets for the controller list in the control node: the settings form, the Edit/Add dialog, the dropdown."""

from PySide6 import QtWidgets
from PySide6.QtCore import Qt, Signal

from measurements import TF_DEFAULT
from servo_link import setup_name, setup_tip
from ui import DIALOG_STYLE, dspin, muted


class SetupForm(QtWidgets.QWidget):
    changed = Signal()

    def __init__(self, setup=None):
        """Builds the form: Kalman and Smith checkboxes, Kp, Ti, Td, Tf and σA; emits changed on any edit."""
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
                             (self.sig, "σA [mm/s²]", "how suddenly the target may move: larger follows faster but "
                                                      "jitters more")):
            w.setToolTip(tip)
            form.addRow(name, w)
            w.valueChanged.connect(self.changed)
        self.tf_label, self.sig_label = form.labelForField(self.tf), form.labelForField(self.sig)
        for b in (self.kalman, self.smith):
            b.toggled.connect(self.changed)
        self.kalman.toggled.connect(self._parts)
        if setup:
            self.set_setup(setup)
        self._parts()

    def _parts(self, *_):
        """Shows σA with the Kalman filter on, and Tf with it off."""
        k = self.kalman.isChecked()
        for w in (self.sig, self.sig_label):
            w.setVisible(k)
        for w in (self.tf, self.tf_label):
            w.setVisible(not k)

    def set_setup(self, s):
        """Puts a controller's settings into the form without emitting changed."""
        widgets = (self.kalman, self.smith, self.kp, self.ti, self.td, self.tf, self.sig)
        for w in widgets:
            w.blockSignals(True)
        self.kalman.setChecked(bool(s.get("kalman")))
        self.smith.setChecked(bool(s.get("smith")))
        self.kp.setValue(s.get("Kp", 4.0))
        self.ti.setValue(s.get("Ti", 0.0))
        self.td.setValue(1000.0 * s.get("Td", 0.0))
        self.tf.setValue(1000.0 * (s.get("Tf") or TF_DEFAULT))
        self.sig.setValue(s.get("sigma_a") or 300.0)
        for w in widgets:
            w.blockSignals(False)
        self._parts()

    def setup(self):
        """The form's settings as a controller dict (Td and Tf in seconds)."""
        return {"kalman": self.kalman.isChecked(), "smith": self.smith.isChecked(), "Kp": float(self.kp.value()),
                "Ti": float(self.ti.value()), "Td": self.td.value() / 1000.0, "Tf": self.tf.value() / 1000.0,
                "sigma_a": float(self.sig.value())}


def why_not_saved(win, setup, own_id=None):
    """Why these settings cannot be written now ("" if they can): not connected, running, or a repeat."""
    dup = win.duplicate_of(setup, own_id)
    return ("The control node is not connected." if not win.connected_port else
            "Stop the servo to change the list." if win.operate.running else
            f"Same settings as controller {dup}." if dup else "")


class SetupDialog(QtWidgets.QDialog):
    """Edit (own_id: the controller edited) or Add; OK returns the settings in setup()."""

    def __init__(self, win, setup, title, own_id=None):
        """Builds the dialog: the settings form, a note on why it cannot be saved, Cancel and OK."""
        super().__init__(win)
        self.win, self.own_id = win, own_id
        self.setWindowTitle(title)
        self.setStyleSheet(DIALOG_STYLE)
        self.setMinimumWidth(360)
        v = QtWidgets.QVBoxLayout(self)
        v.setSpacing(10)
        self.form = SetupForm(setup)
        v.addWidget(self.form)
        self.note = muted()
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
        self.form.changed.connect(self._check)
        self.form.kalman.toggled.connect(lambda *_: self.adjustSize())
        self._check()

    def _check(self):
        """Enables OK only if the settings can be saved, else shows why."""
        why = why_not_saved(self.win, self.form.setup(), self.own_id)
        self.ok.setEnabled(not why)
        self.note.setText(why)
        self.note.setVisible(bool(why))

    def setup(self):
        """The settings in the form."""
        return self.form.setup()


def fill_setup_combo(combo, setups, selected):
    """Fills a dropdown with the list's used controllers (tooltips with their settings) and selects one."""
    combo.blockSignals(True)
    combo.clear()
    for x in setups:
        if x["used"]:
            combo.addItem(setup_name(x), x["id"])
            combo.setItemData(combo.count() - 1, setup_tip(x), Qt.ToolTipRole)
    combo.setCurrentIndex(max(0, combo.findData(selected)))
    combo.blockSignals(False)
