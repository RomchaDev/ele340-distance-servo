"""The errors window of pid_app: the firmware's error bits (servo_link.ERRORS) and the PC's own problems as one
list, opened from the State badge. Active entries first, then those that occurred since the last Clear."""

import datetime

from PySide6 import QtGui, QtWidgets
from PySide6.QtCore import Qt

from servo_link import ERR_SETUP, ERRORS, SEV_BLOCK, SEV_HOLD, SEV_WARN
from step_app import DANGER, MUTED, muted

WARN_COLOUR = "#ea580c"
SEV_TEXT = {SEV_BLOCK: "blocks running", SEV_HOLD: "holds the slider", SEV_WARN: "warning"}
# The PC's own problems: key -> (name, severity, what to do)
PC_ERRORS = {"pc:link": ("Connection to the control node lost", SEV_BLOCK,
                         "The serial link to the control node dropped: check the USB cable; the app reconnects by "
                         "itself.")}
BADGE_STYLE = {SEV_BLOCK: "QLabel#badge { background: #fca5a5; }", SEV_HOLD: "QLabel#badge { background: #fca5a5; }",
               SEV_WARN: "QLabel#badge { background: #fdba74; }", None: ""}


def now_hms():
    return datetime.datetime.now().strftime("%H:%M:%S")


class ErrorState:
    """What the window and the badge show: the firmware's active and latched bits, when each was first seen, and
    the PC's own entries (latched until Clear)."""

    def __init__(self):
        self.active, self.latched = 0, 0
        self.seen = {}                      # key (bit or "pc:...") -> first time seen since the last Clear
        self.pc = {}                        # PC key -> time

    def update(self, active, latched=None):
        self.active = active or 0
        if latched is not None:
            self.latched = latched
        self.latched |= self.active & ~ERR_SETUP     # during a run only the active bits are read
        for bit in ERRORS:
            if (self.active | self.latched) & bit:
                self.seen.setdefault(bit, now_hms())
            elif bit & ERR_SETUP:
                self.seen.pop(bit, None)    # setup states are never latched

    def pc_event(self, key):
        self.pc.setdefault(key, now_hms())

    def clear(self):
        self.pc.clear()
        self.latched = self.active & ~ERR_SETUP
        self.seen = {k: v for k, v in self.seen.items() if isinstance(k, int) and self.active & k}

    def entries(self):
        """[(key, name, severity, what, active, time)], active first, then by severity."""
        out = []
        for bit, (name, sev, what) in ERRORS.items():
            if (self.active | self.latched) & bit:
                out.append((bit, name, sev, what, bool(self.active & bit), self.seen.get(bit, "")))
        for key, t in self.pc.items():
            name, sev, what = PC_ERRORS[key]
            out.append((key, name, sev, what, False, t))
        order = {SEV_BLOCK: 0, SEV_HOLD: 1, SEV_WARN: 2}
        return sorted(out, key=lambda e: (not e[4], order[e[2]]))

    def worst(self):
        sevs = {e[2] for e in self.entries()}
        return next((s for s in (SEV_BLOCK, SEV_HOLD, SEV_WARN) if s in sevs), None)

    def api(self):
        return {"active": self.active, "latched": self.latched,
                "entries": [{"id": k, "name": n, "severity": s, "active": a, "since": t, "what": w}
                            for k, n, s, w, a, t in self.entries()]}


class ErrorsDialog(QtWidgets.QDialog):
    def __init__(self, win, style):
        super().__init__(win)
        self.win = win
        self.setWindowTitle("Errors and warnings")
        self.setStyleSheet(style)
        self.setMinimumSize(560, 320)
        v = QtWidgets.QVBoxLayout(self)
        self.head = muted("")
        v.addWidget(self.head)
        self.list = QtWidgets.QListWidget()
        self.list.setWordWrap(True)
        self.list.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.list.setFocusPolicy(Qt.NoFocus)
        v.addWidget(self.list, 1)
        row = QtWidgets.QHBoxLayout()
        row.addStretch(1)
        self.btn_clear = QtWidgets.QPushButton("Clear")
        self.btn_clear.setToolTip("Forget what is no longer active, here and in the control node")
        self.btn_clear.clicked.connect(win._errors_clear)
        close = QtWidgets.QPushButton("Close")
        close.clicked.connect(self.close)
        row.addWidget(self.btn_clear)
        row.addWidget(close)
        v.addLayout(row)
        self.refresh()

    def refresh(self):
        es = self.win.errors.entries()
        self.list.clear()
        for key, name, sev, what, active, t in es:
            when = "active" + (f" since {t}" if t else "") if active else f"occurred {t}, cleared"
            it = QtWidgets.QListWidgetItem(f"{name}   ·   {when}   ·   {SEV_TEXT[sev]}\n{what}")
            colour = DANGER if sev in (SEV_BLOCK, SEV_HOLD) else WARN_COLOUR
            it.setForeground(QtGui.QColor(colour if active else MUTED))
            self.list.addItem(it)
        n = sum(1 for e in es if e[4])
        self.head.setText("No errors or warnings." if not es else
                          f"{n} active, {len(es) - n} cleared since the last Clear.")
        self.btn_clear.setEnabled(any(not e[4] for e in es))
