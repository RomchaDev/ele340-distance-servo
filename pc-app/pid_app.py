"""The servo's PC app. Operation modes: Operate (run the servo, Measure), Compare (the controllers' measurements),
Step response (measure the plant for the model) and Calibrate (the sensor curve).

    python pid_app.py [--sim] [--api-port 8773] [--data DIR] [--size 1280x720]

--data: the folder for operate logs, measurements, step runs and models (default pc-app/data). --sim connects to the
simulator at start. The app serves its functions as tools on http://127.0.0.1:8773 (api_server.py, api_call.py).
"""

import argparse
import collections
import datetime
import math
import sys
import threading
import time
from pathlib import Path

import pyqtgraph as pg
import serial.tools.list_ports
from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCore import Qt, Signal

from api_server import ToolServer
from calibrate_screen import CalibrateScreen
from compare_screen import CompareScreen
from errors_window import BADGE_STYLE, ErrorsDialog, ErrorState
from measurements import MEASURE_TARGET_MM, MEASURE_TARGET_P4_MM, Measurements, Model, same_setup
from operate_screen import OperateScreen
from servo_link import (CTRL_SLOTS, ERR_BLOCKING, ERR_DRIVE, ERR_NO_DISTANCE, ERR_NO_ZERO, ERRORS, STATE_ESTOP,
                        STATE_RUNNING, STATE_STOPPED, setup_name)
from servo_sim import SimServo
from step_screen import StepScreen
from ui import ACCENT, DANGER, DIALOG_STYLE, MUTED, OK, app_style, button, muted
from worker import SIMULATOR, Worker

API_PORT = 8773
HERE = Path(__file__).resolve().parent
STROKE_DEFAULT = 210
DIST_VALID = (180, 1150)            # the firmware converts only this range
NODE_USB_VID = 0x0403               # FTDI: the control node's USB-serial adapter
MODES = [("operate", "Operate", "Run the servo: desired distance, Start/Stop, live view, Measure"),
         ("compare", "Compare", "The controllers' settings and measurements side by side"),
         ("step", "Step response", "Measure the plant (K, dead time) for the model"),
         ("calibrate", "Calibrate", "Sensor calibration: sweep, curve, store it in the node")]


class RigDialog(QtWidgets.QDialog):
    """The rig's one-time setup: the stroke and the zero."""

    def __init__(self, win):
        """Builds the stroke field, the zero state and the buttons; refreshes the state every 250 ms."""
        super().__init__(win)
        self.win = win
        self.setWindowTitle("Rig")
        self.setStyleSheet(DIALOG_STYLE)
        self.setMinimumWidth(380)
        v = QtWidgets.QVBoxLayout(self)
        v.setSpacing(10)
        form = QtWidgets.QFormLayout()
        self.stroke = QtWidgets.QSpinBox()
        self.stroke.setRange(50, 1000)
        self.stroke.setSingleStep(5)
        self.stroke.setValue(win.stroke)
        self.stroke.setToolTip("The LinMot's usable travel; soft limits 0 to stroke − 5 mm")
        self.stroke.valueChanged.connect(lambda x: setattr(win, "stroke", int(x)))
        form.addRow("Stroke [mm]", self.stroke)
        v.addLayout(form)
        v.addWidget(muted("Press Home on the drive first: the LinMot's position becomes 0 mm. The sensor node's USER "
                          "button (hold 3 s) does the same."))
        self.state = QtWidgets.QLabel()
        self.state.setTextFormat(Qt.RichText)
        v.addWidget(self.state)
        row = QtWidgets.QHBoxLayout()
        self.btn_zero = button("Take zero here (drive homed)", "Writes the stroke; only while stopped", self._zero,
                               "primary")
        row.addWidget(self.btn_zero)
        row.addStretch(1)
        row.addWidget(button("Close", slot=self.accept))
        v.addLayout(row)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(250)
        self._tick()

    def _zero(self):
        """Takes the zero with the current stroke (the Take zero button)."""
        self.win.take_zero()

    def _tick(self):
        """Shows whether the zero is taken; the button is enabled only while connected and stopped."""
        st = self.win.live_status
        ok = bool(self.win.connected_port) and not (st.get("errors", 0) & ERR_NO_ZERO)
        self.state.setText(f"Zero: <b style='color:{OK}'>taken</b>, stroke {st.get('stroke_mm')} mm" if ok else
                           f"Zero: <b style='color:{DANGER}'>not taken</b>")
        self.btn_zero.setEnabled(bool(self.win.connected_port) and st.get("state") == STATE_STOPPED)


class MainWindow(QtWidgets.QMainWindow):
    gui_call = Signal(object)
    setups_changed = Signal()           # the controller list or the selection in the firmware changed

    def __init__(self, data, api_port=API_PORT, auto_sim=False):
        """Opens the data, starts the worker, builds the screens and the tool API, and connects to the node."""
        super().__init__()
        self.setWindowTitle("ELE340 servo")
        self.data = Path(data)
        self.model = Model(list(dict.fromkeys([HERE / "data" / "model", self.data / "model"])))
        self.meas = Measurements(self.model)
        self.meas.open(self.data / "measurements")
        self.live_status = {}
        self.dist_hist = collections.deque()    # (time, distance, LinMot) of the last second
        self.connected_port, self.connecting, self.connect_error = None, None, None
        self.user_disconnect = False
        self.stroke = STROKE_DEFAULT
        self.fw_setups, self.fw_gains = [], None    # the list in the firmware and the selected one (with "id")
        self.log = []
        self.mode = "operate"
        self.errors, self.errors_dlg = ErrorState(), None

        self.worker = Worker()
        w = self.worker
        w.status.connect(self._on_status)
        w.connected.connect(self._on_connected)
        w.disconnected.connect(self._on_disconnected)
        w.failed.connect(self._on_connect_failed)
        w.samples.connect(lambda rows: self.operate.on_samples(rows))
        w.run_done.connect(lambda res: (self.operate.done if res["kind"] == "operate" else self.step.run_done)(res))
        w.message.connect(self.message)
        w.setups.connect(self._on_setups)
        w.start()
        self.gui_call.connect(lambda fn: fn(), Qt.QueuedConnection)
        self._build()

        self.api = ToolServer(api_port)
        self._register_tools()
        try:
            self.api.start()
            self.statusBar().showMessage(f"Tool API on http://127.0.0.1:{api_port}")
        except OSError as e:
            self.message("warn", f"Tool API not started on port {api_port}: {e}")
        if auto_sim:
            self.connect_port(SIMULATOR)
        else:                                   # the control node's USB-serial adapter: connect whenever it is there
            self.port_timer = QtCore.QTimer(self)
            self.port_timer.timeout.connect(self._auto_connect)
            self.port_timer.start(1500)
            self._auto_connect()

    # ---------------------------------------------------------------- layout
    def _build(self):
        """Builds the window: the top bar, the screens in a stack and the status bar."""
        pg.setConfigOptions(antialias=True, background="w", foreground="#374151")
        root = QtWidgets.QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        outer = QtWidgets.QVBoxLayout(root)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        outer.addWidget(self._build_topbar())
        self.pages = QtWidgets.QStackedWidget()
        self.operate = OperateScreen(self)
        self.compare = CompareScreen(self)
        self.step = StepScreen(self)
        self.cal = CalibrateScreen(self)
        for p in (self.operate, self.compare, self.step, self.cal):
            self.pages.addWidget(p)
        outer.addWidget(self.pages, 1)
        self.setStatusBar(QtWidgets.QStatusBar())

    def _build_topbar(self):
        """The top bar: title, operation mode list, status badges (State opens the errors) and Rig button."""
        bar = QtWidgets.QFrame()
        bar.setObjectName("topbar")
        row = QtWidgets.QHBoxLayout(bar)
        row.setContentsMargins(12, 6, 12, 6)
        row.setSpacing(8)
        t = QtWidgets.QLabel("ELE340 servo")
        t.setObjectName("appTitle")
        row.addWidget(t)
        row.addSpacing(8)
        row.addWidget(QtWidgets.QLabel("Operation mode:"))
        self.mode_combo = QtWidgets.QComboBox()
        for key, text, tip in MODES:
            self.mode_combo.addItem(text, key)
            self.mode_combo.setItemData(self.mode_combo.count() - 1, tip, Qt.ToolTipRole)
        self.mode_combo.activated.connect(lambda i: self.set_mode(self.mode_combo.itemData(i)))
        row.addWidget(self.mode_combo)
        row.addSpacing(8)
        self.badges = {}
        for key, title in [("link", "Control node"), ("state", "State"), ("distance", "Distance"),
                           ("linmot", "LinMot")]:
            b = QtWidgets.QLabel(f"{title}  –")
            b.setObjectName("badge")
            b.setTextFormat(Qt.RichText)
            self.badges[key] = (b, title)
            row.addWidget(b)
        st = self.badges["state"][0]
        st.setCursor(Qt.PointingHandCursor)
        st.setToolTip("Errors and warnings: click for the list")
        st.installEventFilter(self)
        row.addStretch(1)
        row.addWidget(button("Rig…", "Stroke and zero of the LinMot", lambda: RigDialog(self).exec()))
        return bar

    def busy(self):
        """True while Operate, Step response or Calibrate runs."""
        return self.operate.running or self.step.running or self.cal.running

    def set_mode(self, key):
        """Shows the mode's screen (not while something runs); returns the mode shown."""
        if key != self.mode and self.busy():
            self.message("warn", "Stop first, then switch the mode.")
            key = self.mode
        self.mode = key
        keys = [m[0] for m in MODES]
        self.pages.setCurrentIndex(keys.index(key))
        self.mode_combo.setCurrentIndex(keys.index(key))
        return key

    def message(self, level, text):
        """Adds a message to the log (read by the log tool) and shows it in the status bar for 15 s."""
        self.log.append({"i": len(self.log), "t": datetime.datetime.now().strftime("%H:%M:%S"), "level": level,
                         "text": text})
        self.statusBar().showMessage(("⚠ " if level in ("warn", "error") else "") + text, 15000)

    def _badge(self, key, value, colour=None):
        """Sets a top-bar badge's value, optionally coloured."""
        b, title = self.badges[key]
        c = f"color:{colour};" if colour else ""
        b.setText(f"<span style='color:{MUTED}'>{title}</span>&nbsp; <b style='{c}'>{value}</b>")

    # ---------------------------------------------------------------- the controller list
    def _on_setups(self, d):
        """Stores the controller list and the selected controller read from the node, and tells the screens."""
        self.fw_setups = d["setups"]
        self.fw_gains = next((dict(x) for x in self.fw_setups if x["id"] == d["controller"]), None)
        self.setups_changed.emit()

    def select(self, cid):
        """Selects controller cid (through the run loop while Operate runs); refused while measuring."""
        if cid is None or not self.connected_port or self.operate.measure is not None:
            if self.operate.measure is not None:
                self.message("warn", "Controller: not while measuring")
            self.setups_changed.emit()          # back to the selected one
            return False
        if self.operate.running:
            self.worker.op_cmds.put(("select", cid))
        else:
            self.worker.request("select", cid)
        s = next((x for x in self.fw_setups if x["id"] == cid), None)
        self.message("info", f"Controller {setup_name(s) if s else cid}")
        return True

    def list_ready(self, action):
        """True if the controller list may be changed now; otherwise shows why not."""
        why = ("the control node is not connected" if not self.connected_port or not self.fw_setups else
               "stop the servo first" if self.busy() or self.worker.busy else None)
        if why:
            self.message("warn", f"{action}: {why}")
        return why is None

    def free_slot(self):
        """The id of the first unused controller slot, or None."""
        return next((x["id"] for x in self.fw_setups if not x["used"]), None)

    def duplicate_of(self, setup, own_id=None):
        """The id of another controller in the list with these settings, or None: the list has no repeats."""
        return next((x["id"] for x in self.fw_setups if x["used"] and x["id"] != own_id and same_setup(x, setup)),
                    None)

    # ---------------------------------------------------------------- connection and status
    @staticmethod
    def node_ports():
        """The serial ports of FTDI adapters (the control node's USB link)."""
        return [p.device for p in serial.tools.list_ports.comports() if p.vid == NODE_USB_VID]

    def target_rig_port(self):
        """A second control node (the target rig for P4): another FTDI port than the connected one, or None."""
        if not self.connected_port or self.connected_port == SIMULATOR:
            return None
        return next((p for p in self.node_ports() if p != self.connected_port), None)

    def connect_port(self, port):
        """Asks the worker to connect to the port, with the model's K and tau for the simulator."""
        self.connecting = port
        self.worker.request("connect", port, {"K": self.model.K, "tau": self.model.tau_mean})

    def _auto_connect(self):
        """Every 1.5 s: connects to the first FTDI port found, or disconnects if that port was unplugged."""
        if self.connecting or self.connected_port == SIMULATOR:
            return
        ports = self.node_ports()
        if self.connected_port:
            if self.connected_port not in ports:    # unplugged
                self.worker.request("disconnect")
        elif ports:
            self.connect_port(ports[0])
        else:
            self._badge("link", "not found", DANGER)

    def _on_connect_failed(self, m):
        """Shows the connection error (once per new message) and marks the Control node badge."""
        port, self.connecting = self.connecting, None
        if m != self.connect_error:                 # once, not on every retry
            self.message("error", f"Connection failed: {m}")
        self.connect_error = m
        self._badge("link", f"{port or ''} no answer", DANGER)

    def _on_connected(self, port, st):
        """Takes the node's stroke and setpoint, opens the port's measurement folder and updates the badges."""
        self.connected_port, self.connecting, self.connect_error = port, None, None
        self.meas.open(self.data / "measurements" / ("simulator" if port == SIMULATOR else ""))
        if st.get("stroke_mm"):
            self.stroke = int(st["stroke_mm"])
        self._badge("link", port, OK)
        if st.get("setpoint_mm"):                 # the node keeps its setpoint over a reconnect
            self.operate.sp.setValue(float(st["setpoint_mm"]))
        self.dist_hist.clear()
        self.message("info", f"Connected to {port}.")
        self._on_status(st)

    def _on_disconnected(self, port):
        """Clears the status and badges; an unexpected disconnect adds the "connection lost" error."""
        if not self.user_disconnect:
            self.errors.pc_event("pc:link")
        self.user_disconnect = False
        self.errors.update(0, 0)
        self._errors_changed()
        self.connected_port, self.live_status = None, {}
        for b, title in self.badges.values():
            b.setText(f"{title}  –")
        self.dist_hist.clear()
        self.message("info", f"Disconnected from {port}.")

    def _on_status(self, st):
        """Every 100 ms from the worker; while it runs a test, only the fast registers."""
        self.live_status = {**self.live_status, **st}
        st = self.live_status
        self.errors.update(st.get("errors"), st.get("errors_latched") if "errors_latched" in st else None)
        st.pop("errors_latched", None)
        self._errors_changed()
        colour = {STATE_STOPPED: MUTED, STATE_RUNNING: OK, STATE_ESTOP: DANGER}.get(st.get("state"), ACCENT)
        self._badge("state", st.get("state_name", "–"), colour)
        d = st.get("distance_mm")
        valid = d and not ((st.get("errors") or 0) & ERR_NO_DISTANCE)     # else the register is stale
        self._badge("distance", f"{d} mm" if valid else "–")
        self._badge("linmot", f"{st.get('linmot_mm', 0):.1f} mm")
        now = time.monotonic()
        if valid and DIST_VALID[0] <= d <= DIST_VALID[1]:
            self.dist_hist.append((now, d, st.get("linmot_mm") or 0.0))
        while self.dist_hist and self.dist_hist[0][0] < now - 1.0:
            self.dist_hist.popleft()
        self.operate.show_warning()
        self.operate.follow_node(st)
        c = st.get("controller")
        if c is not None and self.fw_gains is not None and c != self.fw_gains.get("id"):
            self.fw_gains = next((dict(x) for x in self.fw_setups if x["id"] == c), self.fw_gains)
            self.setups_changed.emit()      # changed on the sensor node (USER button)

    def target_home_mm(self):
        """The target's distance with the slider at 0 mm: the mean reading of the last second + K × LinMot."""
        if len(self.dist_hist) < 3:
            return None
        return sum(h[1] for h in self.dist_hist) / len(self.dist_hist) + self.model.K * self.dist_hist[-1][2]

    def start_reasons(self):
        """Why the servo cannot start now (from the firmware's blocking bits; the drive check is per run)."""
        if not self.connected_port:
            return ["the control node is not connected"]
        err = (self.live_status.get("errors") or 0) & ERR_BLOCKING & ~ERR_DRIVE
        r = [f"{ERRORS[b][0].lower()} ({ERRORS[b][2]})" for b in ERRORS if err & b]
        return r + (["a calibration is running"] if self.cal.running else [])

    def take_zero(self):
        """Asks the worker to take the zero with the current stroke; refused if not connected or busy."""
        if not self.connected_port or self.busy():
            self.message("warn", "Zero: connect and stop first")
            return False
        self.worker.request("zero", self.stroke)
        return True

    # ---------------------------------------------------------------- errors window
    def eventFilter(self, obj, ev):
        """Opens the errors window when the State badge is clicked."""
        if obj is self.badges["state"][0] and ev.type() == QtCore.QEvent.MouseButtonPress:
            self._errors_show()
            return True
        return super().eventFilter(obj, ev)

    def _errors_show(self):
        """Opens the errors window (created on first use) and brings it to the front."""
        if self.errors_dlg is None:
            self.errors_dlg = ErrorsDialog(self, DIALOG_STYLE)
        self.errors_dlg.refresh()
        self.errors_dlg.show()
        self.errors_dlg.raise_()

    def _errors_clear(self):
        """Clears the PC's errors and the node's latched bits, then updates the badge and the window."""
        self.errors.clear()
        if self.connected_port:
            self.worker.request("clear_errors")
        self._errors_changed()

    def _errors_changed(self):
        """Colours the State badge by the worst error and refreshes the errors window if it is open."""
        self.badges["state"][0].setStyleSheet(BADGE_STYLE[self.errors.worst()])
        if self.errors_dlg is not None and self.errors_dlg.isVisible():
            self.errors_dlg.refresh()

    # ---------------------------------------------------------------- tool API
    def _on_gui(self, fn, timeout_s=30):
        """Runs fn on the GUI thread and waits for its result (tool API calls come from the server's thread)."""
        done, box = threading.Event(), {}

        def call():
            """Runs fn on the GUI thread and stores its result or exception for the waiting caller."""
            try:
                box["r"] = fn()
            except Exception as e:      # noqa: BLE001
                box["e"] = e
            finally:
                done.set()
        self.gui_call.emit(call)
        if not done.wait(timeout_s):
            raise TimeoutError("the GUI did not answer (a dialog open?)")
        if "e" in box:
            raise box["e"]
        return box["r"]

    def _register_tools(self):
        """Registers the app's functions as tools of the local HTTP tool API."""
        a, g = self.api.add, self._on_gui
        op = lambda: self.operate
        a("status", "Connection, live status, selected controller, zero, mode.", {}, lambda: g(self._api_status))
        a("ports", "Serial ports; the control node's (FTDI) are connected to automatically.", {},
          lambda: {"all": [p.device for p in serial.tools.list_ports.comports()], "node": self.node_ports()})
        a("connect", "Connect to the control node or the simulator (waits up to 5 s).", {"port": "str"}, self._api_connect)
        a("disconnect", "Close the port (sends stop first).", {}, lambda: g(self._api_disconnect))
        a("stop", "STOP: command 0 at once (aborts a run).", {},
          lambda: g(lambda: (self.worker.request_stop(), self.message("warn", "STOP pressed."), True)[2]))
        a("rig_zero", "Take the zero here (only after a person has homed the drive); stroke: optional.",
          {"stroke": "mm, optional"}, lambda stroke=None: g(lambda: self._api_zero(stroke)))
        a("mode", "Show an operation mode.", {"name": "operate|compare|step|calibrate"},
          lambda name: g(lambda: self.set_mode(name)))
        a("window", "Resize the window (logical px); 0 = maximised.", {"w": "int", "h": "int"},
          lambda w=0, h=0: g(lambda: self._api_window(w, h)))
        a("screenshot", "PNG of: window, operate_plot, compare, step, errors.", {"path": "str", "part": "str"},
          lambda path, part="window": g(lambda: self._api_screenshot(path, part)))
        a("op_start", "Operate: run the servo at this desired distance until op_stop (the rig moves!).",
          {"setpoint": "mm, optional"}, lambda setpoint=None: g(lambda: self._api_op_start(setpoint)))
        a("op_stop", "Operate: stop (command 0); the LinMot stays where it is.", {},
          lambda: g(lambda: op().start_stop() if op().running else False))
        a("op_setpoint", "Operate: new desired distance (sent at once while running).", {"mm": "300-1000"},
          lambda mm: g(lambda: (op().sp.setValue(float(mm)), op().sp.value())[1]))
        a("op_home", "Operate: drive the LinMot back to 0 mm.", {}, lambda: g(op().home))
        a("op_state", "Operate: running, targets of the selected controller, Measure progress, banner, log file.", {},
          lambda: g(op().api_state))
        a("op_measure_p4", "P4 only of the selected controller with the second rig (~19 s); the rest of its Measure "
          "is kept.", {}, lambda: g(lambda: self._api_measure(p4_only=True)))
        a("op_measure", "Measure the selected controller (target placed and still; the rig moves!), ~21 s; with a second rig "
          "connected (target on its platform) ~35 s and P4 too.", {},
          lambda: g(self._api_measure))
        a("op_controller", "Select a controller of the list (also while running).", {"controller": "id 1-5"},
          lambda controller: g(lambda: self._api_controller(int(controller))))
        a("setups", "The controller list in the control node and the selected id.", {},
          lambda: g(lambda: {"controller": (self.fw_gains or {}).get("id"), "setups": self.fw_setups}))
        a("setup_write", "Write controller `id` (only while stopped; no repeats); select: also select it.",
          {"id": "1-5", "kalman": "bool", "smith": "bool", "Kp": "1/s", "Ti": "s", "Td": "s", "Tf": "s",
           "sigma_a": "mm/s^2", "select": "bool"},
          lambda id, kalman, smith, Kp, Ti=0.0, Td=0.0, Tf=0.05, sigma_a=300.0, select=False: g(
              lambda: self._api_setup_write(int(id), {"kalman": bool(kalman), "smith": bool(smith), "Kp": float(Kp),
                                                      "Ti": float(Ti), "Td": float(Td), "Tf": float(Tf),
                                                      "sigma_a": float(sigma_a)}, bool(select))))
        a("setup_delete", "Delete controller `id` (only while stopped).", {"id": "1-5"},
          lambda id: g(lambda: self._api_setup_delete(int(id))))
        a("measurements", "The stored measurements with their targets (as Operate and Compare show them).", {},
          lambda: g(lambda: self.compare.api_state()["measurements"]))
        a("compare_state", "Compare: the form (settings, unsaved edits, Save / Save as new enabled) and the "
                           "measurements.", {}, lambda: g(self.compare.api_state))
        a("compare_form", "Compare: put these settings into the form (as typing them).",
          {"kalman": "bool", "smith": "bool", "Kp": "1/s", "Ti": "s", "Td": "s", "Tf": "s", "sigma_a": "mm/s^2"},
          lambda **s: g(lambda: (self.compare.form.set_setup({**self.compare.form.setup(), **s}),
                                 self.compare._update(), self.compare.api_state())[2]))
        a("compare_show", "Compare: show or hide a measurement (list id or measurement key).",
          {"key": "id or key", "on": "bool"}, lambda key, on=True: g(lambda: self.compare.show_measurement(key, on)))
        a("step_state", "Step response: runs, their fits, the mean plant, the model.", {}, lambda: g(self.step.api_state))
        a("step_start", "Step response: run a series (the rig moves!).",
          {"speed": "mm/s", "travel": "mm", "runs": "int"},
          lambda speed=None, travel=None, runs=None: g(lambda: self.step.api_start(speed, travel, runs)))
        a("step_open", "Step response: add saved runs (paths of run-*.json).", {"paths": "list of str"},
          lambda paths: g(lambda: self.step.load(paths)))
        a("step_clear", "Step response: empty the list.", {}, lambda: g(lambda: (self.step.clear(), True)[1]))
        a("step_use_model", "Step response: design the model from the ticked runs (P4, P6, simulator).", {},
          lambda: g(self.step.use_for_model))
        a("errors", "The errors window: active and latched bits and the PC's own entries.", {},
          lambda: g(self.errors.api))
        a("errors_clear", "Clear the errors that are no longer active (here and in the control node).", {},
          lambda: g(lambda: (self._errors_clear(), self.errors.api())[1]))
        a("errors_window", "Open the errors window (as clicking the State badge).", {},
          lambda: g(lambda: (self._errors_show(), True)[1]))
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

    def _api_status(self):
        """Connection, live status, zero, gains, target distance, mode and start reasons (status tool)."""
        st = self.live_status
        return {"connected": self.connected_port, "live": st, "running": self.operate.running,
                "zero": bool(self.connected_port) and not (st.get("errors", 0) & ERR_NO_ZERO), "stroke": self.stroke,
                "gains": self.fw_gains, "target_home_mm": self.target_home_mm(), "mode": self.mode,
                "start_reasons": self.start_reasons()}

    def _api_connect(self, port):
        """Connects to the port ("sim..." = the simulator) and waits up to 5 s; returns the status."""
        port = SIMULATOR if port.lower().startswith("sim") else port
        self._on_gui(lambda: None if self.connected_port or self.connecting else self.connect_port(port))
        t_end = time.time() + 5
        while time.time() < t_end:
            if self.connected_port == port:
                return self._on_gui(self._api_status)
            time.sleep(0.05)
        raise TimeoutError(f"no connection to {port}; see log")

    def _api_disconnect(self):
        """Disconnects on request, so no "connection lost" error is added."""
        if self.connected_port:
            self.user_disconnect = True
            self.worker.request("disconnect")
        return True

    def _api_zero(self, stroke):
        """Sets the stroke if given and takes the zero; returns the stroke."""
        if stroke is not None:
            self.stroke = int(stroke)
        if not self.take_zero():
            raise RuntimeError("connect and stop first")
        return {"stroke": self.stroke}

    def _api_controller(self, c):
        """Selects controller c if it is in the list."""
        if c not in [x["id"] for x in self.fw_setups if x["used"]]:
            raise ValueError("not in the list: " + ", ".join(setup_name(x) for x in self.fw_setups if x["used"]))
        return self.select(c)

    def _api_setup_write(self, cid, setup, select):
        """Queues a write of controller cid after checking the id, repeats and that nothing runs."""
        if not 1 <= cid <= CTRL_SLOTS:
            raise ValueError(f"id: 1-{CTRL_SLOTS}")
        dup = self.duplicate_of(setup, cid)
        if dup:
            raise ValueError(f"same settings as controller {dup}")
        if not self.list_ready("setup_write"):
            raise RuntimeError("not connected or running")
        self.worker.request("write_setup", cid, setup, select)
        return True

    def _api_setup_delete(self, cid):
        """Queues a delete of controller cid if it is in the list and nothing runs."""
        if not any(x["id"] == cid and x["used"] for x in self.fw_setups):
            raise ValueError("not in the list")
        if not self.list_ready("setup_delete"):
            raise RuntimeError("not connected or running")
        self.worker.request("delete_setup", cid)
        return True

    def _api_measure(self, p4_only=False):
        """Measure without the dialog: the target must already be placed."""
        reasons = self.start_reasons() + (["stop the servo first"] if self.operate.running else [])
        home = self.target_home_mm()
        lo, hi = MEASURE_TARGET_P4_MM if p4_only else MEASURE_TARGET_MM
        if home is None or not lo <= home <= hi:
            reasons.append(f"place the target {lo:.0f}-{hi:.0f} mm from the sensor (now {home:.0f} mm)" if home
                           else "no distance")
        if reasons:
            raise RuntimeError("cannot measure: " + "; ".join(reasons))
        if not self.operate.measure_start(p4_only):
            raise RuntimeError("the servo did not start" + (" (or no second rig connected)" if p4_only else ""))
        return {"started": True, "takes_s": self.operate.measure["plan"][-1][0], "plan": self.operate.measure["plan"]}

    def _api_op_start(self, setpoint):
        """Sets the setpoint if given and starts Operate; returns the setpoint and the log file."""
        if setpoint is not None:
            self.operate.sp.setValue(float(setpoint))
        if self.operate.running:
            raise RuntimeError("already running")
        if not self.operate.start_stop():
            raise RuntimeError("cannot start: " + "; ".join(self.start_reasons()))
        return {"started": True, "setpoint": self.operate.sp.value(), "file": self.operate.session_file}

    def _api_window(self, w, h):
        """Resizes the window, or maximises it if w or h is 0; returns the size."""
        if not w or not h:
            self.showMaximized()
        else:
            self.showNormal()
            self.resize(int(w), int(h))
        QtWidgets.QApplication.processEvents()
        return [self.width(), self.height()]

    def _api_screenshot(self, path, part="window"):
        """Saves a PNG of the window or one part of it; returns the path."""
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        QtWidgets.QApplication.processEvents()
        widgets = {"window": self, "operate_plot": self.operate.plots, "compare": self.compare, "step": self.step,
                   "errors": self.errors_dlg or self}
        if part not in widgets:
            raise ValueError("part: " + ", ".join(widgets))
        widgets[part].grab().save(str(path))
        return str(path)

    def _sim(self):
        """The simulator link; raises if the app is not connected to the simulator."""
        s = self.worker.link
        if not isinstance(s, SimServo):
            raise RuntimeError("only with the simulator")
        return s

    def _api_sim_target(self, mm):
        """Moves the simulator's target so it is mm from the sensor at the LinMot's present position."""
        s = self._sim()
        s._target_distance = float(mm) - s.direction * s.K * s._physical()
        return {"target_mm": float(mm)}

    def _api_sim_motion(self, on, amplitude, period):
        """Turns the simulator's sine motion of the target on (amplitude, period) or off."""
        s = self._sim()
        a, T = float(amplitude), float(period)
        s._motion = (lambda t: a * math.sin(2 * math.pi * t / T), s.clock()) if on else None
        return bool(on)

    def closeEvent(self, e):
        """Stops the worker (it sends stop to the node) and the tool API before the window closes."""
        self.worker.shutdown()
        self.api.stop()
        super().closeEvent(e)


def main():
    """Parses the command line, sets up the Qt app and its style, and opens the main window."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sim", action="store_true", help="connect to the simulator at start")
    ap.add_argument("--api-port", type=int, default=API_PORT, help=f"local tool API port (default {API_PORT})")
    ap.add_argument("--data", default=str(HERE / "data"), help="data folder (default pc-app/data)")
    ap.add_argument("--size", default="", help="window size WxH in logical px (default: maximised)")
    args = ap.parse_args()
    QtWidgets.QApplication.setHighDpiScaleFactorRoundingPolicy(Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    app = QtWidgets.QApplication(sys.argv)
    app.styleHints().setColorScheme(Qt.ColorScheme.Light)   # light title bars and dialogs under a dark Windows theme
    app.setStyle("Fusion")
    app.setFont(QtGui.QFont("Segoe UI", 9))
    app.setStyleSheet(app_style())
    w = MainWindow(args.data, args.api_port, args.sim)
    if args.size:
        w.resize(*(int(x) for x in args.size.lower().split("x")))
        w.show()
    else:
        w.showMaximized()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
