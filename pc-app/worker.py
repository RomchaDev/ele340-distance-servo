"""The thread that owns the link to the control node (or the simulator). The GUI sends requests through request()
and the stop flag; the thread answers with signals and polls the status while idle."""

import csv
import queue
import threading
import time
from pathlib import Path

import numpy as np
from PySide6 import QtCore
from PySide6.QtCore import Signal

from servo_link import (COMMAND_OPEN_LOOP, COMMAND_RUN, COMMAND_STOP, ERR_NO_ZERO, MAX_ACCEL_MM_S2, SEV_BLOCK,
                        STATE_ESTOP,
                        STATE_NAMES, STATE_OPEN_LOOP, STATE_RUNNING, STATE_STOPPED, RecStream, ServoLink,
                        error_names, upload_recording)
from servo_sim import SimServo

TARGET_RIG_STROKE_MM = 210          # the target rig's stroke, for its zero

SIMULATOR = "Simulator"
SIM_TARGET_MM = 780                 # the simulator's target at the zero


class RunAborted(Exception):
    pass


class Worker(QtCore.QThread):
    status = Signal(dict)
    connected = Signal(str, dict)
    disconnected = Signal(str)
    failed = Signal(str)
    samples = Signal(object)            # Operate: rows (t, setpoint, distance, LinMot, speed command)
    run_done = Signal(dict)             # Operate run or step run ended
    message = Signal(str, str)          # level, text
    setups = Signal(dict)               # {"controller", "setups"} as read from the node
    cal_event = Signal(str, object)     # calibration.CalibrationRun events, and "written"

    def __init__(self):
        """Creates the request queues and run flags; no link until a connect request."""
        super().__init__()
        self.q = queue.Queue()
        self.link = None
        self.port = ""
        self.alive = True
        self.stop_flag = threading.Event()  # STOP: abort whatever runs
        self.end_run = threading.Event()    # Operate Stop: end normally and keep the log
        self.op_cmds = queue.Queue()        # Operate: setpoint and controller changes while running
        self.busy = False
        self.cal_run = None
        self._count = None
        self._next_live = 0.0

    def request(self, *cmd):
        """Queues a request (name, args...) for run() to dispatch to the matching _name method."""
        self.q.put(cmd)

    def request_stop(self):
        """STOP from the GUI: sets the stop flag, cancels a calibration and, if idle, queues a stop command."""
        self.stop_flag.set()
        if self.cal_run is not None:
            self.cal_run.cancel.set()
        if not self.busy:
            self.q.put(("stop",))

    def shutdown(self):
        """Ends the thread loop and waits up to 3 s for it to stop the node and close the link."""
        self.alive = False
        self.stop_flag.set()
        self.wait(3000)

    def run(self):
        """Thread loop: runs queued requests; while idle, emits the status and latched errors every 100 ms."""
        next_poll = 0.0
        while self.alive:
            try:
                cmd = self.q.get(timeout=0.02)
            except queue.Empty:
                cmd = None
            try:
                if cmd:
                    getattr(self, "_" + cmd[0])(*cmd[1:])
                elif self.link is not None and time.perf_counter() >= next_poll:
                    next_poll = time.perf_counter() + 0.1
                    d = self._status_dict(self.link.read_status())
                    d["errors_latched"] = self.link.read_errors_latched()
                    self.status.emit(d)
            except Exception as e:      # noqa: BLE001 - shown, the thread goes on
                self.message.emit("error", f"{type(e).__name__}: {e}")
        if self.link is not None:
            self._safe_stop()
            self.link.close()

    def _status_dict(self, st):
        """The status as a dict for the GUI, with the frame rate from the sample counter since the last call."""
        now = time.perf_counter()
        fps = None
        if self._count is not None and now > self._count[1]:
            fps = ((st.sample_count - self._count[0]) & 0xFFFF) / (now - self._count[1])
        self._count = (st.sample_count, now)
        return {"state": st.state, "state_name": st.state_name, "distance_mm": st.distance_mm,
                "linmot_mm": st.linmot_mm, "voltage_v": st.voltage_v, "stroke_mm": st.stroke_mm,
                "curve_count": st.curve_count, "errors": st.errors, "controller": st.controller, "fps": fps,
                "setpoint_mm": st.setpoint_mm}

    def _safe_stop(self):
        """Sends the stop command, up to three tries; if all fail, tells the user to press SW1."""
        for _ in range(3):
            try:
                self.link.set_command(COMMAND_STOP)
                return
            except Exception:           # noqa: BLE001
                time.sleep(0.05)
        self.message.emit("error", "Could not send stop: press SW1 if the LinMot still moves.")

    # ---------------------------------------------------------------- connection, zero, list, errors
    def _connect(self, port, plant):
        """plant: the model's K and tau, for the simulator."""
        if self.link is not None:
            self.link.close()
            self.link = None
        try:
            link = (SimServo(realtime_factor=1.0, direction=-1, direct_distance=True, target_distance_mm=SIM_TARGET_MM,
                             **plant) if port == SIMULATOR else ServoLink(port, timeout_s=0.2))
            st = link.read_status()
        except Exception as e:          # noqa: BLE001
            self.failed.emit(f"{port}: {type(e).__name__}: {e}")
            return
        self.link, self.port, self._count = link, port, None
        self.connected.emit(port, self._status_dict(st))
        self._read_setups()

    def _disconnect(self):
        """Stops the node, closes the link and emits disconnected."""
        if self.link is not None:
            self._safe_stop()
            self.link.close()
        self.link = None
        self.disconnected.emit(self.port)

    def _stop(self):
        """Writes the stop command (if connected) and clears the stop flag."""
        if self.link is not None:
            self.link.set_command(COMMAND_STOP)
        self.stop_flag.clear()

    def _zero(self, stroke):
        """The stroke write takes the LinMot's position as the zero (only while stopped)."""
        try:
            self.link.set_stroke(stroke)
            self.message.emit("info", f"Zero taken, stroke {stroke} mm.")
        except Exception as e:          # noqa: BLE001
            self.message.emit("error", f"Zero not taken: {e} (only while stopped)")

    def _clear_errors(self):
        """Clears the latched error bits in the control node."""
        self.link.clear_errors()

    def _read_setups(self):
        """Reads the selected controller and the controller list from the node and emits them as setups."""
        self.setups.emit({"controller": self.link.read_controller(), "setups": self.link.read_setups()})

    def _select(self, cid):
        """Selects controller cid in the node and re-reads the list."""
        self.link.set_controller(cid)
        self._read_setups()

    def _write_setup(self, cid, setup, select):
        """Writes controller cid's settings (only while stopped), selects it if asked, then re-reads the list."""
        try:
            if self.link.read_status().state != STATE_STOPPED:
                raise RuntimeError("stop the servo first")
            self.link.write_setup(cid, dict(setup, used=True))
            if select:
                self.link.set_controller(cid)
            self.message.emit("info", f"Controller {cid} saved in the control node")
        except Exception as e:          # noqa: BLE001
            self.message.emit("error", f"Controller not saved: {e}")
        self._read_setups()

    def _delete_setup(self, cid):
        """Deletes controller cid (only while stopped), selecting another first if it is selected."""
        try:
            if self.link.read_status().state != STATE_STOPPED:
                raise RuntimeError("stop the servo first")
            if self.link.read_controller() == cid:      # the selected one cannot be deleted
                others = [x["id"] for x in self.link.read_setups() if x["used"] and x["id"] != cid]
                if not others:
                    raise RuntimeError("the last controller stays")
                self.link.set_controller(others[0])
            self.link.delete_setup(cid)
            self.message.emit("info", f"Controller {cid} deleted")
        except Exception as e:          # noqa: BLE001
            self.message.emit("error", f"Controller not deleted: {e}")
        self._read_setups()

    # ---------------------------------------------------------------- calibration
    def emit_cal(self, kind, **d):
        """Passes a calibration event on: status to the status signal, everything else to cal_event."""
        if kind == "status":
            self.status.emit(self._status_dict(d["status"]))
        else:
            self.cal_event.emit(kind, d)

    def _calibrate(self, run):
        """Runs the calibration sweep on this thread with the worker's link; the worker is busy meanwhile."""
        self.busy, self.cal_run, run.link = True, run, self.link
        try:
            run._main()
        finally:
            self.busy, self.cal_run = False, None

    def _write_curve(self, curve):
        """Writes the calibration curve to the node, compares the read-back and emits "written" with the result."""
        try:
            back = self.link.write_curve(curve)
            ok = back is not None and back.count == curve.count and np.allclose(back.coef, curve.coef, rtol=1e-6,
                                                                                 atol=1e-9)
            self.cal_event.emit("written", {"ok": ok, "error": "" if ok else "the read back differs"})
        except Exception as e:          # noqa: BLE001
            self.cal_event.emit("written", {"ok": False, "error": f"{type(e).__name__}: {e}"})

    # ---------------------------------------------------------------- Operate: run until Stop
    def _operate(self, setpoint, path):
        """Running mode until Stop; the recorder is streamed into a CSV log (control node timing)."""
        link = self.link
        self.busy = True
        self.stop_flag.clear()
        self.end_run.clear()
        while not self.op_cmds.empty():
            self.op_cmds.get_nowait()
        res = {"kind": "operate", "file": path, "rows": 0, "warnings": [], "ended": "stopped"}
        f, recording, st = None, False, None
        stream = RecStream(link)
        target, tgt = None, {"events": [], "pos": []}    # the target rig (P4 in Measure), its speeds and positions
        sched = [(-1e18, float(setpoint))]      # (recorder ms, setpoint) of every change

        def write(rows):
            """Writes the rows to the CSV log with the setpoint in force at each sample and emits them."""
            out, k = [], 0
            for r in rows:
                while k + 1 < len(sched) and sched[k + 1][0] <= r[0]:
                    k += 1
                sp = sched[k][1]
                fin = np.isfinite(r[1])
                w.writerow([f"{r[0] / 1000:.3f}", f"{sp:.0f}", f"{r[1]:.1f}" if fin else "",
                            f"{r[1] - sp:.1f}" if fin else "", f"{r[3]:.1f}", f"{r[4]:.0f}", st.state, st.errors])
                out.append([r[0] / 1000, sp, r[1], r[3], r[4]])
            res["rows"] += len(out)
            if out:
                self.samples.emit(out)

        def blocking(st):
            """The names of the blocking errors, or the node's state if there are none."""
            return ", ".join(error_names(st.errors, (SEV_BLOCK,))) or f"state {st.state_name}"

        try:
            link.set_setpoint(setpoint)
            link.set_command(COMMAND_RUN)
            st = self._wait_state(STATE_RUNNING)
            if st.state != STATE_RUNNING:
                raise RunAborted("running refused: " + blocking(st))
            link.rec_start()
            t_rec, recording = time.perf_counter(), True
            Path(path).parent.mkdir(parents=True, exist_ok=True)
            f = open(path, "w", newline="", encoding="utf-8")
            w = csv.writer(f)
            w.writerow(["t_s", "setpoint_mm", "distance_mm", "deviation_mm", "linmot_mm", "speed_cmd_mm_s", "state",
                        "errors"])
            next_status = 0.0
            while not self.end_run.is_set():
                if self.stop_flag.is_set():
                    link.set_command(COMMAND_STOP)
                    res["ended"] = "STOP"
                    break
                # commands from the screen (Measure's plan, the setpoint box, the controller list), each a pair
                # (kind, value); handle all that are waiting
                while not self.op_cmds.empty():
                    kind, val = self.op_cmds.get_nowait()
                    if kind == "select":                # another controller from the list
                        self._select(val)
                    elif kind == "target_open":         # P4: connect to the second rig on port val, open loop
                        target = self._target_open(val)     # its connection, or None if it is not there
                        res["target"] = tgt if target else None     # the log handed to target_lags at the end
                    elif kind == "target":              # P4: the second rig's new speed val [mm/s]
                        if target:
                            target.set_test_speed(val)
                            # log when (s since the recording started) and which speed, for target_lags
                            tgt["events"].append(((time.perf_counter() - t_rec), float(val)))
                    else:                               # ("setpoint", val): OUR node's new setpoint
                        link.set_setpoint(val)
                        raw = link.rec_status()["event_ms"]     # the node's time of the change, 16 bit
                        pc_ms = (time.perf_counter() - t_rec) * 1000
                        sched.append((raw + 65536 * round((pc_ms - raw) / 65536), float(val)))
                rows, _ = stream.poll(max_windows=4)
                if time.perf_counter() >= next_status:
                    next_status = time.perf_counter() + 0.1
                    st = link.read_status()
                    self.status.emit(self._status_dict(st))
                    # every 0.1 s: log the second rig's position (target_lags uses it to check that our platform
                    # followed); the reads also keep its PC link alive (its watchdog stops it after 1 s silence)
                    if target:              # its position; the reads also keep its PC link alive
                        tgt["pos"].append((time.perf_counter() - t_rec, target.read_status().linmot_mm))
                    if st.state == STATE_STOPPED and not error_names(st.errors, (SEV_BLOCK,)):
                        res["ended"] = "stopped on the control node"      # its USER button: a normal end
                        break
                    if st.state != STATE_RUNNING:
                        raise RunAborted("stopped by the control node: " + blocking(st))
                write(rows)
                time.sleep(0.03)
        except Exception as e:          # noqa: BLE001
            res["ended"] = "aborted" if isinstance(e, RunAborted) else "error"
            res["warnings"].append(str(e) if isinstance(e, RunAborted) else f"{type(e).__name__}: {e}")
            self._safe_stop()
        finally:
            try:
                if res["ended"] == "stopped":
                    link.set_command(COMMAND_STOP)
                if recording:
                    link.rec_stop()
                    for _ in range(50):
                        write(stream.poll(max_windows=8)[0])
                        if stream.next >= stream.total:
                            break
                    if stream.lost:
                        res["warnings"].append(f"{stream.lost} samples were overwritten before they were read")
            except Exception as e:      # noqa: BLE001
                res["warnings"].append(f"{type(e).__name__}: {e}")
            if target:                  # end of the run: stop the second rig and close its connection
                try:
                    target.set_test_speed(0)
                    target.set_command(COMMAND_STOP)
                except Exception:       # noqa: BLE001 - its own PC watchdog stops it anyway
                    pass
                target.close()
            if f:
                f.close()
            self.busy = False
            self.stop_flag.clear()
            self.end_run.clear()
            self.run_done.emit(res)

    def _target_open(self, port):
        """The target rig for P4: a second control node, driven open loop. Its zero is taken where its platform
        stands if it has none (it must stand at its zero end). None if it is not there or refuses."""
        try:
            t = ServoLink(port)
            st = t.read_status()
            if st.errors & ERR_NO_ZERO:
                t.set_stroke(TARGET_RIG_STROKE_MM)
            t.set_test_speed(0)
            t.set_command(COMMAND_OPEN_LOOP)
            for _ in range(15):
                if t.read_status().state == STATE_OPEN_LOOP:
                    return t
                time.sleep(0.02)
            t.set_command(COMMAND_STOP)
            t.close()
        except Exception:               # noqa: BLE001 - no target rig: P4 is not measured
            pass
        return None

    def _wait_state(self, state, timeout_s=0.3):
        """Reads the status until the node is in `state` or timeout_s has passed; returns the last status."""
        t_end = time.perf_counter() + timeout_s
        st = self.link.read_status()
        while st.state != state and time.perf_counter() < t_end:
            time.sleep(0.02)
            st = self.link.read_status()
        return st

    def _poll(self, expect=STATE_OPEN_LOOP):
        """One fast read in open-loop mode; aborts on STOP or when the node left the mode."""
        d = self.link.read_fast()
        if time.perf_counter() >= self._next_live:      # the badges while busy
            self._next_live = time.perf_counter() + 0.1
            self.status.emit(dict(d, state_name=STATE_NAMES.get(d["state"], str(d["state"]))))
        if self.stop_flag.is_set():
            self.link.set_command(COMMAND_STOP)
            raise RunAborted("STOP pressed")
        if d["state"] != expect:
            raise RunAborted("stop button SW1 pressed" if d["state"] == STATE_ESTOP else
                             f"the node left open-loop mode ({STATE_NAMES.get(d['state'], d['state'])})")
        time.sleep(0.01)
        return d

    def _open_loop(self):
        """Switches the node to open-loop mode (command 4); raises RunAborted with the reason if refused."""
        self.link.set_command(COMMAND_OPEN_LOOP)
        st = self._wait_state(STATE_OPEN_LOOP)
        if st.state != STATE_OPEN_LOOP:
            raise RunAborted("open-loop mode refused: " + (", ".join(error_names(st.errors, (SEV_BLOCK,))) or
                                                           st.state_name))

    def _back_to_zero(self):
        """Open loop at -100 mm/s: the 0 mm soft limit brakes the LinMot to exactly 0."""
        self.link.set_test_speed(-100)
        t_end, prev = time.perf_counter() + 5.0, None
        while time.perf_counter() < t_end:
            p = self._poll()["linmot_mm"]
            if p <= 0.1 and prev is not None and abs(p - prev) < 0.05:
                break
            prev = p
        self.link.set_test_speed(0)

    def _home(self):
        """Drives the LinMot back to 0 mm in open-loop mode, then stops; reports the result as a message."""
        self.busy = True
        self.stop_flag.clear()
        try:
            self.link.set_command(COMMAND_STOP)
            self._open_loop()
            self._back_to_zero()
            self.link.set_command(COMMAND_STOP)
            self.message.emit("info", "Back at 0 mm")
        except Exception as e:          # noqa: BLE001
            self._safe_stop()
            self.message.emit("error", f"Return to start failed: {e}")
        finally:
            self.busy = False
            self.stop_flag.clear()

    # ---------------------------------------------------------------- step response: one open-loop run
    def _step(self, speed, travel):
        """From 0 mm: 1 s still, then `speed` until `travel`, stop, back to 0. The node records every frame; the
        result holds the recording with t from the speed step [s]."""
        link = self.link
        self.busy = True
        self.stop_flag.clear()
        res = {"kind": "step", "speed": speed, "warnings": [], "rec": None, "t_stop": None}
        recording = False
        try:
            if link.read_status().state != STATE_STOPPED:
                raise RunAborted("the servo must be stopped")
            self._open_loop()
            self._back_to_zero()
            link.rec_start()
            recording = True
            t_end = time.perf_counter() + 1.0
            while time.perf_counter() < t_end:
                self._poll()
            link.set_test_speed(speed)
            t_step = link.rec_status()["event_ms"]
            brake = speed * speed / (2 * MAX_ACCEL_MM_S2) + speed * 0.02
            t_end = time.perf_counter() + travel / speed + 1.5
            while self._poll()["linmot_mm"] + brake < travel and time.perf_counter() < t_end:
                pass
            link.set_test_speed(0)
            t_stop = link.rec_status()["event_ms"]
            t_end = time.perf_counter() + 0.4
            while time.perf_counter() < t_end:
                self._poll()
            link.rec_stop()
            recording = False
            rec = upload_recording(link, link.rec_status()["count"])
            t_step = rec[0, 0] + (t_step - rec[0, 0]) % 65536     # 16-bit event time -> the recording's ms
            rec[:, 0] = (rec[:, 0] - t_step) / 1000.0
            res["rec"], res["t_stop"] = rec, ((t_stop - t_step) % 65536) / 1000.0
            self._back_to_zero()
            link.set_command(COMMAND_STOP)
        except Exception as e:          # noqa: BLE001
            res["warnings"].append(str(e) if isinstance(e, RunAborted) else f"{type(e).__name__}: {e}")
            self._safe_stop()
            if recording:
                try:
                    link.rec_stop()
                except Exception:       # noqa: BLE001
                    pass
        finally:
            self.busy = False
            self.stop_flag.clear()
            self.run_done.emit(res)

