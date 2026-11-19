"""Distance sensor calibration for the ELE340 distance servo (control node over Modbus RTU).

    python calibration_app.py [--api-port 8770]

Choose the FT232R's COM port, or "Simulator" to try everything without the rig.
Procedure and background: docs/sensor-calibration.md.
The app also serves its functions as tools on http://127.0.0.1:8770 (api_server.py; GET /tools lists them),
so scripts and AI assistants can drive it while it owns the serial port.
"""

import argparse
import datetime
import os
import queue
import statistics
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
from serial.tools import list_ports

import calibration as cal
from api_server import DEFAULT_PORT, ToolServer
from servo_link import COMMAND_STOP, INPUT_INVERSE, INPUT_VOLTAGE, ServoLink
from servo_sim import SimServo

SIMULATOR = "Simulator (10x speed)"
SAVE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibrations")
MIN_DEGREE, MAX_DEGREE = 2, 10

# Settings shown in the form: (attribute, label, unit, factor from the field to Settings)
FIELDS = [("stroke_mm", "LinMot stroke (usable)", "mm", 1), ("start_mm", "Nearest distance", "mm", 1),
          ("end_mm", "Farthest distance", "mm", 1), ("step_mm", "Step", "mm", 1),
          ("overlap_mm", "Overlap between rounds", "mm", 1), ("settle_s", "Settle time per step", "ms", 0.001),
          ("readings_per_step", "Readings per step (10 ms each)", "", 1),
          ("overlap_readings", "Readings per step in overlaps", "", 1),
          ("dwell_every", "Noise dwell every", "steps", 1), ("dwell_s", "Noise dwell length", "s", 1)]
INT_FIELDS = {"readings_per_step", "overlap_readings", "dwell_every"}


def fmt_time(seconds):
    m, s = divmod(int(round(seconds)), 60)
    return f"{m} min {s:02d} s" if m else f"{s} s"


class App(tk.Tk):
    def __init__(self, api_port=DEFAULT_PORT):
        super().__init__()
        self.title("ELE340 distance sensor calibration")
        self.geometry("1250x780")
        self.link = None
        self.run = None
        self.data = None
        self.fit = None
        self.events = queue.Queue()
        self.live = {}                      # round -> ([d], [v]) for the live plot
        self.live_dirty = False
        self.live_drawn = 0.0             # time of the last live redraw
        self.tk_calls = queue.Queue()       # API calls that must run on the GUI thread
        self.log = []                       # events for the API: {"i", "t", "kind", "text"}
        self.last_status = None
        self.run_progress = None            # (fraction, eta_s) of the running calibration
        self.points_this_run = 0

        self._build_top()
        nb = ttk.Notebook(self)
        nb.pack(fill="both", expand=True, padx=6, pady=6)
        self.nb = nb
        self.tab_cal = ttk.Frame(nb)
        self.tab_res = ttk.Frame(nb)
        nb.add(self.tab_cal, text="Calibration")
        nb.add(self.tab_res, text="Curve and noise")
        self._build_calibration_tab()
        self._build_result_tab()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(100, self._poll_events)
        self.after(500, self._poll_status)
        self.api = ToolServer(api_port)
        self._register_tools()
        try:
            self.api.start()
            self.title(f"ELE340 distance sensor calibration  (API on 127.0.0.1:{api_port})")
        except OSError as e:
            self._log("warning", f"API not started: {e}")

    # ---------------------------------------------------------------- top bar: connection and status
    def _build_top(self):
        bar = ttk.Frame(self)
        bar.pack(fill="x", padx=6, pady=(6, 0))
        ttk.Label(bar, text="Port:").pack(side="left")
        ports = [p.device for p in list_ports.comports()] + [SIMULATOR]
        self.port = tk.StringVar(value=ports[0])
        ttk.Combobox(bar, textvariable=self.port, values=ports, width=22).pack(side="left", padx=4)
        self.btn_connect = ttk.Button(bar, text="Connect", command=self._toggle_connect)
        self.btn_connect.pack(side="left", padx=4)
        ttk.Button(bar, text="STOP LinMot", command=self._stop_now).pack(side="left", padx=12)
        self.status = tk.StringVar(value="Not connected.")
        ttk.Label(bar, textvariable=self.status, font=("Segoe UI", 10)).pack(side="left", padx=12)

    def _toggle_connect(self):
        if self.link is not None:
            if self.run is not None:
                messagebox.showwarning("Calibration running", "Cancel the calibration first.")
                return
            self.link.close()
            self.link = None
            self.btn_connect.config(text="Connect")
            self.status.set("Not connected.")
            return
        try:
            self.link = SimServo(realtime_factor=10) if self.port.get() == SIMULATOR else ServoLink(self.port.get())
            self.link.read_status()
        except Exception as e:
            self.link = None
            messagebox.showerror("Connection failed", f"{e}\n\nIs the control node powered and the port right?")
            return
        self.btn_connect.config(text="Disconnect")

    def _stop_now(self):
        if self.run is not None:
            self.run.cancel.set()
        if self.link is not None:
            try:
                self.link.set_command(COMMAND_STOP)
            except Exception as e:
                messagebox.showerror("Stop failed", str(e))

    def _show_status(self, st):
        self.last_status = st
        self.status.set(f"{self.link.name}: {st.state_name} | voltage {st.voltage_v:.4f} V | "
                        f"distance {st.distance_mm} mm | LinMot {st.linmot_mm:.1f} mm | "
                        f"curve: {st.curve_count or 'none'} coefficients")

    def _poll_status(self):
        if self.link is not None and self.run is None:
            try:
                self._show_status(self.link.read_status())
            except Exception as e:
                self.status.set(f"{self.link.name}: no reply ({e})")
        self.after(300, self._poll_status)

    # ---------------------------------------------------------------- calibration tab
    def _build_calibration_tab(self):
        left = ttk.Frame(self.tab_cal)
        left.pack(side="left", fill="y", padx=8, pady=8)
        form = ttk.LabelFrame(left, text="Settings")
        form.pack(fill="x")
        defaults = cal.Settings()
        self.vars = {}
        for row, (attr, label, unit, factor) in enumerate(FIELDS):
            ttk.Label(form, text=label).grid(row=row, column=0, sticky="w", padx=4, pady=2)
            value = getattr(defaults, attr) / factor
            var = tk.StringVar(value=f"{value:g}")
            var.trace_add("write", lambda *_: self._update_estimate())
            ttk.Entry(form, textvariable=var, width=8).grid(row=row, column=1, padx=4)
            ttk.Label(form, text=unit).grid(row=row, column=2, sticky="w")
            self.vars[attr] = var
        row = len(FIELDS)
        ttk.Label(form, text="Positive LinMot travel moves the sensor").grid(row=row, column=0, sticky="w", padx=4)
        self.direction = tk.StringVar(value="away from the target")
        cb = ttk.Combobox(form, textvariable=self.direction, state="readonly", width=20,
                          values=["away from the target", "towards the target"])
        cb.grid(row=row, column=1, columnspan=2, padx=4, pady=2)
        cb.bind("<<ComboboxSelected>>", lambda _: self._update_estimate())
        ttk.Label(form, text="Note (board, sensor, target)").grid(row=row + 1, column=0, sticky="w", padx=4)
        self.note = tk.StringVar()
        ttk.Entry(form, textvariable=self.note, width=24).grid(row=row + 1, column=1, columnspan=2, padx=4, pady=2)
        self.estimate = tk.StringVar()
        ttk.Label(left, textvariable=self.estimate, wraplength=360).pack(fill="x", pady=6)

        buttons = ttk.Frame(left)
        buttons.pack(fill="x")
        self.btn_start = ttk.Button(buttons, text="Start calibration", command=self._start)
        self.btn_start.pack(side="left")
        self.btn_continue = ttk.Button(buttons, text="Continue", command=self._continue, state="disabled")
        self.btn_continue.pack(side="left", padx=6)
        self.btn_cancel = ttk.Button(buttons, text="Cancel", command=self._cancel, state="disabled")
        self.btn_cancel.pack(side="left")

        self.instruction = tk.StringVar(value="Set the stroke and the distances, then start.")
        ttk.Label(left, textvariable=self.instruction, wraplength=360, font=("Segoe UI", 11),
                  foreground="#1f5fa8").pack(fill="x", pady=10)
        self.progress = ttk.Progressbar(left, maximum=1.0, length=360)
        self.progress.pack(fill="x")
        self.progress_text = tk.StringVar()
        ttk.Label(left, textvariable=self.progress_text).pack(fill="x")

        right = ttk.Frame(self.tab_cal)
        right.pack(side="left", fill="both", expand=True)
        self.fig_live = Figure(figsize=(7, 5), dpi=100)
        self.ax_live = self.fig_live.add_subplot(111)
        self._style_live_axes()
        self.canvas_live = FigureCanvasTkAgg(self.fig_live, master=right)
        self.canvas_live.get_tk_widget().pack(fill="both", expand=True)
        self._update_estimate()

    def _style_live_axes(self):
        self.ax_live.set_xlabel("Distance [mm] (before the round alignment)")
        self.ax_live.set_ylabel("Voltage at PB1 [V]")
        self.ax_live.set_title("Measured points, one colour per round")
        self.ax_live.grid(True, alpha=0.3)

    def _settings(self):
        kw = {}
        for attr, label, unit, factor in FIELDS:
            value = float(self.vars[attr].get()) * factor
            kw[attr] = int(round(value)) if attr in INT_FIELDS else value
        kw["away"] = self.direction.get().startswith("away")
        s = cal.Settings(**kw)
        s.check()
        return s

    def _update_estimate(self):
        try:
            s = self._settings()
            rounds = cal.plan_rounds(s)
            text = (f"{len(rounds)} round(s): " + ", ".join(f"{r.lo_mm:.0f}-{r.hi_mm:.0f}" for r in rounds) +
                    f" mm.\nEstimated time: about {fmt_time(cal.estimate_s(s))} plus moving the target "
                    f"between rounds.")
        except (ValueError, ZeroDivisionError) as e:
            text = f"Check the settings: {e}"
        self.estimate.set(text)

    def _start(self):
        if self.link is None:
            messagebox.showwarning("Not connected", "Connect to the control node (or the simulator) first.")
            return
        try:
            s = self._settings()
        except (ValueError, ZeroDivisionError) as e:
            messagebox.showerror("Settings", str(e))
            return
        self.live = {}
        self.ax_live.clear()
        self._style_live_axes()
        self.canvas_live.draw_idle()
        self.progress["value"] = 0
        self.progress_text.set("")
        self.points_this_run = 0
        self.run_progress = (0.0, cal.estimate_s(s))
        self._log("start", f"calibration started: {s}")
        self.run = cal.CalibrationRun(self.link, s, lambda kind, **d: self.events.put((kind, d)))
        self.btn_start.config(state="disabled")
        self.btn_cancel.config(state="normal")
        self.run.start()

    def _continue(self):
        if self.run is not None:
            self.btn_continue.config(state="disabled")
            self.run.proceed.set()

    def _cancel(self):
        if self.run is not None and messagebox.askyesno("Cancel", "Cancel the calibration and stop the LinMot?"):
            self.run.cancel.set()

    def _finish_run(self):
        self.run = None
        self.btn_start.config(state="normal")
        self.btn_continue.config(state="disabled")
        self.btn_cancel.config(state="disabled")

    def _poll_events(self):
        try:
            while True:
                kind, d = self.events.get_nowait()
                self._handle(kind, d)
        except queue.Empty:
            pass
        try:
            while True:
                self.tk_calls.get_nowait()()
        except queue.Empty:
            pass
        if self.live_dirty and time.monotonic() - self.live_drawn > 1.0:     # redrawing is slow with many points
            self._draw_live()
        self.after(150, self._poll_events)

    def _handle(self, kind, d):
        if kind in ("instruction", "warning", "error"):
            self._log(kind, d["text"] + (" [waiting for Continue]" if d.get("wait") else ""))
        elif kind in ("done", "cancelled"):
            self._log(kind, f"{self.points_this_run} points")
        if kind == "progress":
            self.run_progress = (d["fraction"], d["eta_s"])
        elif kind == "point":
            self.points_this_run += 1
        if kind == "instruction":
            self.instruction.set(d["text"])
            self.btn_continue.config(state="normal" if d["wait"] else "disabled")
        elif kind == "progress":
            self.progress["value"] = d["fraction"]
            self.progress_text.set(f"{100 * d['fraction']:.0f} %, about {fmt_time(d['eta_s'])} left")
        elif kind == "point":
            ds, vs = self.live.setdefault(d["round"], ([], []))
            ds.append(d["distance_mm"])
            vs.append(d["voltage_v"])
            self.live_dirty = True
        elif kind == "status":
            self._show_status(d["status"])
        elif kind == "warning":
            messagebox.showwarning("Check", d["text"])
        elif kind == "done":
            self._finish_run()
            self.data = d["data"]
            self.data.note = self.note.get()
            path = self._autosave()
            self.instruction.set(f"Calibration finished; data saved to {path}.\n"
                                 "Check the curve on the next tab, then write it to the control node.")
            self.progress["value"] = 1.0
            self.progress_text.set("done")
            self._set_default_range()
            self._refit()
            self.nb.select(self.tab_res)
        elif kind == "cancelled":
            self._finish_run()
            self.instruction.set("Cancelled; the LinMot is stopped.")
        elif kind == "error":
            self._finish_run()
            self.instruction.set("Stopped with an error.")
            messagebox.showerror("Calibration stopped", d["text"])

    def _draw_live(self):
        self.live_dirty = False
        self.live_drawn = time.monotonic()
        self.ax_live.clear()
        self._style_live_axes()
        for k, (ds, vs) in sorted(self.live.items()):
            self.ax_live.plot(ds, vs, ".", ms=3, label=f"round {k + 1}")
        if self.live:
            self.ax_live.legend(loc="upper right")
        self.canvas_live.draw_idle()

    def _autosave(self, fit=None):
        os.makedirs(SAVE_DIR, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        path = os.path.join(SAVE_DIR, f"calibration-{stamp}.json")
        cal.save(path, self.data, fit)
        return path

    # ---------------------------------------------------------------- result tab
    def _build_result_tab(self):
        left = ttk.Frame(self.tab_res)
        left.pack(side="left", fill="y", padx=8, pady=8)

        box = ttk.LabelFrame(left, text="Fit")
        box.pack(fill="x")
        ttk.Label(box, text="Polynomial degree").grid(row=0, column=0, sticky="w", padx=4)
        self.degree = tk.IntVar(value=4)
        ttk.Button(box, text="-", width=3, command=lambda: self._change_degree(-1)).grid(row=0, column=1)
        ttk.Label(box, textvariable=self.degree, width=3, anchor="center").grid(row=0, column=2)
        ttk.Button(box, text="+", width=3, command=lambda: self._change_degree(+1)).grid(row=0, column=3)
        ttk.Label(box, text="Input").grid(row=1, column=0, sticky="w", padx=4)
        self.input_kind = tk.IntVar(value=INPUT_INVERSE)
        ttk.Radiobutton(box, text="1 / V", variable=self.input_kind, value=INPUT_INVERSE,
                        command=self._refit).grid(row=1, column=1, columnspan=2, sticky="w")
        ttk.Radiobutton(box, text="V", variable=self.input_kind, value=INPUT_VOLTAGE,
                        command=self._refit).grid(row=1, column=3, sticky="w")
        ttk.Label(box, text="Fit range [mm]").grid(row=2, column=0, sticky="w", padx=4)
        self.d_min = tk.StringVar()
        self.d_max = tk.StringVar()
        ttk.Entry(box, textvariable=self.d_min, width=7).grid(row=2, column=1, columnspan=2, pady=2)
        ttk.Entry(box, textvariable=self.d_max, width=7).grid(row=2, column=3, pady=2)
        ttk.Button(box, text="Refit", command=self._refit).grid(row=3, column=0, columnspan=4, pady=4)

        actions = ttk.LabelFrame(left, text="Curve")
        actions.pack(fill="x", pady=8)
        ttk.Button(actions, text="Write to control node", command=self._write_curve).pack(fill="x", padx=4, pady=2)
        ttk.Button(actions, text="Read from control node", command=self._read_curve).pack(fill="x", padx=4, pady=2)
        ttk.Button(actions, text="Save calibration file...", command=self._save).pack(fill="x", padx=4, pady=2)
        ttk.Button(actions, text="Load calibration file...", command=self._load).pack(fill="x", padx=4, pady=2)

        self.stats = tk.Text(left, width=46, height=24, font=("Consolas", 9), wrap="word")
        self.stats.pack(fill="both", expand=True)

        right = ttk.Frame(self.tab_res)
        right.pack(side="left", fill="both", expand=True)
        self.fig_res = Figure(figsize=(7.5, 6.5), dpi=100)
        self.ax_curve = self.fig_res.add_subplot(211)
        self.ax_err = self.fig_res.add_subplot(212, sharex=self.ax_curve)
        self.canvas_res = FigureCanvasTkAgg(self.fig_res, master=right)
        NavigationToolbar2Tk(self.canvas_res, right).update()
        self.canvas_res.get_tk_widget().pack(fill="both", expand=True)

    def _set_default_range(self):
        """From the end of the clipped plateau at the near end (if any) to the farthest point above the
        amplifier's floor at the far end."""
        d, v = self.data.arrays()
        top = d[v >= v.max() - 0.005]
        lo = top.max() + 5.0 if top.size and top.max() < d.max() - 50 else d.min()
        self.d_min.set(f"{lo:.0f}")
        self.d_max.set(f"{cal.usable_d_max(self.data):.0f}")

    def _change_degree(self, delta):
        self.degree.set(min(MAX_DEGREE, max(MIN_DEGREE, self.degree.get() + delta)))
        self._refit()

    def _refit(self):
        if self.data is None:
            return
        try:
            self.fit = cal.fit_curve(self.data, self.degree.get(), self.input_kind.get(),
                                     float(self.d_min.get()), float(self.d_max.get()))
        except ValueError as e:
            messagebox.showerror("Fit", str(e))
            return
        self._draw_result()

    def _draw_result(self):
        data, fit = self.data, self.fit
        d, v = data.arrays()
        ax, ax2 = self.ax_curve, self.ax_err
        ax.clear()
        ax2.clear()
        ax.plot(d, v, ".", ms=2, color="#9aa5b1", label="measured (aligned)")
        rows = cal.noise_table(data, fit.curve if fit else None)
        if fit is not None:
            vv = np.linspace(v[(d >= fit.d_range[0]) & (d <= fit.d_range[1])].min(),
                             v[(d >= fit.d_range[0]) & (d <= fit.d_range[1])].max(), 400)
            ax.plot(fit.curve.distance_mm(vv), vv, "-", color="#1f5fa8", lw=1.8,
                    label=f"fit, degree {fit.curve.count - 1}, input {'1/V' if fit.curve.input else 'V'}")
        if rows:
            wd = np.array([r["distance_mm"] for r in rows])
            wv = np.array([r["voltage_v"] for r in rows])
            ws = np.array([r["std_mv"] for r in rows]) / 1000.0
            ax.plot(wd, wv + 2 * ws, "--", color="#d35400", lw=1, label="noise band, mean +- 2 sigma")
            ax.plot(wd, wv - 2 * ws, "--", color="#d35400", lw=1)
        ax.set_ylabel("Voltage at PB1 [V]")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", fontsize=8)

        if fit is not None:
            use = (d >= fit.d_range[0]) & (d <= fit.d_range[1])
            ax2.plot(d[use], fit.curve.distance_mm(v[use]) - d[use], ".", ms=2, color="#1f5fa8",
                     label="fit - measured")
            if rows and "std_mm" in rows[0]:
                sm = np.array([r["std_mm"] for r in rows])
                ax2.plot(wd, 2 * sm, "--", color="#d35400", lw=1, label="noise, +- 2 sigma [mm]")
                ax2.plot(wd, -2 * sm, "--", color="#d35400", lw=1)
            lim = max(5.0, 3 * fit.rms_mm)
            ax2.set_ylim(-lim, lim)
            ax2.legend(loc="upper left", fontsize=8)
        ax2.set_xlabel("Distance [mm]")
        ax2.set_ylabel("Error [mm]")
        ax2.grid(True, alpha=0.3)
        self.fig_res.tight_layout()
        self.canvas_res.draw_idle()
        self._write_stats(rows)

    def _write_stats(self, rows):
        data, fit = self.data, self.fit
        lines = [f"Calibration {data.date}  {data.note}", f"Points: {len(data.points)}, noise dwells: {len(data.dwells)}"]
        if data.shifts_mm:
            lines.append("Round alignment [mm]: " + ", ".join(f"{s:+.1f}" for s in data.shifts_mm))
        if fit is not None:
            c = fit.curve
            lines += ["", f"Fit {fit.d_range[0]:.0f}-{fit.d_range[1]:.0f} mm, degree {c.count - 1}, "
                          f"input {'1/V' if c.input else 'V'}",
                      f"  error: rms {fit.rms_mm:.1f} mm, max {fit.max_mm:.1f} mm",
                      f"  x = (u - {c.offset:.6g}) / {c.scale:.6g}"]
            lines += [f"  c{i} = {a:.6g}" for i, a in enumerate(c.coef)]
        if rows:
            std = np.array([r["std_mv"] for r in rows])
            lines += ["", f"Noise (standstill, 10 ms readings): {np.median(std):.1f} mV median, "
                          f"{std.min():.1f}-{std.max():.1f} mV", "  distance   std     std    p-p"]
            step = max(1, len(rows) // 12)
            for r in rows[::step]:
                mm = f"{r['std_mm']:6.1f} mm" if "std_mm" in r else ""
                lines.append(f"  {r['distance_mm']:6.0f} mm {r['std_mv']:4.1f} mV {mm} {r['p2p_mv']:5.1f} mV")
        self.stats.delete("1.0", "end")
        self.stats.insert("1.0", "\n".join(lines))

    def _write_curve(self):
        if self.fit is None or self.link is None:
            messagebox.showwarning("Write", "Connect and run (or load) a calibration first.")
            return
        try:
            if self.link.read_status().state != 0:
                messagebox.showwarning("Write", "The control node stores the curve only while stopped.")
                return
            back = self.link.write_curve(self.fit.curve)
        except Exception as e:
            messagebox.showerror("Write failed", str(e))
            return
        ok = back is not None and back.count == self.fit.curve.count and \
            np.allclose(back.coef, self.fit.curve.coef, rtol=1e-6, atol=1e-9)
        if ok:
            path = self._autosave(self.fit)
            messagebox.showinfo("Write", f"The control node stored the curve in flash.\nCopy saved: {path}")
        else:
            messagebox.showerror("Write", "The control node did not store the curve (read back differs).")

    def _read_curve(self):
        if self.link is None:
            return
        try:
            curve = self.link.read_curve()
        except Exception as e:
            messagebox.showerror("Read failed", str(e))
            return
        if curve is None:
            messagebox.showinfo("Read", "The control node has no curve stored: it will not run until calibrated.")
            return
        text = (f"Stored curve: degree {curve.count - 1}, input {'1/V' if curve.input else 'V'}\n"
                f"x = (u - {curve.offset:.6g}) / {curve.scale:.6g}\n" +
                "\n".join(f"c{i} = {a:.6g}" for i, a in enumerate(curve.coef)))
        if self.data is not None:
            d, v = self.data.arrays()
            err = curve.distance_mm(v) - d
            text += f"\n\nAgainst the loaded points: rms {np.sqrt(np.nanmean(err ** 2)):.1f} mm"
        messagebox.showinfo("Read", text)

    def _save(self):
        if self.data is None:
            return
        os.makedirs(SAVE_DIR, exist_ok=True)
        path = filedialog.asksaveasfilename(initialdir=SAVE_DIR, defaultextension=".json",
                                            filetypes=[("Calibration", "*.json")])
        if path:
            cal.save(path, self.data, self.fit)

    def _load(self):
        path = filedialog.askopenfilename(initialdir=SAVE_DIR if os.path.isdir(SAVE_DIR) else None,
                                          filetypes=[("Calibration", "*.json")])
        if not path:
            return
        try:
            self.data, curve = cal.load(path)
        except Exception as e:
            messagebox.showerror("Load failed", str(e))
            return
        self._set_default_range()
        if curve is not None:
            self.degree.set(curve.count - 1)
            self.input_kind.set(curve.input)
        self._refit()
        self.nb.select(self.tab_res)

    # ---------------------------------------------------------------- local tool API (api_server.py)
    def _log(self, kind, text):
        self.log.append({"i": len(self.log), "t": datetime.datetime.now().strftime("%H:%M:%S"),
                         "kind": kind, "text": text})

    def _on_tk(self, fn, timeout_s=20):
        """Runs fn on the GUI thread (from an API thread) and returns its result."""
        done, box = threading.Event(), {}

        def call():
            try:
                box["r"] = fn()
            except Exception as e:          # handed back to the API caller
                box["e"] = e
            finally:
                done.set()
        self.tk_calls.put(call)
        if not done.wait(timeout_s):
            raise TimeoutError("the GUI did not answer (a dialog box open?)")
        if "e" in box:
            raise box["e"]
        return box["r"]

    def _status_dict(self, st):
        if st is None:
            return None
        return {"state": st.state_name, "voltage_v": st.voltage_v, "distance_mm": st.distance_mm,
                "linmot_mm": st.linmot_mm, "cal_target_mm": st.cal_target_mm, "stroke_mm": st.stroke_mm,
                "sensor_state": f"0x{st.sensor_state:04X}", "sample_count": st.sample_count,
                "curve_count": st.curve_count}

    def _register_tools(self):
        a = self.api.add
        a("status", "App and control node state: connection, live status, calibration progress, fit.", {},
          self._api_status)
        a("ports", "Serial ports the app can use.", {},
          lambda: [p.device for p in list_ports.comports()] + [SIMULATOR])
        a("connect", "Connect to the control node (or the simulator).", {"port": "str, e.g. COM7 or 'Simulator'"},
          self._api_connect)
        a("disconnect", "Close the serial port (not while calibrating).", {}, lambda: self._on_tk(self._api_disconnect))
        a("stop", "Stop the LinMot at once (also cancels a calibration).", {}, lambda: self._on_tk(self._api_stop))
        a("get_settings", "Calibration settings as in the form.", {}, lambda: self._on_tk(self._api_get_settings))
        a("set_settings", "Change calibration settings; unknown names are rejected. Returns the round plan.",
          {"values": "dict: " + ", ".join(f[0] for f in FIELDS) + ", direction ('away'|'towards'), note"},
          lambda values: self._on_tk(lambda: self._api_set_settings(values)))
        a("start_calibration", "Start a calibration with the current settings (same as the Start button).", {},
          lambda: self._on_tk(self._api_start))
        a("continue", "Press Continue (after the user has done what the instruction says).", {},
          lambda: self._on_tk(self._api_continue))
        a("cancel_calibration", "Cancel the running calibration and stop the LinMot.", {},
          lambda: self._on_tk(self._api_cancel))
        a("log", "Event log (instructions, warnings, errors, start/done) from index 'since'.",
          {"since": "int, default 0"}, lambda since=0: self.log[since:])
        a("readings", "Record new voltage readings (each sample counter value once): mean, std, min, max, "
                      "how often the value changed. Not while calibrating.",
          {"n": "int, number of readings (default 100, 10 ms each)", "values": "bool, include the raw values"},
          self._api_readings)
        a("fit", "Refit the loaded or last calibration. Omitted arguments keep the current choice.",
          {"degree": "int 2-10", "input": "'1/V' or 'V'", "d_min": "mm", "d_max": "mm"},
          lambda **kw: self._on_tk(lambda: self._api_fit(**kw)))
        a("write_curve", "Store the current fit in the control node's flash (only while stopped).", {},
          lambda: self._on_tk(self._api_write_curve))
        a("load_file", "Load a calibration file (path, or a file name in pc-app/calibrations).",
          {"path": "str"}, lambda path: self._on_tk(lambda: self._api_load(path)))
        a("list_files", "Calibration files in pc-app/calibrations, newest first.", {},
          lambda: sorted(os.listdir(SAVE_DIR), reverse=True) if os.path.isdir(SAVE_DIR) else [])

    def _api_status(self):
        st = None
        if self.link is not None and self.run is None:
            try:
                st = self.link.read_status()
            except Exception as e:
                return {"connected": True, "error": str(e)}
        st = st or self.last_status
        fit = None
        if self.fit is not None:
            c = self.fit.curve
            fit = {"degree": c.count - 1, "input": "1/V" if c.input else "V", "d_range": list(self.fit.d_range),
                   "rms_mm": self.fit.rms_mm, "max_mm": self.fit.max_mm}
        return {"connected": self.link is not None, "port": getattr(self.link, "name", None),
                "status": self._status_dict(st),
                "calibration": None if self.run is None else {
                    "instruction": self.instruction.get(),
                    "waiting_for_continue": str(self.btn_continue["state"]) == "normal",
                    "fraction": self.run_progress[0] if self.run_progress else None,
                    "eta_s": self.run_progress[1] if self.run_progress else None,
                    "points": self.points_this_run},
                "data_loaded": self.data is not None, "fit": fit, "log_length": len(self.log)}

    def _api_connect(self, port):
        if self.link is not None:
            raise RuntimeError(f"already connected to {self.link.name}")
        link = SimServo(realtime_factor=10) if port.lower().startswith("sim") else ServoLink(port)
        try:
            st = link.read_status()
        except Exception:
            link.close()
            raise

        def install():
            self.link = link
            self.port.set(SIMULATOR if port.lower().startswith("sim") else port)
            self.btn_connect.config(text="Disconnect")
            self._show_status(st)
        self._on_tk(install)
        self._log("connect", link.name)
        return self._status_dict(st)

    def _api_disconnect(self):
        if self.run is not None:
            raise RuntimeError("calibration running; cancel it first")
        if self.link is not None:
            self.link.close()
            self.link = None
            self.btn_connect.config(text="Connect")
            self.status.set("Not connected.")
        return "disconnected"

    def _api_stop(self):
        if self.run is not None:
            self.run.cancel.set()
        if self.link is None:
            raise RuntimeError("not connected")
        self.link.set_command(COMMAND_STOP)
        self._log("stop", "LinMot stopped (API)")
        return "stopped"

    def _api_get_settings(self):
        out = {attr: self.vars[attr].get() for attr, *_ in FIELDS}
        out.update(direction=self.direction.get(), note=self.note.get(), estimate=self.estimate.get())
        return out

    def _api_set_settings(self, values):
        if self.run is not None:
            raise RuntimeError("calibration running")
        names = {f[0] for f in FIELDS} | {"direction", "note"}
        bad = set(values) - names
        if bad:
            raise ValueError(f"unknown settings {sorted(bad)}; known: {sorted(names)}")
        for k, v in values.items():
            if k == "direction":
                self.direction.set("away from the target" if str(v).startswith("away") else "towards the target")
            elif k == "note":
                self.note.set(str(v))
            else:
                self.vars[k].set(f"{v:g}" if isinstance(v, (int, float)) else str(v))
        self._update_estimate()
        self._settings()                    # raises if a value is invalid
        return self._api_get_settings()

    def _api_start(self):
        if self.link is None:
            raise RuntimeError("not connected")
        if self.run is not None:
            raise RuntimeError("calibration already running")
        self._settings()
        self._start()
        return "started; follow the instructions with the log tool, then call continue"

    def _api_continue(self):
        if self.run is None:
            raise RuntimeError("no calibration running")
        if str(self.btn_continue["state"]) != "normal":
            raise RuntimeError("the calibration is not waiting for Continue now")
        self._continue()
        return "continued"

    def _api_cancel(self):
        if self.run is None:
            raise RuntimeError("no calibration running")
        self.run.cancel.set()
        return "cancelling"

    def _api_readings(self, n=100, values=False):
        if self.link is None:
            raise RuntimeError("not connected")
        if self.run is not None:
            raise RuntimeError("calibration running; its readings are in the result")
        vals, last = [], None
        t_end = time.monotonic() + n * 0.010 * 3 + 1.0
        while len(vals) < n and time.monotonic() < t_end:
            st = self.link.read_status()
            if st.sample_count != last:
                last = st.sample_count
                vals.append(st.voltage_v)
            time.sleep(0.004)
        if len(vals) < 2:
            raise RuntimeError("no new voltage frames (sensor link?)")
        mv = [v * 1000 for v in vals]
        out = {"n": len(vals), "mean_v": statistics.mean(vals), "std_mv": statistics.stdev(mv),
               "min_mv": min(mv), "max_mv": max(mv),
               "changes": sum(1 for x, y in zip(vals, vals[1:]) if x != y)}
        if values:
            out["values_v"] = vals
        return out

    def _api_fit(self, degree=None, input=None, d_min=None, d_max=None):
        if self.data is None:
            raise RuntimeError("no calibration data; run one or load_file")
        if degree is not None:
            self.degree.set(min(MAX_DEGREE, max(MIN_DEGREE, int(degree))))
        if input is not None:
            self.input_kind.set(INPUT_INVERSE if str(input).startswith("1") else INPUT_VOLTAGE)
        if d_min is not None:
            self.d_min.set(f"{float(d_min):g}")
        if d_max is not None:
            self.d_max.set(f"{float(d_max):g}")
        self.fit = cal.fit_curve(self.data, self.degree.get(), self.input_kind.get(),
                                 float(self.d_min.get()), float(self.d_max.get()))
        self._draw_result()
        c = self.fit.curve
        return {"degree": c.count - 1, "input": "1/V" if c.input else "V", "d_range": list(self.fit.d_range),
                "rms_mm": self.fit.rms_mm, "max_mm": self.fit.max_mm, "coef": list(c.coef),
                "offset": c.offset, "scale": c.scale,
                "noise": cal.noise_table(self.data, c)}

    def _api_write_curve(self):
        if self.fit is None or self.link is None:
            raise RuntimeError("connect and fit first")
        if self.link.read_status().state != 0:
            raise RuntimeError("the control node stores the curve only while stopped")
        back = self.link.write_curve(self.fit.curve)
        ok = back is not None and back.count == self.fit.curve.count and \
            np.allclose(back.coef, self.fit.curve.coef, rtol=1e-6, atol=1e-9)
        if not ok:
            raise RuntimeError("the control node did not store the curve (read back differs)")
        path = self._autosave(self.fit)
        self._log("write_curve", f"curve stored; copy {path}")
        return {"stored": True, "copy": path}

    def _api_load(self, path):
        if not os.path.isabs(path):
            path = os.path.join(SAVE_DIR, path)
        self.data, curve = cal.load(path)
        self._set_default_range()
        if curve is not None:
            self.degree.set(curve.count - 1)
            self.input_kind.set(curve.input)
        self._refit()
        self.nb.select(self.tab_res)
        return {"loaded": path, "points": len(self.data.points)}

    def _on_close(self):
        if self.run is not None:
            if not messagebox.askyesno("Quit", "A calibration is running. Stop the LinMot and quit?"):
                return
            self._stop_now()
        if self.link is not None:
            self.link.close()
        self.api.stop()
        self.destroy()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="ELE340 distance sensor calibration")
    ap.add_argument("--api-port", type=int, default=DEFAULT_PORT, help="local tool API port (default 8770)")
    App(ap.parse_args().api_port).mainloop()
