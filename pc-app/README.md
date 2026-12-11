# PC app

Python 3.10+ on the PC connected to the control node's USB (FT232R, Modbus RTU, 115200 baud).

    pip install -r requirements.txt

| File | What |
|---|---|
| `bringup.py` | Before the first calibration: `python bringup.py COM5` (or `--sim`). Single LinMot moves and live status, to check the sensor link, the LinMot direction and the um per pulse; voltage noise and how often the sensor value changes. Type `h` for the commands. |
| `api_server.py` | Local tool API of the apps (MCP-shaped): while `pid_app.py` runs, `GET http://127.0.0.1:8773/tools` lists its tools and `POST /tools/<name>` with JSON arguments calls one (status, op_start, op_controller, cal_start, cal_continue, cal_write, ...). The app stays the only owner of the serial port. A future MCP server forwards tools/list and tools/call to these two endpoints. |
| `api_call.py` | Command-line client for the API: `python api_call.py` lists the tools, `python api_call.py status`, `python api_call.py readings '{"n": 200}'`; `--port 8771 ...` talks to `step_app.py`. |
| `step_app.py` | Open-loop step response of the plant (PySide6 + pyqtgraph): `python step_app.py` (`--sim` for the simulator). Measures, fits K and τ, compares runs; see below. Tool API on port 8771. |
| `pid_app.py` | The main app (PySide6 + pyqtgraph): `python pid_app.py` (`--sim` for the simulator). **Operate**: run the servo, choose, edit, add and delete controllers in the node's list, Measure against the targets. **Compare** (`compare_screen.py`): the selected controller's settings, Measure, and the measured controllers side by side. **Calibrate** (`calibrate_screen.py`): the sensor sweep, the curve and storing it in the control node. Tool API on port 8773. |
| `pid_metrics.py` | Metrics of the closed-loop tests (no GUI); `test_pid_metrics.py` checks them with synthetic responses. |
| `control_model.py` | Controller design from the step runs: SIMC gains and variants, stability margins, pole-placement comparison, simulation of the firmware's PID. `python control_model.py --runs data/step/<date>`; procedure in `docs/control-tuning-procedure.md`. |
| `step_fit.py` | Plant model of the step test, the fit (scipy `curve_fit`), settle detection and stroke check (no GUI). |
| `test_step_fit.py` | Checks `step_fit.py` with synthetic step responses: `python test_step_fit.py`. |
| `calibration.py` | The sweep, round alignment, noise, curve fit and calibration files (no GUI). |
| `servo_link.py` | Modbus link to the control node, the register map and the ring recorder's readers (`upload_recording`, `RecStream`) (keep in step with `firmware/control-node/comm/modbus_registers.h`). |
| `servo_sim.py` | Simulated control node, LinMot and Sharp sensor with the same interface: the stroke write takes the zero, open-loop mode (command 4), running mode (command 1) with the firmware's PID, the recorder; the plant of the rig (K 1.017, dead time 48 ms with the sensor's hold, frame noise and drift, from `control_model.py`). |
| `test_calibration.py` | Runs a whole calibration against the simulator in virtual time and checks the result: `python test_calibration.py`. |
| `comm_test.py` | PC side of the communication test (TestComm firmware). |

Calibration procedure and background: [docs/sensor-calibration.md](../docs/sensor-calibration.md). Calibration data are saved to `calibrations/` after every sweep and with the curve after it was written to the control node; keep them, they restore a curve after the flash was erased.

Tip: the FT232R driver waits up to 16 ms before passing received bytes on (latency timer). Setting it to 1 ms (Device Manager, the COM port, Port Settings, Advanced) makes each Modbus request faster; the calibration also works without.

## Step response (`step_app.py`)

Measures the plant P(s) = K e^(−τs) / s (lecture 11-04) from speed command u [mm/s] to measured distance y [mm]
(plan: [docs/control-design-plan.md](../docs/control-design-plan.md), section 4). Needs the control-node firmware with
open-loop mode (command 4) and the recorder (registers 62-187).

    python step_app.py            # choose the COM port, Connect
    python step_app.py --sim      # simulator (K 0.98, dead time 55 ms, lag 15 ms, sensor hold 38 ms, 2.5 mm noise)

The panel on the right walks through the steps, the current one is highlighted:

0. **Set up the rig**: press Home on the drive, put the target about 400-500 mm in front of the sensor (the dot turns
   green), keep a hand near SW1, tick "Drive homed and target placed". Ticking writes the stroke, which makes the
   LinMot's position the zero with soft limits 0 to stroke − 5 mm (the control node accepts it only while stopped);
   the runs do not write it again. Untick and tick after homing again.
1. **New run**.
2. **Speed and travel**: the speed step u (10-200 mm/s), the travel limit and the stroke. The stroke check shows how much
   travel the run needs (ramp, dead time, the hold time at constant speed, braking) and blocks Run with the maximum
   usable speed if it does not fit.
3. **Run**: command 4 (needs the stroke from step 0), the control node starts recording (one sample per 10 ms frame: time, distance, voltage, LinMot
   position, speed), 1 s baseline, the speed step (the firmware stamps its exact time), then the app polls live until
   the distance falls at a constant speed for the hold time and measures on for up to 1 s more. Then speed 0, the
   recording is uploaded, the LinMot returns to 0 mm and the mode is left. If the travel ends first, the app says the
   stroke was too short for this speed. **STOP** (top right) sends command 0 at any time.
4. **Fit**: the equation is shown (y = y₀ for t < τ, y₀ − K u (t − τ) for t ≥ τ); the starting point (K, τ, y₀) comes
   from the data (Auto) and can be edited; Fit runs least squares on the recorded points up to the stop command
   (t = 0 when the control node received the step).
5. **Results**: K, τ and y₀ with ±1σ, RMS residual, R², points, and the same fit of the firmware's pulse count: τ_p holds
   the firmware's 2000 mm/s² ramp (about u / 4000 s), so τ − τ_p is what happens after the pulses (drive, sensor,
   filter, ADC, RS-422).

Every run is saved to `data/step/<date>/run-<n>-v<speed>.json` (recording, live polls, settings, fit) and today's runs
are loaded at start; Open loads older ones. Click a run to see it; tick several to overlay them (y − y₀ over t). The
comparison table (mean ± std below it) exports to CSV, the plots to PNG. Checkboxes show or hide the measured points,
the fitted curve, the residuals, the LinMot motion and the speed plot.

Tool API (`python api_call.py --port 8771` lists them): status, ports, connect, disconnect, stop, target_check (homed),
new_run (speed, travel_limit, ...), start_run, run_state, runs, run_data, fit (id, K, tau, y0), select,
overlay (ids), show, save, load, export_table, export_plot, screenshot (path, part), log, quit. `start_run` moves the
rig: only with a person at it.

τ is the lecture's dead time: where the ramp's line crosses y₀. A short lag of the drive or the sensor (a few tens of
ms) cannot be told apart from a dead time with the sensor's ~2.5 mm noise and 10 ms frames (on the rig, free fits gave
any lag from 0 to 88 ms), so the model has none and the lag ends up in τ. Run files with an older fit (with a time
constant T) are fitted again when they are loaded.

## Servo app (`pid_app.py`): Operate, Compare and Calibrate

The PC application of the servo. The servo also runs without it (firmware README, "Operator panel").

    python pid_app.py             # opens maximised; connects to the control node by itself
    python pid_app.py --sim       # simulator with the rig's plant (K 1.08, dead time, sensor noise and steps)
    python pid_app.py --size 1280x720

- **Top bar**: Operate / Compare / Calibrate, the control node's port (the app connects to the control node's FTDI
  USB-serial adapter, VID 0403, whenever it is plugged in, and retries every 1.5 s), state, distance, LinMot position,
  and the setup: stroke,
  "Drive homed, target fixed" (press Home and fix the target first; ticking writes the stroke, which makes the
  LinMot's position the zero) and the reachable setpoints (mean distance of the last second with the LinMot at 0 mm).

**Operate** runs the servo until Stop. Inputs: desired distance (300-1000 mm; a change while running is sent at
once), the controller (a dropdown of the list stored in the control node, shown as id, parts and Kp, e.g. "1:
Kalman + Smith, Kp 8"; a choice is sent at once, also while running; Edit, Add and Delete open a dialog with the parts
Kalman filter / Smith predictor and the gains, only while stopped; the app keeps no copy of the list) and Start/Stop; Start needs
the written stroke, the sensor link and no e-stop. It shows rolling charts of the last 30 s (distance and setpoint; speed command)
and the targets P1-P6 with limit and the last measured value (Measure, below). The banner shows the control node's most severe active error with what to do (blocking ones red, holding ones orange:
too close, too far, out of reach); a refused or stopped run names the blocking errors; messages go to the status bar.
**Errors:** the State badge turns red while an error that blocks running or holds is active or occurred since the last
Clear, orange for warnings only; a click opens the errors window (`errors_window.py`): every id by name, active ones
first with the time first seen, then "occurred hh:mm:ss, cleared" until Clear (which also clears the node's latched
register 231), plus the PC's own entries (connection lost). The ids, names and texts are `ERRORS` in `servo_link.py`
(docs/error-handling.md). Every
Start-Stop session is logged to
`data/operate/<date>/session-<HH-MM-SS>.csv` (t_s, setpoint_mm, distance_mm, deviation_mm, linmot_mm, speed_cmd_mm_s,
state, errors) from the recorder stream, so the times are the control node's. Stop leaves the slider where it is;
"Return to start" drives it back to 0 mm.

**Quantitative targets P1-P6** (report; one table, `TARGETS` in `pid_metrics.py`), all at a desired distance of 450-550 mm: P1 rise time ≤ 0.3 s, P3 settling ≤ 1 s (50 mm step);
P2 overshoot ≤ 5 mm (after a 50 mm step or after a moving target stops); P4 steady lag ≤ 8 mm behind a target at a
constant 30 mm/s and ≤ 25 mm at 100 mm/s; P5 steady-state error ≤ 3 mm (step test) and speed jitter ≤ 10 mm/s (free
run, target still); P6 phase margin ≥ 45° at the design delay and ≥ 30° at the largest delay (`tau_worst` in
variants.json: largest raw τ + Ts/2), for the flagship (Smith part) at the residual delay (7.5 / 27.5 ms),
and the worst amplification of target motion ≤ 1.4 (`control_model.target_peak`). P4 and P6 come from
the gains: P4 from a simulation of a target at a constant 30 and 100 mm/s at 500 mm (sensor noise and output steps,
mean error over the last 1 s of a 3 s move), P6 from the margins. **Measure** (Operate) opens a dialog that shows the
target's distance from the sensor with the slider at 0 mm; Measure is enabled at 520-665 mm (so that 450 and 500 mm are
reachable). The servo then holds 500 mm for 10 s with the target still
(P5 from 3 s on), steps to 450 mm and back to 500 mm, 4 s each, and stops (about 21 s, logged like any session). P1-P3
are the worse of the two steps, from the own travel (exact for a fixed target, no sensor noise); P4 and P6 come from the
model with the gains in the firmware. A target moved by hand is not measured: the hand's speed and stops cannot be
repeated. Each target's definition is its tooltip.

**Compare** measures the controllers and puts them side by side. Left: the controller dropdown (the node's list, as
on Operate), its settings inline (parts and gains; Save writes them into the selected controller, Save as new adds
them to the list and selects it, Revert goes back to the firmware's; only while stopped), and Measure (the same
sequence and dialog as on Operate, for the selected controller). Below, the measurements: the latest one of each
controller id (measuring again replaces it), each with a checkbox that shows or hides it in the chart and the table;
Clear forgets them all. Right: the two steps of each shown measurement (distance from the own travel, setpoint dashed;
speed command) and a table with the targets P1-P6 as rows and a column per shown controller (✓/✗). Rig measurements
are kept in `data/compare/measurements.json`, simulator ones only while the app runs.

**Calibrate** runs the sensor calibration (docs/sensor-calibration.md): nearest and farthest distance and the step,
Start, then Continue after each instruction; the curve and its error over the distance; Write to control node.

Tool API (`python api_call.py` lists them): status, ports, connect, disconnect, stop, setup_check (homed, stroke),
screen (operate|compare|calibrate), op_start (setpoint), op_stop, op_setpoint, op_home, op_state, op_controller (id), op_measure,
setups, setup_write (id, kalman, smith, Kp, Ti, Td, Tf, sigma_a, select), setup_delete (id), compare_state, compare_show (id, on), errors, errors_clear, errors_window, cal_state, cal_start, cal_continue, cal_cancel, cal_load, cal_fit, cal_write, sim_target (mm) and
sim_target_motion (on, amplitude, period) for the simulator, window (w, h), screenshot (path, part: window|operate_plot|compare), log, quit. op_start,
op_measure and cal_continue move the rig: only with a person at it.
