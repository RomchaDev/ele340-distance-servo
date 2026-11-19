# PC app

Python 3.10+ on the PC connected to the control node's USB (FT232R, Modbus RTU, 115200 baud).

    pip install -r requirements.txt

| File | What |
|---|---|
| `bringup.py` | Before the first calibration: `python bringup.py COM5` (or `--sim`). Single LinMot moves and live status, to check the sensor link, the LinMot direction and the um per pulse; voltage noise and how often the sensor value changes. Type `h` for the commands. |
| `calibration_app.py` | Distance sensor calibration: `python calibration_app.py`. Choose the COM port, or "Simulator" to try it without the rig. |
| `api_server.py` | Local tool API of the app (MCP-shaped): while `calibration_app.py` runs, `GET http://127.0.0.1:8770/tools` lists its tools and `POST /tools/<name>` with JSON arguments calls one (status, connect, settings, start/continue/cancel, log, readings, fit, write_curve, ...). The app stays the only owner of the serial port. A future MCP server forwards tools/list and tools/call to these two endpoints. |
| `api_call.py` | Command-line client for the API: `python api_call.py` lists the tools, `python api_call.py status`, `python api_call.py readings '{"n": 200}'`; `--port 8771 ...` talks to `step_app.py`. |
| `step_app.py` | Open-loop step response of the plant (PySide6 + pyqtgraph): `python step_app.py` (`--sim` for the simulator). Measures, fits K and τ, compares runs; see below. Tool API on port 8771. |
| `pid_app.py` | Closed-loop PID tests (PySide6 + pyqtgraph): `python pid_app.py` (`--sim` for the simulator). Gains with live stability margins, setpoint step, moving target, free run, metrics against the simulation, comparison of runs; see below. Tool API on port 8773. |
| `pid_metrics.py` | Metrics of the closed-loop tests (no GUI); `test_pid_metrics.py` checks them with synthetic responses. |
| `control_model.py` | Controller design from the step runs: SIMC gains and variants, stability margins, pole-placement comparison, simulation of the firmware's PID. `python control_model.py --runs data/step/<date>`; procedure in `docs/control-tuning-procedure.md`. |
| `step_fit.py` | Plant model of the step test, the fit (scipy `curve_fit`), settle detection and stroke check (no GUI). |
| `test_step_fit.py` | Checks `step_fit.py` with synthetic step responses: `python test_step_fit.py`. |
| `calibration.py` | The sweep, round alignment, noise, curve fit and calibration files (no GUI). |
| `servo_link.py` | Modbus link to the control node and the register map (keep in step with `firmware/control-node/comm/modbus_registers.h`). |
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

## PID tests (`pid_app.py`)

Closed-loop tests of the controller with the gains chosen in the app. Needs the control-node firmware with running
mode (command 1) and the gain registers 52-59 (Kp, Ti, Td, Tf), open-loop mode for the way back, and the recorder.

    python pid_app.py             # choose the COM port, Connect
    python pid_app.py --sim       # simulator with the rig's plant (K 1.017, dead time 48 ms, sensor noise and drift)

0. **Set up the rig**: Home, target fixed about 700-800 mm from the sensor (green dot), so that setpoints of 600-750 mm
   need 0-200 mm of LinMot travel. Ticking "Drive homed and target placed" writes the stroke (the zero).
1. **Controller**: a preset from the newest `data/model/<date>/variants.json` (`control_model.py`) or Kp, Ti, Td by
   hand (Tf is fixed at 50 ms). The stability margins update on every edit: phase margin, gain margin, crossover,
   delay margin at the design dead time, and the phase margin at a pessimistic dead time (mean + 2σ + Ts/2); green
   ≥ 45°, orange 30-45°, red < 30°.
2. **Test**: setpoint step r₀ → r₁ (1 s before, 5 s after); moving target (setpoint ramp r₀ → r₁ at a speed, 1 s hold,
   ramp back; the error to a moving setpoint equals that to a moving target); free run (8 s at r₀ while a
   person moves the target). The app checks that the setpoints need LinMot travel inside 0-205 mm.
3. **Run**: gains and r₀ are written, running starts and waits until the mean distance over 0.5 s is within 3 mm of r₀ and the LinMot stands still, the
   control node records the test, the app uploads the recording (the setpoint comes from the app's own writes, its
   first write timed by REG_REC_EVENT_MS), stops and drives the LinMot back to 0 mm (open loop at −100 mm/s). STOP
   (top right) sends command 0 at any time; an e-stop, a lost mode or a link error aborts with command 0.
4. **Metrics**, measured / simulated (`control_model.simulate` with the run's gains, the plant at the mean dead time,
   no noise): step: rise time 10-90 %, overshoot, settling time into ±max(5 % of the step, 2 mm), steady-state error
   (last 1 s), IAE; moving target: max and mean |e| on the ramps, e 1 s after the first ramp; free run: std of e and
   of the speed command (no simulation: the target's motion is unknown).

The plots show distance and setpoint (with the simulation), the recorded speed command and the LinMot's pulse rate,
and the error; ticking runs in the list overlays them; the "Comparison table" tab lists all runs (gains, margins,
metrics measured / simulated) and exports to CSV. Runs are saved to `data/pid/<date>/run-<n>-<type>.json` (recording,
setpoint schedule, gains, margins, metrics) and today's runs are loaded at start.

Tool API (`python api_call.py --port 8773` lists them): status, ports, connect, disconnect, stop, setup_check (homed,
stroke), presets, set_gains (Kp, Ti, Td [s] or preset) and margins (both return the margins), new_test (type,
r0, r1, speed), start_test, test_state, runs, run_data, select, overlay, show, tab, export_table, export_plot,
screenshot (path, part), log, quit. `start_test` moves the rig: only with a person at it.
