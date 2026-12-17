# PC app

Python 3.10+ on the PC connected to the control node's USB (FT232R, Modbus RTU, 115200 baud).

    pip install -r requirements.txt

| File | What |
|---|---|
| `pid_app.py` | The servo's PC app (PySide6 + pyqtgraph): `python pid_app.py` (`--sim` for the simulator); see below. Tool API on port 8773. |
| `operate_screen.py`, `compare_screen.py`, `step_screen.py`, `calibrate_screen.py` | The four operation modes. |
| `measurements.py` | The data Operate and Compare share: the Measure plan, P1-P5 from the recording, P4 from the second rig (target rig), the plant model (P6) and one measurement per controller, saved at once. |
| `worker.py` | The thread that owns the serial link: status polling, Operate runs (and the target rig during Measure), step runs, the controller list, calibration. |
| `setup_widgets.py`, `errors_window.py`, `ui.py` | Controller settings form and dialog; the errors window; look and small widgets. |
| `bringup.py` | Before the first calibration: `python bringup.py COM5` (or `--sim`). Single LinMot moves and live status, to check the sensor link, the LinMot direction and the um per pulse; voltage noise and how often the sensor value changes. Type `h` for the commands. |
| `api_server.py`, `api_call.py` | Local tool API: while `pid_app.py` runs, `GET http://127.0.0.1:8773/tools` lists its tools and `POST /tools/<name>` with JSON arguments calls one; the app stays the only owner of the serial port. `python api_call.py` lists the tools, `python api_call.py status` calls one. |
| `pid_metrics.py` | The targets P1-P6 and the metrics of a step (no GUI); `test_pid_metrics.py` checks them. |
| `control_model.py` | The plant model behind P6: phase margins and the target-motion amplification of a controller's gains, and the plant file (`variants.json`) that Step response writes. `python control_model.py --selftest`. |
| `step_fit.py` | Plant model of the step test and its fit (scipy `curve_fit`) (no GUI); `test_step_fit.py` checks it. |
| `calibration.py` | The sweep, round alignment, noise, curve fit and calibration files (no GUI); `test_calibration.py` runs a whole calibration against the simulator. |
| `servo_link.py` | Modbus link to the control node, the register map, the error ids and the recorder's readers (keep in step with `firmware/control-node/comm/modbus_registers.h`). |
| `servo_sim.py` | Simulated control node, LinMot and Sharp sensor with the same interface (zero, open loop, running mode with the firmware's controllers, recorder, error bits); the plant comes from the model. |
| `comm_test.py` | PC side of the communication test (TestComm firmware). |

Calibration data are saved to `calibrations/` after every sweep and with the curve after it was written to the control node; keep them, they restore a curve after the flash was erased.

Tip: the FT232R driver waits up to 16 ms before passing received bytes on (latency timer). Setting it to 1 ms (Device Manager, the COM port, Port Settings, Advanced) makes each Modbus request faster; the calibration also works without.

## Servo app (`pid_app.py`)

The servo also runs without it (firmware README, "Operator panel").

    python pid_app.py             # opens maximised; connects to the control node by itself
    python pid_app.py --sim       # simulator with the model's plant
    python pid_app.py --size 1280x720 --data D:/servo-data

`--data` is the folder for operate logs, measurements, step runs and models (default `pc-app/data`).

**Top bar:** "Operation mode" (Operate, Compare, Step response, Calibrate; switching only while nothing runs), the
control node's port (the app connects to its FTDI adapter, VID 0403, whenever it is plugged in), state, distance and
LinMot position, and **Rig…**: the stroke and "Take zero here (drive homed)", which writes the stroke and makes the
LinMot's position the zero (only while stopped; the sensor node's USER button, held 3 s, does the same). The State
badge turns red while an error that blocks running or holds is active or occurred since the last Clear, orange for
warnings only; a click opens the errors window (`errors_window.py`): every id by name, active ones first, then
"occurred hh:mm:ss, cleared" until Clear (which also clears the node's latched register 231), plus the PC's own entries.
The ids and texts are `ERRORS` in `servo_link.py`.

**Operate** runs the servo until Stop: desired distance (300-1000 mm, sent at once while running), the controller (the
list stored in the control node, e.g. "1: Kalman + Smith, Kp 8"; a choice is sent at once, also while running; Edit,
Add and Delete only while stopped; the app keeps no copy of the list and refuses a controller that repeats another's
settings) and Start/Stop. Start is refused with the blocking errors named. A start on the control node's USER
button puts the app into the same running state (at the node's setpoint, Operate shown); a stop there ends it normally. Charts of the last 30 s (distance and
setpoint; speed command); the banner shows the most severe active error with what to do. Every session is logged to
`data/operate/<date>/session-<HH-MM-SS>.csv` (t_s, setpoint_mm, distance_mm, deviation_mm, linmot_mm, speed_cmd_mm_s,
state, errors; control node times). Stop leaves the slider where it is; "Return to start" drives it back to 0 mm. The
collapsible **Targets** card shows P1-P6 of the selected controller and Measure.

**Targets P1-P6** (`TARGETS` in `pid_metrics.py`, at 450-550 mm): P1 rise time ≤ 0.3 s, P2 overshoot ≤ 5 mm, P3
settling ≤ 1 s, P4 steady lag ≤ 8 mm behind a target at 30 mm/s and ≤ 25 mm at 100 mm/s, P5 steady error ≤ 3 mm and
speed jitter ≤ 10 mm/s, P6 phase margin ≥ 45° at the design delay and ≥ 30° at the largest, target amplification ≤ 1.4.
**Measure** works at any target distance from 380 to 1050 mm (slider at 0 mm): the servo holds 50 mm short of the
target (at least 350 mm) for 13 s (P5 from the last 10 s), steps 50 mm closer and back, 4 s each (P1-P3, the worse of
the two steps, from the own travel: exact for a fixed target). **P4** needs a second servo, the target rig (control
node with the `TARGET_RIG_BUILD` firmware), whose platform carries the target, on another FTDI port: Measure then
continues with the setpoint 200 mm short of the target and drives the target rig open loop: 190 mm closer, away at
30 mm/s for 3 s (P4a), closer again, away at 100 mm/s for 1.8 s (P4b), back to its zero (about 40 s in all). P4 is the
mean of distance minus setpoint over the last 1 s of each move away, from the own reading shifted by the 70 ms dead
time; a move counts only if the own platform followed. Without a target rig Measure ends after the steps and P4 shows
"–". Plug in the servo's own control node first: the app connects to the first FTDI port it finds, and takes any other
as the target rig. P6 comes from the model with the controller's gains, so it shows also without a measurement. Every
run is also appended to `runs.jsonl` in the measurements folder (settings, hold distance, results, the model's P6 and
the target rig's moves). Each target's definition is its tooltip.

**Measurements** (`measurements.py`): one per controller, saved after every Measure to
`data/measurements/<settings>.json` (e.g. `kalman-smith_kp8_ti0_td0_sa450.json`; the simulator's in
`measurements/simulator/`). Measuring again replaces it. Operate and Compare show the same data.

**Compare:** the controller dropdown, its settings inline (Save writes them into the selected controller, Save as new
adds them to the list; both only while stopped and not when the settings equal another controller's; Revert), Measure
(as on Operate), and the stored measurements with a checkbox each; Clear deletes them. Right: the two steps of each
ticked measurement (distance from the own travel, setpoint dashed; speed command) and the targets as rows with a column
per controller (✓/✗).

**Step response** measures the plant P(s) = K e^(−τs)/s from speed command u to distance y. With the target 370-530 mm from the sensor (slider at 0 mm): speed, travel and the number of runs, Start.
Each run starts at 0 mm (command 4, open loop): the control node records every 10 ms frame, 1 s still, the speed step
(its time stamped by the firmware), braking before the travel, back to 0 mm. Each run is fitted (y = y₀ for t < τ,
y₀ − K u (t − τ) after) on the points up to the stop, and the pulse count likewise (τ_p, the firmware's acceleration
ramp), so τ − τ_p is the delay after the pulses. Runs are saved to `data/step/<date>/run-<n>-v<speed>.json`; Open adds
saved ones. The chart overlays the ticked runs (distance change over t, each fit dashed, the mean in black); the Plant
card shows K and τ (after the pulses) as mean ± std. **Use for the model** (3 runs or more) runs
`control_model.design` into `data/model/<date>/`: P6 and the simulator (at the next connect) then use it.

**Calibrate** runs the sensor calibration: nearest and farthest distance and the step,
Start, then Continue after each instruction; the curve and its error over the distance; Write to control node.

**Tool API** (`python api_call.py` lists them): status, ports, connect, disconnect, stop, rig_zero (stroke), mode,
op_start, op_stop, op_setpoint, op_home, op_state, op_measure, op_measure_p4 (P4 only, needs the target rig), op_controller, setups, setup_write, setup_delete,
measurements, compare_state, compare_form, compare_show, step_state, step_start, step_open, step_clear,
step_use_model, errors, errors_clear, errors_window, cal_state, cal_start, cal_continue, cal_cancel, cal_load, cal_fit,
cal_write, sim_target and sim_target_motion (simulator), window, screenshot, log, quit. op_start, op_measure, op_measure_p4,
step_start and cal_continue move the rig: only with a person at it.
