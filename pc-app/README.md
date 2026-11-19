# PC app

Python 3.10+ on the PC connected to the control node's USB (FT232R, Modbus RTU, 115200 baud).

    pip install -r requirements.txt

| File | What |
|---|---|
| `bringup.py` | Before the first calibration: `python bringup.py COM5` (or `--sim`). Single LinMot moves and live status, to check the sensor link, the LinMot direction and the um per pulse; voltage noise and how often the sensor value changes. Type `h` for the commands. |
| `calibration_app.py` | Distance sensor calibration: `python calibration_app.py`. Choose the COM port, or "Simulator" to try it without the rig. |
| `api_server.py` | Local tool API of the app (MCP-shaped): while `calibration_app.py` runs, `GET http://127.0.0.1:8770/tools` lists its tools and `POST /tools/<name>` with JSON arguments calls one (status, connect, settings, start/continue/cancel, log, readings, fit, write_curve, ...). The app stays the only owner of the serial port. A future MCP server forwards tools/list and tools/call to these two endpoints. |
| `api_call.py` | Command-line client for the API: `python api_call.py` lists the tools, `python api_call.py status`, `python api_call.py readings '{"n": 200}'`. |
| `calibration.py` | The sweep, round alignment, noise, curve fit and calibration files (no GUI). |
| `servo_link.py` | Modbus link to the control node and the register map (keep in step with `firmware/control-node/comm/modbus_registers.h`). |
| `servo_sim.py` | Simulated control node, LinMot and Sharp sensor with the same interface. |
| `test_calibration.py` | Runs a whole calibration against the simulator in virtual time and checks the result: `python test_calibration.py`. |
| `comm_test.py` | PC side of the communication test (TestComm firmware). |

Calibration procedure and background: [docs/sensor-calibration.md](../docs/sensor-calibration.md). Calibration data are saved to `calibrations/` after every sweep and with the curve after it was written to the control node; keep them, they restore a curve after the flash was erased.

Tip: the FT232R driver waits up to 16 ms before passing received bytes on (latency timer). Setting it to 1 ms (Device Manager, the COM port, Port Settings, Advanced) makes each Modbus request faster; the calibration also works without.
