# PC app

Python 3.10+ on the PC connected to the control node's USB (FT232R, Modbus RTU, 115200 baud).

    pip install -r requirements.txt

| File | What |
|---|---|
| `calibration_app.py` | Distance sensor calibration: `python calibration_app.py`. Choose the COM port, or "Simulator" to try it without the rig. |
| `calibration.py` | The sweep, round alignment, noise, curve fit and calibration files (no GUI). |
| `servo_link.py` | Modbus link to the control node and the register map (keep in step with `firmware/control-node/comm/modbus_registers.h`). |
| `servo_sim.py` | Simulated control node, LinMot and Sharp sensor with the same interface. |
| `test_calibration.py` | Runs a whole calibration against the simulator in virtual time and checks the result: `python test_calibration.py`. |
| `comm_test.py` | PC side of the communication test (TestComm firmware). |

Calibration procedure and background: [docs/sensor-calibration.md](../docs/sensor-calibration.md). Calibration data are saved to `calibrations/` after every sweep and with the curve after it was written to the control node; keep them, they restore a curve after the flash was erased.

Tip: the FT232R driver waits up to 16 ms before passing received bytes on (latency timer). Setting it to 1 ms (Device Manager, the COM port, Port Settings, Advanced) makes each Modbus request faster; the calibration also works without.
