"""Missed deadlines per operation: counts before and after a 45 s run of the flagship with the target on its stand on
the 60 cm line (rest_check.py 450), and the difference."""
import subprocess, sys, json
from api import api
NAMES = ("SENSOR_LINK VOLTAGE ACCELERATION SENSOR_STATUS PANEL_REQUEST PC_LINK SETPOINT_REG COMMAND_REG CONTROLLER_REG "
         "STROKE_REG CAL_TARGET_REG TEST_SPEED_REG REC_CONTROL_REG REC_INDEX_REG CURVE_REG ERRORS_CLEAR_REG CONTROL_LOOP "
         "CALIBRATION OPEN_LOOP LINMOT CONTROLLER_STORE USER_BUTTON PANEL_STATE ESTOP_STATE HEALTH_CHECK").split()
a = api("missed", 8773)["result"]
subprocess.call([sys.executable, "rest_check.py", "450"])
b = api("missed", 8773)["result"]
d = {n: y - x for n, x, y in zip(NAMES, a, b) if y != x}
print("missed during the run:", json.dumps(d), flush=True)
