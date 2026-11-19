"""Moves the LinMot back and forth (5 <-> 55 mm, calibration mode, 20 mm/s) for SECONDS, then stops."""
import sys
import time
sys.path.insert(0, r"C:\personal\ele340-distance-servo\pc-app")
from servo_link import ServoLink, COMMAND_CALIBRATE, COMMAND_STOP

seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 60
l = ServoLink("COM7")
try:
    l.set_stroke(60)
    time.sleep(0.1)
    l.set_command(COMMAND_CALIBRATE)
    time.sleep(0.2)
    if l.read_status().state != 3:
        raise SystemExit("not calibrating")
    t_end = time.monotonic() + seconds
    target = 55.0
    l.set_cal_target(target)
    while time.monotonic() < t_end:
        st = l.read_status()
        if abs(st.linmot_mm - target) <= 0.2:
            target = 5.0 if target > 30 else 55.0
            l.set_cal_target(target)
        time.sleep(0.1)
    l.set_cal_target(0.0)
    t = time.monotonic()
    while abs(l.read_status().linmot_mm) > 0.2 and time.monotonic() - t < 5:
        time.sleep(0.1)
finally:
    l.set_command(COMMAND_STOP)
    print("stopped at", l.read_status().linmot_mm, "mm")
    l.close()
