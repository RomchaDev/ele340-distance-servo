"""Sensor-step sweep: python stepsweep.py NAME [speed mm/s]. The slider must stand at its zero (homed / Return to
start) and the target be fixed. Open loop: +speed to 200 mm, -speed back to 0, recorded every 10 ms (t, distance,
voltage, LinMot, speed) into pc-app/data/sensor-steps/<date>/sweep-NAME.csv."""
import csv, datetime, sys, time
from pathlib import Path
sys.path.insert(0, r"C:\personal\ele340-distance-servo\pc-app")
from servo_link import ServoLink, RecStream, COMMAND_OPEN_LOOP, COMMAND_STOP, REC_COLUMNS

name = sys.argv[1]
v = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
out = Path(r"C:\personal\ele340-distance-servo\pc-app\data\sensor-steps") / str(datetime.date.today()) / f"sweep-{name}.csv"
out.parent.mkdir(parents=True, exist_ok=True)
link = ServoLink("COM7", timeout_s=0.2)
st = link.read_status()
if st.state != 0:
    sys.exit(f"not stopped: state {st.state}")
print(f"start: distance {st.distance_mm} mm, LinMot {st.linmot_mm} mm (taken as zero)")
link.set_stroke(210)                        # zero here, soft limits 0 .. 205 mm
link.set_test_speed(0)
link.set_command(COMMAND_OPEN_LOOP)
time.sleep(0.05)
if link.read_status().state != 4:
    sys.exit("open loop refused")
stream = RecStream(link)
link.rec_start()
rows = []


def run(speed, until, timeout):
    link.set_test_speed(int(speed))
    t0 = time.time()
    while time.time() - t0 < timeout:
        r, _ = stream.poll()
        rows.extend(r)
        if until(link.read_status()):
            break
        time.sleep(0.05)
    link.set_test_speed(0)


try:
    run(0, lambda s: False, 2.0)
    run(v, lambda s: s.linmot_mm >= 200.0, 200.0 / v + 5)
    run(0, lambda s: False, 2.0)
    run(-v, lambda s: s.linmot_mm <= 0.5, 200.0 / v + 5)
    run(0, lambda s: False, 2.0)
finally:
    link.set_test_speed(0)
    link.set_command(COMMAND_STOP)
    for _ in range(20):
        r, _ = stream.poll(max_windows=8)
        rows.extend(r)
        if stream.next >= stream.total:
            break
    link.rec_stop()
    link.close()
with open(out, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(REC_COLUMNS)
    w.writerows(rows)
print(f"{len(rows)} samples ({stream.lost} lost) -> {out}")
