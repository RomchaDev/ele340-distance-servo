"""Error-path tests on the assembled system (normal firmware), printed as a timeline.

    python errtest.py watch SECONDS     poll every 50 ms, print every change of state / link / counters
    python errtest.py wd                calibrate, move towards 50 mm, stop polling for 2 s halfway
    python errtest.py estop SECONDS     calibrate, shuttle 5 <-> 55 mm; press SW1 meanwhile
"""
import sys
import time
sys.path.insert(0, r"C:\personal\ele340-distance-servo\pc-app")
from servo_link import ServoLink, COMMAND_CALIBRATE, COMMAND_STOP, STATE_NAMES

l = ServoLink("COM7")
t0 = time.monotonic()


def snap():
    r = l._read(0, 25)
    return dict(state=STATE_NAMES.get(r[5], r[5]), cmd=r[1], reg9=f"0x{r[9]:04X}", lost=r[10], rxerr=r[11],
                pcerr=r[12], tmo=r[15], failed=r[16], pos=round((r[21] - 0x10000 if r[21] >= 0x8000 else r[21]) / 10, 1))


def log(msg):
    print(f"{time.monotonic() - t0:7.2f} s  {msg}", flush=True)


def watch(seconds, keys=("state", "reg9", "lost", "rxerr", "pcerr", "failed")):
    last = None
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        try:
            s = snap()
        except Exception as e:
            log(f"no answer ({e})")
            time.sleep(0.05)
            continue
        key = tuple(s[k] for k in keys)
        if key != last:
            log(s)
            last = key
        time.sleep(0.05)


def start_cal():
    l.set_stroke(60)
    time.sleep(0.1)
    l.set_command(COMMAND_CALIBRATE)
    time.sleep(0.2)
    log(snap())


mode = sys.argv[1]
try:
    if mode == "watch":
        watch(float(sys.argv[2]))
    elif mode == "wd":
        start_cal()
        l.set_cal_target(50.0)
        while snap()["pos"] < 10.0:
            time.sleep(0.05)
        log(f"at {snap()['pos']} mm: PC stops polling for 2.0 s")
        time.sleep(2.0)
        s = snap()
        log(f"PC back: {s}")
        time.sleep(1.0)
        log(f"1 s later: pos {snap()['pos']} mm (must not have moved)")
    elif mode == "estop":
        start_cal()
        t_end = time.monotonic() + float(sys.argv[2])
        target = 55.0
        l.set_cal_target(target)
        last = None
        while time.monotonic() < t_end:
            s = snap()
            if (s["state"], s["cmd"]) != last:
                log(s)
                last = (s["state"], s["cmd"])
            if s["state"] == "calibrating" and abs(s["pos"] - target) <= 0.2:
                target = 5.0 if target > 30 else 55.0
                l.set_cal_target(target)
            time.sleep(0.05)
        log(f"end: {snap()}")
finally:
    try:
        l.set_command(COMMAND_STOP)
    except Exception:
        pass
    l.close()
