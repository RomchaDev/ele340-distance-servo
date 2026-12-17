"""Bring-up of the LinMot and the distance sensor before the first calibration.

    python bringup.py COM5          (the FT232R's port)
    python bringup.py --sim         (the simulator, to try the commands)

Checks the sensor link, the LinMot direction and the um per pulse scale with single moves, which the
calibration app cannot do. A background thread reads the status every 0.2 s, so the control node's
1 s PC watchdog does not stop calibration mode while you type. Ctrl+C or "q" stops the LinMot.
"""

import argparse
import statistics
import threading
import time

from servo_link import ERR_SENSOR_LINK
from servo_link import COMMAND_CALIBRATE, COMMAND_STOP, ServoLink, STATE_NAMES

POLL_S = 0.2
POSITION_TOLERANCE_MM = 0.1

HELP = """commands:
  s                 status once
  w [s]             watch the status for s seconds (default 5); Ctrl+C ends early
  stroke <mm>       usable LinMot stroke (register 21), needed before "cal"
  cal               calibration mode: the LinMot's present position becomes 0
                    (home the drive first: it then stands at its 0 mm, 10 mm from the end stop)
  go <mm>           move to this position (0 .. stroke - 5) at 20 mm/s and wait until it is there
  stop              stop (leaves calibration mode)
  noise [s]         record the voltage for s seconds (default 3): mean, spread, how often it changes
  q                 stop and quit"""


class ArgError(Exception):
    pass


def num(args, default=None):
    """The first argument as a float, or `default` without one; ArgError if missing or not a number."""
    if not args:
        if default is None:
            raise ArgError("a number is missing")
        return default
    try:
        return float(args[0])
    except ValueError:
        raise ArgError(f"not a number: {args[0]}")


class Poller:
    """Reads the status every POLL_S: keeps the watchdog fed, keeps the newest status and the sample rate."""

    def __init__(self, link):
        """Starts the background thread that reads the status every POLL_S."""
        self.link = link
        self.status = None
        self.error = None
        self.rate = 0.0                     # voltage frames per second
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._prev = None                   # (time, sample count)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        """Thread loop: polls the status every POLL_S until close()."""
        while not self._stop.is_set():
            self.poll()
            self._stop.wait(POLL_S)

    def poll(self):
        """Reads the status once and updates the newest status, error and frame rate; returns it, None on failure."""
        try:
            st = self.link.read_status()
        except Exception as e:              # timeout or Modbus exception: show it, keep trying
            with self._lock:
                self.error = str(e)
            return None
        now = time.monotonic()
        with self._lock:
            if self._prev is None:
                self._prev = (now, st.sample_count)
            elif now - self._prev[0] >= 1.0:    # frames per second over at least 1 s
                self.rate = ((st.sample_count - self._prev[1]) & 0xFFFF) / (now - self._prev[0])
                self._prev = (now, st.sample_count)
            self.status, self.error = st, None
        return st

    def close(self):
        """Stops the polling thread."""
        self._stop.set()


def line(p, full=True):
    """The status as one line (state, position, target, voltage, frames/s, sensor link); full adds errors, stroke."""
    st = p.status
    if st is None:
        return f"no status yet ({p.error})" if p.error else "no status yet"
    link = "LOST" if st.errors & ERR_SENSOR_LINK else "ok"
    text = (f"{STATE_NAMES.get(st.state, st.state):<11} pos {st.linmot_mm:6.1f} mm  target {st.cal_target_mm:6.1f}  "
            f"V {st.voltage_v:6.4f}  {p.rate:3.0f} frames/s  link {link}")
    if full:
        text += f"\n  register 9 (errors) = 0x{st.errors:04X}, stroke {st.stroke_mm} mm, curve {st.curve_count or 'none'}"
    return text + (f"  [error: {p.error}]" if p.error else "")


def watch(p, seconds, until=None):
    """Prints the status line in place for `seconds`, or until until(status) holds; Ctrl+C ends early."""
    t_end = time.monotonic() + seconds
    try:
        while time.monotonic() < t_end:
            print("\r" + line(p, full=False), end="   ", flush=True)
            if until is not None and p.status is not None and until(p.status):
                break
            time.sleep(POLL_S)
    except KeyboardInterrupt:
        pass
    print()


def noise(p, seconds):
    """Every new voltage once (by the sample counter); 'changes' counts the sensor's own updates."""
    values, last = [], None
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        st = p.poll()                       # read faster than the poller: the PC sees every frame it can
        if st is not None and st.sample_count != last:
            last = st.sample_count
            values.append(st.voltage_v)
        time.sleep(0.005)
    if len(values) < 2:
        print("no voltage frames")
        return
    changes = sum(1 for a, b in zip(values, values[1:]) if a != b)
    mv = [v * 1000 for v in values]
    print(f"{len(values)} readings in {seconds:.1f} s: mean {statistics.mean(values):.4f} V, "
          f"std {statistics.stdev(mv):.1f} mV, min {min(mv):.1f} mV, max {max(mv):.1f} mV, "
          f"value changed {changes} times ({changes / seconds:.0f}/s; the sensor updates every 28-48 ms, "
          f"so about 26/s at most)")


def run(link):
    """The command loop: runs typed commands until q, EOF or Ctrl+C, then stops the LinMot and closes the link."""
    p = Poller(link)
    print(HELP)
    try:
        while True:
            try:
                parts = input("> ").split()
            except EOFError:
                break
            if not parts:
                continue
            cmd, args = parts[0].lower(), parts[1:]
            try:
                if cmd == "q":
                    break
                elif cmd == "s":
                    p.poll()
                    print(line(p))
                elif cmd == "w":
                    watch(p, num(args, 5.0))
                elif cmd == "stroke":
                    link.set_stroke(num(args))
                    p.poll()
                    print(line(p))
                elif cmd == "cal":
                    link.set_command(COMMAND_CALIBRATE)
                    time.sleep(0.05)
                    st = p.poll()
                    print(line(p))
                    if st is not None and st.state != COMMAND_CALIBRATE:
                        print("not calibrating: set the stroke first, and stop first if it was running")
                elif cmd == "go":
                    mm = num(args)
                    st = p.poll()
                    link.set_cal_target(mm)
                    dist = abs(mm - st.linmot_mm) if st is not None else 0.0
                    watch(p, dist / 20.0 + 3.0,
                          until=lambda s: abs(s.linmot_mm - mm) <= POSITION_TOLERANCE_MM or s.state != COMMAND_CALIBRATE)
                elif cmd == "stop":
                    link.set_command(COMMAND_STOP)
                    p.poll()
                    print(line(p))
                elif cmd == "noise":
                    noise(p, num(args, 3.0))
                elif cmd in ("h", "help", "?"):
                    print(HELP)
                else:
                    print("unknown command; h for help")
            except ArgError as e:
                print(f"{e}; h for help")
            except Exception as e:          # e.g. Modbus exception 3: value rejected (target beyond the stroke)
                print(f"rejected or no answer: {e}")
    except KeyboardInterrupt:
        print()
    finally:
        try:
            link.set_command(COMMAND_STOP)
            print("stopped")
        except Exception as e:
            print(f"could not send stop ({e}); the control node stops calibration 1 s after the last request")
        p.close()
        link.close()


def main():
    """Opens the control node on the given port, or the simulator with --sim, and runs the command loop."""
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("port", nargs="?", help="serial port of the PC link, e.g. COM5")
    ap.add_argument("--sim", action="store_true", help="use the simulator instead of the control node")
    a = ap.parse_args()
    if a.sim:
        from servo_sim import SimServo
        link = SimServo(realtime_factor=1.0)
    elif a.port:
        link = ServoLink(a.port)
    else:
        ap.error("give the port (e.g. COM5) or --sim")
    run(link)


if __name__ == "__main__":
    main()
