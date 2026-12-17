"""Modbus RTU link to the control node, and its register map (firmware/control-node/comm/modbus_registers.h).

All access goes through one lock, so the GUI's status poll and the calibration thread can share the port.
"""

import struct
import threading
import time
from dataclasses import dataclass

import minimalmodbus

BAUD = 115200
SLAVE_ADDRESS = 1

# Register map; keep in step with modbus_registers.h
REG_SETPOINT = 0
REG_COMMAND = 1             # 0 stop, 1 run, 3 calibrate, 4 open loop (step test)
REG_CONTROLLER = 2          # selected controller, 1..CTRL_SLOTS
REG_DISTANCE = 3            # [mm]
REG_DEVIATION = 4
REG_STATE = 5               # 0 stopped, 1 running, 2 stop button SW1, 3 calibrating, 4 open loop
REG_ERRORS = 9              # active errors and warnings, one bit each (ERRORS)
REG_VOLTAGE = 17            # [0.1 mV] at PB1
REG_SAMPLE_COUNT = 18       # +1 per voltage frame, wraps at 65536
REG_LINMOT_POSITION = 19    # [0.1 mm], signed
REG_CAL_TARGET = 20         # [0.1 mm]
REG_STROKE = 21             # [mm]
REG_CURVE_COUNT = 22        # 3-11, 0 = not calibrated; writing it stores the curve
REG_CURVE_INPUT = 23        # 0 = voltage, 1 = 1 / voltage
REG_CURVE_OFFSET = 24       # float, high word first
REG_CURVE_SCALE = 26
REG_CURVE_COEF = 28         # 11 floats
CURVE_MAX_COEFS = 11
REG_SETUPS = 50             # controller list: CTRL_SLOTS x SETUP_REGS (setup_regs), writable only while stopped
CTRL_SLOTS = 5              # ids 1..5
SETUP_REGS = 11             # flags, then floats Kp [1/s], Ti [s], Td [s], Tf [s], sigmaA [mm/s^2]
SETUP_USED, SETUP_KALMAN, SETUP_SMITH = 0x1, 0x2, 0x4   # flags; 0 = deleted
REG_TEST_SPEED = 105        # open-loop test speed [mm/s], signed, -200..200
REG_SPEED_COMMAND = 106     # speed commanded to the LinMot [mm/s], signed, read only
REG_REC_CONTROL = 107       # recorder: write 1 = start (clears, time 0 = now), 0 = stop; reads 1 while recording
REG_REC_COUNT = 108         # samples recorded since the start, uint16, wraps; the ring keeps the last REC_CAPACITY
REG_REC_EVENT_MS = 109      # ms from the start of the last PC write of the test speed or setpoint (wraps); 0xFFFF = none
REG_REC_INDEX = 110         # absolute sample number (wrapping like REC_COUNT) of the first sample of the window
REG_REC_WINDOW = 111        # 111..230: REC_WINDOW_SAMPLES samples x REC_SAMPLE_REGS registers from REG_REC_INDEX
REG_ERRORS_LATCHED = 231    # errors since the PC cleared them; writing clears the bits written
REG_MISSED_DEADLINES = 232  # + OP_ID
REC_CAPACITY = 800          # ring of the last 800 samples (one per 10 ms frame: 8 s)
REC_SENTINEL = 0xFFFF       # t_ms of a sample that is not available (not recorded yet, or overwritten)
REC_WINDOW_SAMPLES = 24
REC_SAMPLE_REGS = 5         # t [ms], distance [0.1 mm] (0x8000 = none), voltage [0.1 mV], LinMot [0.1 mm], speed [mm/s]
REC_NO_EVENT = 0xFFFF
REC_NO_DISTANCE = 0x8000
REC_COLUMNS = ["t_ms", "distance_mm", "voltage_v", "linmot_mm", "speed_cmd_mm_s"]
STATUS_COUNT = REG_CURVE_COUNT + 1      # registers 0..22 in one read
FAST_FIRST, FAST_COUNT = REG_DISTANCE, REG_LINMOT_POSITION - REG_DISTANCE + 1   # registers 3..19

COMMAND_STOP, COMMAND_RUN, COMMAND_CALIBRATE, COMMAND_OPEN_LOOP = 0, 1, 3, 4
STATE_STOPPED, STATE_RUNNING, STATE_ESTOP, STATE_CALIBRATING, STATE_OPEN_LOOP = 0, 1, 2, 3, 4

# Error bits (errors.h, docs/error-handling.md) and what the PC shows for them: (name, severity, what to do).
ERR_NO_CURVE, ERR_NO_ZERO, ERR_ESTOP, ERR_SENSOR_LINK, ERR_DRIVE = 1, 2, 4, 8, 16
ERR_TOO_CLOSE, ERR_TOO_FAR, ERR_OUT_OF_REACH = 32, 64, 128
ERR_SENSOR_LINK_ERRORS, ERR_PC_LINK_ERRORS, ERR_MISSED_DEADLINE, ERR_SENSOR_NODE, ERR_RETURN_LINK, ERR_LIST_DEFAULTS = \
    256, 512, 1024, 2048, 4096, 8192
ERR_SETUP = ERR_NO_CURVE | ERR_NO_ZERO          # states of the setup: never latched
ERR_NO_DISTANCE = ERR_SENSOR_LINK | ERR_TOO_CLOSE | ERR_TOO_FAR     # the distance register is stale
SEV_BLOCK, SEV_HOLD, SEV_WARN = "block", "hold", "warn"
ERRORS = {
    ERR_NO_CURVE: ("No calibration curve", SEV_BLOCK,
                   "Calibrate the sensor on the Calibrate screen and write the curve to the control node."),
    ERR_NO_ZERO: ("No zero taken", SEV_BLOCK,
                  "Home the drive, then Rig… → Take zero here, or hold the sensor node's USER button 3 s."),
    ERR_ESTOP: ("Stop button SW1 pressed", SEV_BLOCK, "Release SW1, then start again."),
    ERR_SENSOR_LINK: ("Sensor node disconnected", SEV_BLOCK,
                      "No data from the sensor node: check its power and the RS-422 cable."),
    ERR_DRIVE: ("Drive not following", SEV_BLOCK,
                "Pulses were sent but the distance did not change. Home the drive (needed after every reset of the "
                "control node) and check it in LinMot Talk, then start again."),
    ERR_TOO_CLOSE: ("Target too close", SEV_HOLD,
                    "The distance is below the curve's range (180 mm): move the target away from the sensor."),
    ERR_TOO_FAR: ("Target too far or no reading", SEV_HOLD,
                  "The distance is beyond the curve's range (1150 mm): move the target closer, or check the sensor "
                  "and its cable."),
    ERR_OUT_OF_REACH: ("Target out of reach", SEV_HOLD,
                       "The LinMot is at the end of its stroke and cannot close the gap: move the target closer or "
                       "farther."),
    ERR_SENSOR_LINK_ERRORS: ("Errors on the sensor link", SEV_WARN,
                             "Receive errors or lost frames on the RS-422 link: check the cable and its connectors."),
    ERR_PC_LINK_ERRORS: ("Errors on the PC link", SEV_WARN, "Corrupt requests from the PC: check the USB cable."),
    ERR_MISSED_DEADLINE: ("Missed deadline", SEV_WARN,
                          "An operation of the control node ran late while driving."),
    ERR_SENSOR_NODE: ("Sensor node fault", SEV_WARN,
                      "The accelerometer does not respond, or the sensor node did not start cleanly: reset it."),
    ERR_RETURN_LINK: ("Sensor node gets no data", SEV_WARN,
                      "The sensor node receives nothing from the control node (RS-422 return pair): its USER button "
                      "and controller LEDs do not work meanwhile."),
    ERR_LIST_DEFAULTS: ("Controller list reset", SEV_WARN,
                        "The controller list in flash was invalid: the three presets were loaded and stored."),
}
ERR_BLOCKING = sum(b for b, e in ERRORS.items() if e[1] == SEV_BLOCK)


def error_names(mask, severities=(SEV_BLOCK, SEV_HOLD, SEV_WARN)):
    """Names of the error bits set in mask whose severity is one of severities."""
    return [ERRORS[b][0] for b in ERRORS if mask & b and ERRORS[b][1] in severities]
STATE_NAMES = {0: "stopped", 1: "running", 2: "stop button", 3: "calibrating", 4: "open loop"}
MAX_SPEED_MM_S = 500.0      # linmot.h: LINMOT_MAX_SPEED_MM_S
MAX_ACCEL_MM_S2 = 5000.0    # linmot.h: LINMOT_MAX_ACCEL_MM_S2
INPUT_VOLTAGE, INPUT_INVERSE = 0, 1

SAMPLE_PERIOD_S = 0.010     # the sensor node sends a voltage every 10 ms
CAL_END_MARGIN_MM = 5       # calibration.h: the LinMot stays this far from the end of the stroke


def signed16(v):
    """A 16-bit register value as a signed integer (two's complement)."""
    return v - 0x10000 if v >= 0x8000 else v


def float_to_regs(f):
    """A float as two registers, high word first (IEEE 754, big-endian)."""
    hi, lo = struct.unpack(">HH", struct.pack(">f", f))
    return [hi, lo]


def regs_to_float(hi, lo):
    """The float stored in two registers, high word first."""
    return struct.unpack(">f", struct.pack(">HH", hi, lo))[0]


@dataclass
class Status:
    command: int
    state: int
    distance_mm: int
    errors: int                     # REG_ERRORS: active error bits
    voltage_v: float
    sample_count: int
    linmot_mm: float
    cal_target_mm: float
    stroke_mm: int
    curve_count: int
    controller: int = 1
    setpoint_mm: int = 0

    @property
    def state_name(self):
        """The state as text (STATE_NAMES), or "state n" if unknown."""
        return STATE_NAMES.get(self.state, f"state {self.state}")


@dataclass
class CurveParams:
    """distance [mm] = sum coef[k] x^k, x = (u - offset) / scale, u = V or 1/V (as in curve.c)."""
    input: int
    offset: float
    scale: float
    coef: list

    @property
    def count(self):
        """Number of polynomial coefficients."""
        return len(self.coef)

    def distance_mm(self, volts):
        """Distance [mm] for a voltage or an array of voltages, from the curve's polynomial."""
        import numpy as np
        v = np.asarray(volts, dtype=float)
        with np.errstate(divide="ignore", invalid="ignore"):
            u = 1.0 / v if self.input == INPUT_INVERSE else v
        x = (u - self.offset) / self.scale
        return np.polynomial.polynomial.polyval(x, self.coef)

    def to_registers(self):
        """REG_CURVE_INPUT .. last coefficient, unused coefficients 0."""
        regs = [self.input] + float_to_regs(self.offset) + float_to_regs(self.scale)
        for i in range(CURVE_MAX_COEFS):
            regs += float_to_regs(self.coef[i] if i < self.count else 0.0)
        return regs

    def to_dict(self):
        """The curve as a JSON-ready dict (input, offset, scale, coef)."""
        return {"input": self.input, "offset": self.offset, "scale": self.scale, "coef": list(self.coef)}

    @staticmethod
    def from_dict(d):
        """Builds a CurveParams from a dict made by to_dict."""
        return CurveParams(int(d["input"]), float(d["offset"]), float(d["scale"]), [float(c) for c in d["coef"]])


def reg_setup(cid):
    """First register of controller slot cid (1..CTRL_SLOTS): REG_SETUPS + SETUP_REGS per slot."""
    return REG_SETUPS + SETUP_REGS * (cid - 1)


def setup_regs(s):
    """A controller setup (dict: used, kalman, smith, Kp, Ti, Td, Tf, sigma_a) as its SETUP_REGS registers."""
    flags = (SETUP_USED if s.get("used", True) else 0) | (SETUP_KALMAN if s["kalman"] else 0) | \
        (SETUP_SMITH if s["smith"] else 0)
    regs = [flags]
    for k in ("Kp", "Ti", "Td", "Tf", "sigma_a"):
        regs += float_to_regs(float(s[k]))
    return regs


def parse_setup(cid, r):
    """A slot's SETUP_REGS registers as a setup dict (id, used, kalman, smith, Kp, Ti, Td, Tf, sigma_a)."""
    f = [regs_to_float(r[i], r[i + 1]) for i in range(1, SETUP_REGS, 2)]
    return {"id": cid, "used": bool(r[0] & SETUP_USED), "kalman": bool(r[0] & SETUP_KALMAN),
            "smith": bool(r[0] & SETUP_SMITH), "Kp": f[0], "Ti": f[1], "Td": f[2], "Tf": f[3], "sigma_a": f[4]}


def setup_name(s):
    """A setup by its parts and Kp, e.g. "1: Kalman + Smith, Kp 8" (without the id if it has none)."""
    kind = ("Kalman" if s["kalman"] else "Low-pass") + (" + Smith" if s["smith"] else "")
    return (f"{s['id']}: " if s.get("id") else "") + f"{kind}, Kp {s['Kp']:g}"


def setup_tip(s):
    """A setup's parts and gains, for tooltips."""
    parts = ("Kalman filter (target speed fed forward, setpoint profile)" if s["kalman"] else
             f"low-passed reading (Tf {1000 * s['Tf']:.0f} ms)") + (" + Smith predictor" if s["smith"] else "")
    return (f"{parts}; Kp {s['Kp']:g} 1/s, Ti {s['Ti']:g} s, Td {1000 * s['Td']:g} ms" +
            (f", σA {s['sigma_a']:.0f} mm/s²" if s["kalman"] else ""))


def parse_status(r):
    """Registers 0..22 (STATUS_COUNT) as a Status, scaled to mm and volts."""
    return Status(command=r[REG_COMMAND], state=r[REG_STATE], distance_mm=signed16(r[REG_DISTANCE]),
                  errors=r[REG_ERRORS], voltage_v=r[REG_VOLTAGE] / 10000.0,
                  sample_count=r[REG_SAMPLE_COUNT], linmot_mm=signed16(r[REG_LINMOT_POSITION]) / 10.0,
                  cal_target_mm=r[REG_CAL_TARGET] / 10.0, stroke_mm=r[REG_STROKE], curve_count=r[REG_CURVE_COUNT],
                  controller=r[REG_CONTROLLER], setpoint_mm=r[REG_SETPOINT])


def parse_fast(r):
    """Registers 3..21 (FAST_FIRST, FAST_COUNT) as a dict."""
    k = lambda reg: r[reg - FAST_FIRST]
    return {"distance_mm": signed16(k(REG_DISTANCE)), "state": k(REG_STATE), "voltage_v": k(REG_VOLTAGE) / 10000.0,
            "sample_count": k(REG_SAMPLE_COUNT), "linmot_mm": signed16(k(REG_LINMOT_POSITION)) / 10.0,
            "errors": k(REG_ERRORS)}


def decode_sample(r):
    """One sample (5 registers) as [t_ms (raw, wraps), distance_mm (nan = none), voltage_v, linmot_mm, speed_cmd];
    None for the sentinel (not available)."""
    t, d, v, p, s = r
    if t == REC_SENTINEL:
        return None
    return [float(t), float("nan") if d == REC_NO_DISTANCE else signed16(d) / 10.0, v / 10000.0,
            signed16(p) / 10.0, float(signed16(s))]


def decode_rec_window(regs, n):
    """The available samples among the first n of a readout window."""
    rows = [decode_sample(regs[i * REC_SAMPLE_REGS:(i + 1) * REC_SAMPLE_REGS]) for i in range(n)]
    return [r for r in rows if r is not None]


def upload_recording(link, count):
    """The recorder's samples after it stopped (works for ServoLink and SimServo), as an array with the columns
    REC_COLUMNS (t_ms unwrapped). count: REG_REC_COUNT; only the last REC_CAPACITY samples are kept by the ring, so a
    longer recording returns its last 8 s."""
    import numpy as np
    start = max(0, count - REC_CAPACITY)
    rows = []
    for i in range(start, count, REC_WINDOW_SAMPLES):
        rows += decode_rec_window(link.rec_window(i & 0xFFFF), min(REC_WINDOW_SAMPLES, count - i))
    a = np.array(rows, dtype=float).reshape(-1, REC_SAMPLE_REGS)
    if len(a):
        a[:, 0] = np.unwrap(a[:, 0], period=65536)
    return a


class RecStream:
    """Reads the recorder's ring while it records: call poll() at least every few seconds (the ring holds 8 s).
    Unwraps REC_COUNT and t_ms (both 16 bit); `lost` counts samples that were overwritten before they were read."""

    def __init__(self, link):
        """Starts at sample 0 with nothing read or lost; link: a ServoLink or SimServo."""
        self.link = link
        self.next = 0               # absolute number of the next sample to read
        self.total = 0              # absolute REC_COUNT
        self.lost = 0
        self._t_last = None
        self._t_off = 0.0

    def _unwrap_t(self, t):
        """Unwraps a 16-bit t_ms into a continuous time by adding 65536 at each wrap."""
        t += self._t_off
        if self._t_last is not None and t < self._t_last - 32768:
            self._t_off += 65536
            t += 65536
        self._t_last = t
        return t

    def poll(self, max_windows=6):
        """New samples since the last call (rows as REC_COLUMNS, t_ms unwrapped) and the recorder status."""
        st = self.link.rec_status()
        self.total += (st["count"] - self.total) & 0xFFFF
        if self.total - self.next > REC_CAPACITY - REC_WINDOW_SAMPLES:
            skip = self.total - (REC_CAPACITY - REC_WINDOW_SAMPLES) - self.next
            self.lost += skip
            self.next += skip
        rows = []
        for _ in range(max_windows):
            if self.next >= self.total:
                break
            n = min(REC_WINDOW_SAMPLES, self.total - self.next)
            regs = self.link.rec_window(self.next & 0xFFFF)
            for k in range(n):
                r = decode_sample(regs[k * REC_SAMPLE_REGS:(k + 1) * REC_SAMPLE_REGS])
                if r is None:
                    self.lost += 1
                    continue
                r[0] = self._unwrap_t(r[0])
                rows.append(r)
            self.next += n
        return rows, st


def parse_curve(regs):
    """regs: REG_CURVE_COUNT .. last coefficient. None if not calibrated."""
    count = regs[0]
    if count == 0:
        return None
    floats = [regs_to_float(regs[i], regs[i + 1]) for i in range(2, len(regs), 2)]
    return CurveParams(regs[1], floats[0], floats[1], floats[2:2 + count])


class ServoLink:
    """The real control node over a serial port."""

    def __init__(self, port, timeout_s=0.3):
        """Opens the serial port for Modbus slave 1 at 115200 baud, with timeout_s per reply."""
        self._lock = threading.Lock()
        self._dev = minimalmodbus.Instrument(port, SLAVE_ADDRESS)
        self._dev.serial.baudrate = BAUD
        self._dev.serial.timeout = timeout_s
        self._dev.clear_buffers_before_each_transaction = True
        self.name = port

    def close(self):
        """Closes the serial port."""
        with self._lock:
            self._dev.serial.close()

    # time: real for the hardware; the simulator replaces these
    def clock(self):
        """Seconds on a monotonic clock (real time; the simulator has its own)."""
        return time.monotonic()

    def sleep(self, seconds):
        """Waits seconds of real time (time.sleep)."""
        time.sleep(seconds)

    def user_placed_target(self, distance_mm):
        """Does nothing on the rig; the simulator moves its target there."""
        pass                                # only the simulator needs to know

    def _read(self, start, count):
        """Reads count registers from start (function 3), under the lock."""
        with self._lock:
            return self._dev.read_registers(start, count, functioncode=3)

    def _write(self, reg, value):
        """Writes one register (function 6), under the lock."""
        with self._lock:
            self._dev.write_register(reg, value, functioncode=6)

    def read_status(self):
        """Reads registers 0..22 in one request and returns them as a Status."""
        return parse_status(self._read(0, STATUS_COUNT))

    def set_command(self, command):
        """Writes the command (register 1): 0 stop, 1 run, 3 calibrate, 4 open loop."""
        self._write(REG_COMMAND, command)

    def read_errors_latched(self):
        """Reads the latched error bits (register 231)."""
        return self._read(REG_ERRORS_LATCHED, 1)[0]

    def clear_errors(self, mask=0xFFFF):
        """Clears the latched bits in mask; those still active stay latched."""
        self._write(REG_ERRORS_LATCHED, mask)

    def set_stroke(self, mm):
        """Writes the usable stroke [mm] (register 21); the firmware takes the LinMot's position as the zero."""
        self._write(REG_STROKE, int(round(mm)))

    def set_cal_target(self, mm):
        """Writes the calibration target of the LinMot [mm] (register 20, in 0.1 mm)."""
        self._write(REG_CAL_TARGET, int(round(mm * 10)))

    def set_setpoint(self, mm):
        """Writes the distance setpoint [mm] (register 0)."""
        self._write(REG_SETPOINT, int(round(mm)))

    def set_test_speed(self, mm_s):
        """Open-loop test speed (command 4), signed, -200..200 mm/s."""
        self._write(REG_TEST_SPEED, int(round(mm_s)) & 0xFFFF)

    def read_speed_command(self):
        """Reads the speed commanded to the LinMot [mm/s], signed (register 106)."""
        return signed16(self._read(REG_SPEED_COMMAND, 1)[0])

    def read_fast(self, with_speed=False):
        """Registers 3..19 in one request (about 4-5 ms at 115200 with the FT232R latency at 1 ms):
        distance, state, voltage, sample counter, LinMot position. with_speed adds the speed command (a second request)."""
        d = parse_fast(self._read(FAST_FIRST, FAST_COUNT))
        if with_speed:
            d["speed_cmd"] = self.read_speed_command()
        return d

    # recorder: one sample per 10 ms frame, taken by the firmware when the frame arrives
    def rec_start(self):
        """Starts the recorder (writes 1 to register 107): clears it and starts its time at 0."""
        self._write(REG_REC_CONTROL, 1)

    def rec_stop(self):
        """Stops the recorder (writes 0 to register 107)."""
        self._write(REG_REC_CONTROL, 0)

    def rec_status(self):
        """{'recording', 'count', 'event_ms' (None = no event yet)}"""
        c, n, e = self._read(REG_REC_CONTROL, 3)
        return {"recording": bool(c), "count": n, "event_ms": None if e == REC_NO_EVENT else e}

    def rec_window(self, index):
        """Raw registers of the window from sample `index` (the firmware refills it in the pass of the write)."""
        with self._lock:
            self._dev.write_register(REG_REC_INDEX, index, functioncode=6)
            return self._dev.read_registers(REG_REC_WINDOW, REC_WINDOW_SAMPLES * REC_SAMPLE_REGS, functioncode=3)

    def set_controller(self, n):
        """REG_CONTROLLER: only one in the list (else Modbus exception 3)."""
        self._write(REG_CONTROLLER, int(n))

    def read_controller(self):
        """Reads the selected controller id (register 2)."""
        return self._read(REG_CONTROLLER, 1)[0]

    def read_setups(self):
        """The controller list: one dict per slot (parse_setup), deleted ones with used False."""
        r = self._read(REG_SETUPS, CTRL_SLOTS * SETUP_REGS)
        return [parse_setup(i + 1, r[i * SETUP_REGS:(i + 1) * SETUP_REGS]) for i in range(CTRL_SLOTS)]

    def write_setup(self, cid, s):
        """One slot in one write (only while stopped); the firmware saves the list to flash."""
        with self._lock:
            self._dev.write_registers(reg_setup(cid), setup_regs(s))

    def delete_setup(self, cid):
        """Only while stopped, not the selected one."""
        self._write(reg_setup(cid), 0)

    def read_curve(self):
        """Reads the calibration curve (registers 22..49); None if not calibrated."""
        return parse_curve(self._read(REG_CURVE_COUNT, 2 + 4 + 2 * CURVE_MAX_COEFS))

    def write_curve(self, curve):
        """Writes the curve (function 16), then its count, which makes the firmware store it in flash.
        Only accepted while stopped. Returns the curve read back."""
        with self._lock:
            self._dev.write_registers(REG_CURVE_INPUT, curve.to_registers())
            self._dev.write_register(REG_CURVE_COUNT, curve.count, functioncode=6)
        time.sleep(0.2)                     # register operation (10 ms) + page erase (up to 40 ms)
        return self.read_curve()
