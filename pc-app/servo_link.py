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
REG_CONTROLLER = 2
REG_DISTANCE = 3            # [mm]
REG_DEVIATION = 4
REG_STATE = 5               # 0 stopped, 1 running, 2 e-stop, 3 calibrating, 4 open loop
REG_SENSOR_STATE = 9
REG_VOLTAGE = 19            # [0.1 mV] at PB1
REG_SAMPLE_COUNT = 20       # +1 per voltage frame, wraps at 65536
REG_LINMOT_POSITION = 21    # [0.1 mm], signed
REG_CAL_TARGET = 22         # [0.1 mm]
REG_STROKE = 23             # [mm]
REG_CURVE_COUNT = 24        # 3-11, 0 = not calibrated; writing it stores the curve
REG_CURVE_INPUT = 25        # 0 = voltage, 1 = 1 / voltage
REG_CURVE_OFFSET = 26       # float, high word first
REG_CURVE_SCALE = 28
REG_CURVE_COEF = 30         # 11 floats
CURVE_MAX_COEFS = 11
REG_PID_KP = 52             # floats, high word first: Kp [(mm/s)/mm]
REG_PID_TI = 54             # Ti [s], 0 = no integral action
REG_PID_TD = 56             # Td [s], 0 = no derivative action
REG_PID_TF = 58             # Tf [s], filter of the measurement for the D term
REG_KALMAN_SIGMA_A = 60     # float, high word first: hand acceleration of the Kalman predictor [mm/s^2] (default 300)
REG_TEST_SPEED = 62         # open-loop test speed [mm/s], signed, -200..200
REG_SPEED_COMMAND = 63      # speed commanded to the LinMot [mm/s], signed, read only
REG_REC_CONTROL = 64        # recorder: write 1 = start (clears, time 0 = now), 0 = stop; reads 1 while recording
REG_REC_COUNT = 65          # samples recorded since the start, uint16, wraps; the ring keeps the last REC_CAPACITY
REG_REC_EVENT_MS = 66       # ms from the start of the last PC write of the test speed or setpoint (wraps); 0xFFFF = none
REG_REC_INDEX = 67          # absolute sample number (wrapping like REC_COUNT) of the first sample of the window
REG_REC_WINDOW = 68         # 68..187: REC_WINDOW_SAMPLES samples x REC_SAMPLE_REGS registers from REG_REC_INDEX
REG_MISSED_DEADLINES = 188  # + OP_ID
REC_CAPACITY = 800          # ring of the last 800 samples (one per 10 ms frame: 8 s)
REC_SENTINEL = 0xFFFF       # t_ms of a sample that is not available (not recorded yet, or overwritten)
REC_WINDOW_SAMPLES = 24
REC_SAMPLE_REGS = 5         # t [ms], distance [0.1 mm] (0x8000 = none), voltage [0.1 mV], LinMot [0.1 mm], speed [mm/s]
REC_NO_EVENT = 0xFFFF
REC_NO_DISTANCE = 0x8000
REC_COLUMNS = ["t_ms", "distance_mm", "voltage_v", "linmot_mm", "speed_cmd_mm_s"]
STATUS_COUNT = REG_CURVE_COUNT + 1      # registers 0..24 in one read
FAST_FIRST, FAST_COUNT = REG_DISTANCE, REG_LINMOT_POSITION - REG_DISTANCE + 1   # registers 3..21

COMMAND_STOP, COMMAND_RUN, COMMAND_CALIBRATE, COMMAND_OPEN_LOOP = 0, 1, 3, 4
STATE_STOPPED, STATE_RUNNING, STATE_ESTOP, STATE_CALIBRATING, STATE_OPEN_LOOP = 0, 1, 2, 3, 4
STATE_NAMES = {0: "stopped", 1: "running", 2: "emergency stop", 3: "calibrating", 4: "open loop"}
MAX_SPEED_MM_S = 500.0      # linmot.h: LINMOT_MAX_SPEED_MM_S
MAX_ACCEL_MM_S2 = 5000.0    # linmot.h: LINMOT_MAX_ACCEL_MM_S2
INPUT_VOLTAGE, INPUT_INVERSE = 0, 1

SAMPLE_PERIOD_S = 0.010     # the sensor node sends a voltage every 10 ms
CAL_END_MARGIN_MM = 5       # calibration.h: the LinMot stays this far from the end of the stroke


def signed16(v):
    return v - 0x10000 if v >= 0x8000 else v


def float_to_regs(f):
    hi, lo = struct.unpack(">HH", struct.pack(">f", f))
    return [hi, lo]


def regs_to_float(hi, lo):
    return struct.unpack(">f", struct.pack(">HH", hi, lo))[0]


@dataclass
class Status:
    command: int
    state: int
    distance_mm: int
    sensor_state: int
    voltage_v: float
    sample_count: int
    linmot_mm: float
    cal_target_mm: float
    stroke_mm: int
    curve_count: int

    @property
    def state_name(self):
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
        return len(self.coef)

    def distance_mm(self, volts):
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
        return {"input": self.input, "offset": self.offset, "scale": self.scale, "coef": list(self.coef)}

    @staticmethod
    def from_dict(d):
        return CurveParams(int(d["input"]), float(d["offset"]), float(d["scale"]), [float(c) for c in d["coef"]])


def parse_status(r):
    return Status(command=r[REG_COMMAND], state=r[REG_STATE], distance_mm=signed16(r[REG_DISTANCE]),
                  sensor_state=r[REG_SENSOR_STATE], voltage_v=r[REG_VOLTAGE] / 10000.0,
                  sample_count=r[REG_SAMPLE_COUNT], linmot_mm=signed16(r[REG_LINMOT_POSITION]) / 10.0,
                  cal_target_mm=r[REG_CAL_TARGET] / 10.0, stroke_mm=r[REG_STROKE], curve_count=r[REG_CURVE_COUNT])


def parse_fast(r):
    """Registers 3..21 (FAST_FIRST, FAST_COUNT) as a dict."""
    k = lambda reg: r[reg - FAST_FIRST]
    return {"distance_mm": signed16(k(REG_DISTANCE)), "state": k(REG_STATE), "voltage_v": k(REG_VOLTAGE) / 10000.0,
            "sample_count": k(REG_SAMPLE_COUNT), "linmot_mm": signed16(k(REG_LINMOT_POSITION)) / 10.0,
            "sensor_state": k(REG_SENSOR_STATE)}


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
        self.link = link
        self.next = 0               # absolute number of the next sample to read
        self.total = 0              # absolute REC_COUNT
        self.lost = 0
        self._t_last = None
        self._t_off = 0.0

    def _unwrap_t(self, t):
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
        self._lock = threading.Lock()
        self._dev = minimalmodbus.Instrument(port, SLAVE_ADDRESS)
        self._dev.serial.baudrate = BAUD
        self._dev.serial.timeout = timeout_s
        self._dev.clear_buffers_before_each_transaction = True
        self.name = port

    def close(self):
        with self._lock:
            self._dev.serial.close()

    # time: real for the hardware; the simulator replaces these
    def clock(self):
        return time.monotonic()

    def sleep(self, seconds):
        time.sleep(seconds)

    def user_placed_target(self, distance_mm):
        pass                                # only the simulator needs to know

    def _read(self, start, count):
        with self._lock:
            return self._dev.read_registers(start, count, functioncode=3)

    def _write(self, reg, value):
        with self._lock:
            self._dev.write_register(reg, value, functioncode=6)

    def read_status(self):
        return parse_status(self._read(0, STATUS_COUNT))

    def set_command(self, command):
        self._write(REG_COMMAND, command)

    def set_stroke(self, mm):
        self._write(REG_STROKE, int(round(mm)))

    def set_cal_target(self, mm):
        self._write(REG_CAL_TARGET, int(round(mm * 10)))

    def set_setpoint(self, mm):
        self._write(REG_SETPOINT, int(round(mm)))

    def set_test_speed(self, mm_s):
        """Open-loop test speed (command 4), signed, -200..200 mm/s."""
        self._write(REG_TEST_SPEED, int(round(mm_s)) & 0xFFFF)

    def read_speed_command(self):
        return signed16(self._read(REG_SPEED_COMMAND, 1)[0])

    def read_fast(self, with_speed=False):
        """Registers 3..21 in one request (about 4-5 ms at 115200 with the FT232R latency at 1 ms):
        distance, state, voltage, sample counter, LinMot position. with_speed adds register 63 (a second request)."""
        d = parse_fast(self._read(FAST_FIRST, FAST_COUNT))
        if with_speed:
            d["speed_cmd"] = self.read_speed_command()
        return d

    # recorder: one sample per 10 ms frame, taken by the firmware when the frame arrives
    def rec_start(self):
        self._write(REG_REC_CONTROL, 1)

    def rec_stop(self):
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
        """REG_CONTROLLER: 0 = PID, 1 = PID with the predictor."""
        self._write(REG_CONTROLLER, int(n))

    def read_controller(self):
        return self._read(REG_CONTROLLER, 1)[0]

    def set_sigma_a(self, x):
        """Kalman predictor (controller 1): sigmaA [mm/s^2]; 0 or negative = the firmware's default."""
        with self._lock:
            self._dev.write_registers(REG_KALMAN_SIGMA_A, float_to_regs(float(x)))

    def read_sigma_a(self):
        r = self._read(REG_KALMAN_SIGMA_A, 2)
        return regs_to_float(r[0], r[1])

    def set_pid(self, kp, ti, td, tf):
        with self._lock:
            self._dev.write_registers(REG_PID_KP, float_to_regs(kp) + float_to_regs(ti) + float_to_regs(td) +
                                      float_to_regs(tf))

    def read_pid(self):
        """(kp, ti, td, tf)"""
        r = self._read(REG_PID_KP, 8)
        return tuple(regs_to_float(r[i], r[i + 1]) for i in range(0, 8, 2))

    def read_curve(self):
        return parse_curve(self._read(REG_CURVE_COUNT, 2 + 4 + 2 * CURVE_MAX_COEFS))

    def write_curve(self, curve):
        """Writes the curve (function 16), then its count, which makes the firmware store it in flash.
        Only accepted while stopped. Returns the curve read back."""
        with self._lock:
            self._dev.write_registers(REG_CURVE_INPUT, curve.to_registers())
            self._dev.write_register(REG_CURVE_COUNT, curve.count, functioncode=6)
        time.sleep(0.2)                     # register operation (10 ms) + page erase (up to 40 ms)
        return self.read_curve()
