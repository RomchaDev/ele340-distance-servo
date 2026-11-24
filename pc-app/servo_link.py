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
REG_COMMAND = 1             # 0 stop, 1 run, 3 calibrate
REG_CONTROLLER = 2
REG_DISTANCE = 3            # [mm]
REG_DEVIATION = 4
REG_STATE = 5               # 0 stopped, 1 running, 2 e-stop, 3 calibrating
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
REG_PID_KP = 52             # floats, high word first: Kp, Ti, Td, Tf, b
REG_PID_TI = 54
REG_PID_TD = 56
REG_PID_TF = 58
REG_PID_B = 60
REG_TEST_SPEED = 62         # [mm/s], signed (open-loop mode, not implemented yet)
REG_SPEED_COMMAND = 63      # [mm/s], signed
REG_KALMAN_SIGMA_A = 64           # float [mm/s^2], hand acceleration of the two-state Kalman filter
REG_KALMAN_DISTANCE = 66    # [mm], signed
REG_KALMAN_GAIN = 67        # x 1000
REG_MISSED_DEADLINES = 68   # + OP_ID
CONTROLLER_PID, CONTROLLER_KALMAN = 0, 2
STATUS_COUNT = REG_CURVE_COUNT + 1      # registers 0..24 in one read

COMMAND_STOP, COMMAND_RUN, COMMAND_CALIBRATE = 0, 1, 3
STATE_NAMES = {0: "stopped", 1: "running", 2: "emergency stop", 3: "calibrating"}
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

    def set_controller(self, choice):
        """CONTROLLER_PID or CONTROLLER_KALMAN; can be switched while running."""
        self._write(REG_CONTROLLER, choice)

    def set_setpoint(self, mm):
        self._write(REG_SETPOINT, int(round(mm)))

    def set_pid(self, kp, ti, td, tf, b=1.0):
        with self._lock:
            self._dev.write_registers(REG_PID_KP, float_to_regs(kp) + float_to_regs(ti) + float_to_regs(td) +
                                      float_to_regs(tf) + float_to_regs(b))

    def read_pid(self):
        """(kp, ti, td, tf, b)"""
        r = self._read(REG_PID_KP, 10)
        return tuple(regs_to_float(r[i], r[i + 1]) for i in range(0, 10, 2))

    def set_kalman_sigma_a(self, sigma_a):
        with self._lock:
            self._dev.write_registers(REG_KALMAN_SIGMA_A, float_to_regs(sigma_a))

    def read_kalman(self):
        """Raw and filtered distance in one read: {distance_mm, kalman_mm, kalman_gain, speed_cmd, kalman_sigma_a}."""
        raw = self._read(REG_DISTANCE, 1)[0]
        r = self._read(REG_SPEED_COMMAND, REG_KALMAN_GAIN - REG_SPEED_COMMAND + 1)    # 63..67
        return {"distance_mm": signed16(raw), "speed_cmd": signed16(r[0]),
                "kalman_sigma_a": regs_to_float(r[1], r[2]), "kalman_mm": signed16(r[3]), "kalman_gain": r[4] / 1000.0}

    def set_stroke(self, mm):
        self._write(REG_STROKE, int(round(mm)))

    def set_cal_target(self, mm):
        self._write(REG_CAL_TARGET, int(round(mm * 10)))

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
