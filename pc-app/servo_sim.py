"""Simulated control node with LinMot and Sharp sensor, same interface as ServoLink.

For trying the apps without the rig and for the automatic tests. Models: the datasheet curve of the
GP2Y0A02YK0F, the LT1789 input clipping and output floor, the RP1 wiper offset, a voltage frame every 10 ms, the
LinMot moving at the calibration speed, the 1 s PC watchdog of calibration and open-loop mode, and the user placing
the target a few mm off in later rounds (calibration).

The stroke register: writing it (only while stopped) takes the LinMot's position as the zero and sets the soft limits
0 .. stroke - 5 mm; starting a mode does not touch the zero (as the firmware).

direct_distance=True (step and PID apps): the plant of the rig, stepped every 1 ms like the firmware. The LinMot speed
ramps to its command at MAX_ACCEL_MM_S2 (max MAX_SPEED_MM_S) and brakes for the soft limits (linmot.c); the distance is
y0 + target motion - K p; the Sharp sensor reads it every 28.7-47.9 ms and holds the value, the frames reach the
control node after a pure delay (the measured dead time minus the hold's mean age, as control_model.simulate) with
frame noise and a slow drift. Open loop (command 4) runs at the test speed; running (command 1) runs the firmware's PID
(control_model.simulate's algorithm) once per frame. The recorder (registers 64-187) stores one sample per frame like
the firmware: [t ms, distance 0.1 mm, voltage 0.1 mV, LinMot 0.1 mm, speed command mm/s], into a ring of the last
800 samples; REC_COUNT counts all samples (16 bit, wraps), a window index is the absolute sample number, and a sample
that is not available reads as t_ms = 0xFFFF and zeros.
"""

import math
import random
import time
from collections import deque

import numpy as np

from control_model import DRIFT_MM, DRIFT_TC, FRAME_NOISE_MM, HOLD_MEAN, READ_NOISE_MM, SENSOR_PERIOD
from servo_link import (CAL_END_MARGIN_MM, COMMAND_CALIBRATE, COMMAND_OPEN_LOOP, COMMAND_RUN, COMMAND_STOP,
                        MAX_ACCEL_MM_S2, MAX_SPEED_MM_S, REC_CAPACITY, REC_NO_DISTANCE, REC_NO_EVENT, REC_SENTINEL,
                        REC_SAMPLE_REGS, REC_WINDOW_SAMPLES, SAMPLE_PERIOD_S, CurveParams, Status)

# GP2Y0A02YK0F, datasheet Fig. 2 (white paper), far side
CURVE_CM = [15, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160]
CURVE_V = [2.75, 2.53, 2.0, 1.55, 1.25, 1.05, 0.9, 0.82, 0.73, 0.66, 0.6, 0.55, 0.5, 0.47, 0.44, 0.42]
WIPER_V = 0.33
CLIP_V = 2.3                # LT1789 input range: V3.3_A - 1 V
FLOOR_V = 0.06              # LT1789 output swing low
NOISE_V = 0.004             # sensor noise, standard deviation; new with every sensor update (calibration model)
SENSOR_PERIOD_S = 0.0383    # GP2Y0A02YK0F, datasheet Fig. 1: the output holds between updates (calibration model)
CAL_SPEED_MM_S = 20.0
PC_TIMEOUT_S = 1.0
DISTANCE_MIN_MM, DISTANCE_MAX_MM = 180, 1150    # app_handlers.h: valid range of the converted distance
STEP_S = 0.001              # plant step = the firmware's operation period
PID_DEFAULT = [7.38, 0.533, 0.0, 0.05]          # Kp, Ti, Td, Tf after reset (variant A); registers 60-61 reserved


def sensor_voltage(d_mm):
    """PB1 voltage without noise: sensor curve, clipped at the LT1789 input, minus the wiper."""
    v = np.interp(d_mm / 10.0, CURVE_CM, CURVE_V)
    return max(min(v, CLIP_V) - WIPER_V, FLOOR_V)


class SimServo:
    """realtime_factor None: virtual time, sleep() returns at once (tests). A number: wall-clock time
    runs that much faster (GUI demo).

    direction: +1 = positive LinMot travel moves the sensor away from the target (calibration default),
    -1 = towards it (the rig: DIR low = positive = towards the target).
    K, tau: the plant (gain, dead time as the step test measures it [s], hold of the sensor included);
    noise: frame noise and drift (direct_distance only); poll_delay_s: time of one request (realtime only)."""

    def __init__(self, realtime_factor=None, placement_error_mm=4.0, seed=1, direction=+1, target_distance_mm=300.0,
                 direct_distance=False, K=1.017, tau=0.048, noise=True, poll_delay_s=0.004):
        self.name = "simulator"
        self._factor = realtime_factor
        self._t0 = time.monotonic()
        self._virtual = 0.0
        self._rng = random.Random(seed)
        self._nrng = np.random.default_rng(seed)
        self._srng = random.Random(seed + 101)      # sensor reading times (separate: the placements stay as before)
        self._placement_error = placement_error_mm
        self._target_distance = float(target_distance_mm)   # true distance at physical position 0
        self._placements = 0
        self.direction = direction
        self.direct_distance = direct_distance
        self.K, self.tau, self.noise = K, tau, noise
        self.poll_delay_s = poll_delay_s
        self.mode = COMMAND_STOP
        self.stroke = 0
        self.target = 0.0
        self.position = 0.0                 # from the zero, as the firmware counts it
        self._offset = 0.0                  # physical position of the zero
        self.test_speed = 0
        self.speed = 0.0                    # ramped LinMot speed [mm/s]
        self.u = 0.0                        # PID output [mm/s]
        self.setpoint = 500
        self.pid = list(PID_DEFAULT)
        self.controller = 0                 # REG_CONTROLLER: 0 PID, 1 PID with the predictor
        self._pred = None                   # predictor state (pid_controller.c): None = start afresh
        self._pid_state = None              # None = reset (bumpless start)
        self._limits = None
        self._last_t = 0.0
        self._last_request = 0.0
        self._plant_t = 0.0                 # time the plant has been stepped to
        self._quiet_since = 0.0
        self._motion = None                 # target motion: (function of time since start, start time)
        self._held = None
        self._next_read = 0.0
        self._hist = deque([self._geo(0.0)] * (self._delay_steps() + 1))   # held values, one per ms
        self._drift = 0.0
        self._ym = self._hist[-1]
        self._reg_distance = 0
        self.curve = None
        self._rec_on = False
        self._rec_t0 = 0.0
        self._rec = deque(maxlen=REC_CAPACITY)     # the ring
        self._rec_total = 0                         # samples since the start (absolute)
        self._rec_event = REC_NO_EVENT
        self._out_of_range = False          # REG_SENSOR_STATE bit 0: the last reading outside 180-1150 mm
        self._frame(0.0)                    # the sensor node has been sending for a while

    def close(self):
        pass

    def clock(self):
        if self._factor is None:
            return self._virtual
        return (time.monotonic() - self._t0) * self._factor

    def sleep(self, seconds):
        if self._factor is None:
            self._virtual += seconds
        else:
            time.sleep(seconds / self._factor)

    def _wire(self, seconds):
        """Time a request takes on the serial line (realtime only)."""
        if self._factor is not None and seconds > 0:
            time.sleep(seconds)

    def user_placed_target(self, distance_mm):
        """The PC asked the user to put the target here; later placements are a few mm off."""
        err = 0.0 if self._placements == 0 else self._rng.uniform(-self._placement_error, self._placement_error)
        self._placements += 1
        self._target_distance = distance_mm + err - self.direction * self._offset    # from the sensor at the zero

    def place_target(self, distance_mm):
        """Moves the target so that the true distance is distance_mm at the LinMot's current position."""
        self._target_distance = distance_mm - self.direction * self.K * self._physical()

    def set_target_motion(self, fn):
        """fn(t) [mm], t = time since this call: a person moving the target (None = still)."""
        self._update()
        self._motion = None if fn is None else (fn, self.clock())

    # ---------------------------------------------------------------- device model
    def _delay_steps(self):
        return max(0, int(round((self.tau - HOLD_MEAN) / STEP_S)))

    def _physical(self):
        return self._offset + self.position

    def _geo(self, t):
        """True distance (direct_distance model)."""
        d = 0.0
        if self._motion is not None:
            d = self._motion[0](t - self._motion[1])
        return self._target_distance + d + self.direction * self.K * self._physical()

    def _update(self):
        t = self.clock()
        timeout = PC_TIMEOUT_S * (self._factor or 1.0)  # the firmware's watchdog counts real time
        gap_end = self._last_request + timeout
        if self.mode == COMMAND_CALIBRATE:
            if t > gap_end:
                self.mode = COMMAND_STOP        # the firmware stops the calibration without the PC
            else:
                step = CAL_SPEED_MM_S * (t - self._last_t)
                e = self.target - self.position
                self.position += max(-step, min(step, e))
        self._advance_plant(t, gap_end)
        self._last_t = t
        self._last_request = t

    def _advance_plant(self, t, gap_end):
        """Steps the plant to t in 1 ms steps; jumps when nothing moves."""
        n = int((t - self._plant_t) / STEP_S)
        if n <= 0:
            return
        moving = self.mode in (COMMAND_OPEN_LOOP, COMMAND_RUN) or self.speed != 0.0 or self._rec_on or \
            self._motion is not None or self._plant_t - self._quiet_since < self.tau + 0.1
        if not moving:
            self._plant_t += n * STEP_S
            self._reset_plant_state()
            return
        nd = self._delay_steps()
        for _ in range(n):
            tk = self._plant_t + STEP_S
            if self.mode == COMMAND_OPEN_LOOP and tk > gap_end:
                self.mode = COMMAND_STOP        # watchdog: LinMot_Stop, pulses off at once
                self.speed = 0.0
            target = None
            if self.mode == COMMAND_OPEN_LOOP:
                target = float(self.test_speed)
            elif self.mode == COMMAND_RUN:
                target = self.u
            if target is not None:
                target = self._brake_for_limits(max(-MAX_SPEED_MM_S, min(MAX_SPEED_MM_S, target)))
                step = MAX_ACCEL_MM_S2 * STEP_S
                self.speed += max(-step, min(step, target - self.speed))
                self.position += self.speed * STEP_S
            if self.speed != 0.0:
                self._quiet_since = tk
            if self._held is None or tk >= self._next_read:     # the Sharp sensor takes a reading
                self._held = self._geo(tk) + (self._nrng.normal(0.0, READ_NOISE_MM) if self.noise else 0.0)
                self._next_read = tk + self._srng.uniform(*SENSOR_PERIOD)
            self._hist.append(self._held)
            while len(self._hist) > nd + 1:
                self._hist.popleft()
            self._plant_t = tk
            if int(tk / SAMPLE_PERIOD_S + 1e-9) != int((tk - STEP_S) / SAMPLE_PERIOD_S + 1e-9):
                self._frame(tk)

    def _reset_plant_state(self):
        g = self._geo(self._plant_t)
        self._held = g
        self._hist = deque([g] * (self._delay_steps() + 1))
        self._frame(self._plant_t)

    def _brake_for_limits(self, target):
        """linmot.c brake_for_limits: v <= sqrt(2 a d), d shortened by the travel until the next call."""
        if self._limits is None or target == 0.0:
            return target
        lo, hi = self._limits
        d = (hi - self.position) if target > 0 else (self.position - lo)
        d -= abs(self.speed) * STEP_S
        if d <= 0:
            return 0.0
        v = math.sqrt(2.0 * MAX_ACCEL_MM_S2 * d)
        return max(-v, min(v, target))

    def _pid(self, ym):
        """The firmware's PID (control_model.simulate), once per frame; e = y - r."""
        kp, ti, td, tf = self.pid
        tf = tf or 1e-9
        ts = SAMPLE_PERIOD_S
        rr = float(self.setpoint)
        ff = 0.0
        if self.controller == 1:            # predictor: target estimate from the reading plus the own motion
            first = self._pred is None
            ym, ff = self._predict(ym)
            rr, ffr = self._profile(rr, ym, first)
            ff += ffr
        else:
            self._pred = None
        if self._pid_state is None:
            self._pid_state = [0.0, ym, ym - rr]             # ui1, ymf1, e1
        ui1, ymf1, e1 = self._pid_state
        e = ym - rr
        if self.controller == 1:            # pid_controller.c: PRED_DEAD_MM
            e = math.copysign(max(abs(e) - 3.0, 0.0), e)
        up = kp * e
        a = tf / (tf + ts)
        ymf = a * ymf1 + (1 - a) * ym
        ud = kp * td / ts * (ymf - ymf1) if td > 0 else 0.0
        ui = 0.0
        if ti > 0:
            ui = ui1 + kp * ts / ti * (e + e1) / 2
            u_try = up + ui + ud + ff
            if (u_try > MAX_SPEED_MM_S and e > 0) or (u_try < -MAX_SPEED_MM_S and e < 0):
                ui = ui1
            ui = max(-MAX_SPEED_MM_S, min(MAX_SPEED_MM_S, ui))
        self.u = max(-MAX_SPEED_MM_S, min(MAX_SPEED_MM_S, up + ui + ud + ff))
        self._pid_state = [ui, ymf, e]

    def _profile(self, r, m, init):
        """pid_controller.c profile(): the setpoint moves to r along a trapezoid (400 mm/s, 3000 mm/s^2) from the
        distance at the start; returns the profiled setpoint and its speed fed forward."""
        rate, acc, ts, K = 400.0, 3000.0, SAMPLE_PERIOD_S, 1.02
        if init or not hasattr(self, "_prof"):
            self._prof = [m, 0.0]
        pos, v = self._prof
        dist = r - pos
        want = math.copysign(min(rate, math.sqrt(2 * acc * abs(dist))), dist)
        v += max(-acc * ts, min(acc * ts, want - v))
        if abs(dist) < abs(v) * ts:
            v = dist / ts
        pos += v * ts
        self._prof = [pos, v]
        return pos, -v / K

    def _predict(self, y):
        """pid_controller.c predict(): own position history per frame, target estimate y + K p(t - tau) smoothed
        (60 ms), its speed smoothed (200 ms), extrapolated to now; feed-forward = target speed / K."""
        K, tau, tf, tv, ts, n = 1.02, 0.048, 0.060, 0.300, SAMPLE_PERIOD_S, 8
        pos = self.position
        if self._pred is None:
            self._pred = {"hist": [pos] * n, "new": 0, "target": y + K * pos, "speed": 0.0}
        P = self._pred
        P["new"] = (P["new"] + 1) % n
        P["hist"][P["new"]] = pos
        back = tau / ts
        k = int(back)
        a, b = P["hist"][(P["new"] - k) % n], P["hist"][(P["new"] - k - 1) % n]
        raw = y + K * (a + (back - k) * (b - a))
        old = P["target"]
        P["target"] += (raw - P["target"]) * ts / (tf + ts)
        P["speed"] += ((P["target"] - old) / ts - P["speed"]) * ts / (tv + ts)
        v = P["speed"]
        v = math.copysign(max(abs(v) - 8.0, 0.0), v)           # PRED_VDEAD
        return P["target"] + P["speed"] * (tau + tf) - K * pos, v / K

    def set_controller(self, n):
        self._wire(0.0015)
        self._update()
        if n not in (0, 1):
            raise ValueError("controller rejected (Modbus exception 3)")
        self.controller = int(n)

    def read_controller(self):
        return self.controller

    def _frame(self, t):
        """One voltage frame: the firmware converts it, keeps the last distance inside the valid range, runs the PID
        (running) and, while recording, stores a sample."""
        if self.direct_distance:
            if self.noise:
                self._drift += -self._drift * SAMPLE_PERIOD_S / DRIFT_TC + \
                    DRIFT_MM * math.sqrt(2 * SAMPLE_PERIOD_S / DRIFT_TC) * self._nrng.normal()
            d = self._hist[0] + ((self._drift + self._nrng.normal(0.0, FRAME_NOISE_MM)) if self.noise else 0.0)
            self._ym = d
            valid = DISTANCE_MIN_MM <= d <= DISTANCE_MAX_MM
            self._out_of_range = not valid
            if valid:
                self._reg_distance = int(round(d))
                if self.mode == COMMAND_RUN:
                    self._pid(d)
            elif self.mode == COMMAND_RUN:
                self.u = 0.0                # no valid distance: the firmware's distance timeout stops the LinMot
        else:
            v = sensor_voltage(self._true_distance())
            d = float(self.curve.distance_mm(v)) if self.curve is not None else 0.0
            valid = self.curve is not None and DISTANCE_MIN_MM <= d <= DISTANCE_MAX_MM
        if self._rec_on:                    # records continuously into the ring
            dist = int(round(d * 10)) & 0xFFFF if valid else REC_NO_DISTANCE
            volt = int(round(max(sensor_voltage(d), 0.0) * 10000)) if valid else 0
            t_ms = int(round((t - self._rec_t0) * 1000)) & 0xFFFF
            self._rec.append([t_ms if t_ms != REC_SENTINEL else 0xFFFE, dist, volt,
                              int(round(self.position * 10)) & 0xFFFF, self.read_speed_command() & 0xFFFF])
            self._rec_total += 1

    def _true_distance(self):
        return self._target_distance + self.direction * self._physical()

    def _voltage(self):
        if self.direct_distance:
            return sensor_voltage(self._ym)
        update = int(self.clock() / SENSOR_PERIOD_S)
        noise = random.Random(update * 7919 + 13).gauss(0.0, NOISE_V)
        return sensor_voltage(self._true_distance()) + noise

    def _distance_register(self, v):
        if self.direct_distance:
            return self._reg_distance
        if self.curve is None:
            return 0
        d = float(self.curve.distance_mm(v))
        return int(round(d)) if DISTANCE_MIN_MM <= d <= DISTANCE_MAX_MM else 0

    # ---------------------------------------------------------------- ServoLink interface
    def read_status(self):
        self._wire(self.poll_delay_s * 1.5)
        self._update()
        sample = int(self.clock() / SAMPLE_PERIOD_S)
        v = max(self._voltage(), 0.0)
        return Status(command=self.mode, state=self.mode, distance_mm=self._distance_register(v),
                      sensor_state=1 if self._out_of_range else 0,
                      voltage_v=round(v * 10000) / 10000.0, sample_count=sample & 0xFFFF,
                      linmot_mm=round(self.position * 10) / 10.0, cal_target_mm=self.target, stroke_mm=self.stroke,
                      curve_count=self.curve.count if self.curve else 0)

    def read_fast(self, with_speed=False):
        self._wire(self.poll_delay_s)
        self._update()
        sample = int(self.clock() / SAMPLE_PERIOD_S)
        v = max(self._voltage(), 0.0)
        d = {"distance_mm": self._distance_register(v), "state": self.mode, "voltage_v": round(v * 10000) / 10000.0,
             "sample_count": sample & 0xFFFF, "linmot_mm": round(self.position * 10) / 10.0,
             "sensor_state": 1 if self._out_of_range else 0}
        if with_speed:
            self._wire(0.0015)
            d["speed_cmd"] = self.read_speed_command()
        return d

    def read_speed_command(self):
        if self.mode == COMMAND_OPEN_LOOP:
            return int(self.test_speed)
        if self.mode == COMMAND_RUN:
            return int(round(self.u))
        return 0

    def set_command(self, command):
        self._wire(0.0015)
        self._update()
        calibrated = self.curve is not None or self.direct_distance
        if command == COMMAND_CALIBRATE and self.stroke > 0 and self.mode == COMMAND_STOP:
            self.mode = COMMAND_CALIBRATE
            self.target = 0.0
        elif command == COMMAND_OPEN_LOOP and self.stroke > 0 and self.mode == COMMAND_STOP:
            self.mode = COMMAND_OPEN_LOOP
            self.test_speed = 0
            self.speed = 0.0
        elif command == COMMAND_RUN and calibrated and self.stroke > 0 and self.mode == COMMAND_STOP:
            self.mode = COMMAND_RUN
            self._pid_state = None          # bumpless start
            self._pred = None
            self.u = 0.0
            self.speed = 0.0
        elif command == self.mode and command != COMMAND_STOP:
            pass                            # no change
        else:
            self.mode = COMMAND_STOP
            self.speed = 0.0                # LinMot_Stop: pulses off at once
            self.u = 0.0

    def set_stroke(self, mm):
        """Only while stopped: the LinMot's position becomes the zero, soft limits 0 .. stroke - 5 mm."""
        self._wire(0.0015)
        self._update()
        if not 50 <= mm <= 1000 or self.mode != COMMAND_STOP:
            raise ValueError("stroke rejected (Modbus exception 3)")
        self.stroke = int(round(mm))
        self._offset += self.position
        self.position = 0.0
        self._limits = (0.0, float(self.stroke - CAL_END_MARGIN_MM))

    def set_test_speed(self, mm_s):
        self._wire(0.0015)
        self._update()
        v = int(round(mm_s))
        if not -MAX_SPEED_MM_S <= v <= MAX_SPEED_MM_S:
            raise ValueError("test speed rejected (Modbus exception 3)")
        self.test_speed = v
        self._stamp_event()

    def set_setpoint(self, mm):
        self._wire(0.0015)
        self._update()
        if not 300 <= mm <= 1000:
            raise ValueError("setpoint rejected (Modbus exception 3)")
        self.setpoint = int(round(mm))
        self._stamp_event()

    def set_pid(self, kp, ti, td, tf):
        self._wire(0.003)
        self._update()
        self.pid = [float(kp), float(ti), float(td), float(tf)]

    def read_pid(self):
        self._wire(0.003)
        return tuple(self.pid)

    def set_cal_target(self, mm):
        self._update()
        if mm < 0 or mm > self.stroke - CAL_END_MARGIN_MM:
            raise ValueError("target rejected (Modbus exception 3)")
        self.target = round(mm * 10) / 10.0

    def read_curve(self):
        self._update()
        return self.curve

    def write_curve(self, curve):
        self._update()
        if self.mode == COMMAND_STOP and 3 <= curve.count <= 11 and curve.scale != 0:
            self.curve = CurveParams.from_dict(curve.to_dict())
        return self.curve

    # ---------------------------------------------------------------- recorder (registers 64-187)
    def _stamp_event(self):
        if self._rec_on:
            ms = int(round((self.clock() - self._rec_t0) * 1000)) & 0xFFFF
            self._rec_event = ms if ms != REC_NO_EVENT else 0xFFFE

    def rec_start(self):
        self._wire(0.0015)
        self._update()
        self._rec_on = True
        self._rec_t0 = self.clock()
        self._rec.clear()
        self._rec_total = 0
        self._rec_event = REC_NO_EVENT

    def rec_stop(self):
        self._wire(0.0015)
        self._update()
        self._rec_on = False

    def rec_status(self):
        self._wire(0.002)
        self._update()
        return {"recording": self._rec_on, "count": self._rec_total & 0xFFFF,
                "event_ms": None if self._rec_event == REC_NO_EVENT else self._rec_event}

    def rec_window(self, index):
        self._wire(0.0015 + 0.022)          # write the index, read 120 registers
        self._update()
        regs = []
        n_total, held = self._rec_total, len(self._rec)
        for k in range(REC_WINDOW_SAMPLES):
            d = (n_total - (index + k)) % 65536     # how many samples back from the newest (1 = newest)
            if 1 <= d <= held:
                regs += self._rec[held - d]
            else:                                   # not recorded yet or overwritten
                regs += [REC_SENTINEL] + [0] * (REC_SAMPLE_REGS - 1)
        return regs
