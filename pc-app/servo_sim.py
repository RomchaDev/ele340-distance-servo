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
PID_DEFAULT = [7.38, 0.533, 0.0, 0.05]          # Kp, Ti, Td, Tf after reset (variant A)
SIGMA_A_DEFAULT = 300.0                         # REG_KALMAN_SIGMA_A (60-61) after reset [mm/s^2]
_NOISE_D = [200.0, 400.0, 600.0, 800.0, 1000.0, 1200.0]     # kalman2_filter.c: sensor noise against distance
_NOISE_S = [0.5, 1.0, 2.5, 6.0, 10.0, 18.0]


class _Kalman2:
    """kalman2_filter.c: x = [distance as the sensor sees it, target speed]; input = K x own travel, delayed by
    KALMAN2_DELAY_SAMPLES (7); Q from sigmaA, raised x15 while the averaged innovation is beyond 1 standard
    deviation (the hand starts or stops); R = (table(d) x KALMAN2_R_SCALE 4)^2; innovation limited to 3 std."""
    TS, N, R_SCALE, SIGMA_V_START, MAX_SPEED = 0.010, 7, 4.0, 200.0, 2000.0
    MANEUVER_NU, MANEUVER_GAIN, NU_ALPHA, GATE = 1.0, 15.0, 0.3, 3.0

    def __init__(self):
        self.started = False
        self.d = self.v = 0.0

    @classmethod
    def sensor_r(cls, d):
        if not d > _NOISE_D[0]:
            s = _NOISE_S[0]
        elif d >= _NOISE_D[-1]:
            s = _NOISE_S[-1]
        else:
            i = 1
            while d > _NOISE_D[i]:
                i += 1
            t = (d - _NOISE_D[i - 1]) / (_NOISE_D[i] - _NOISE_D[i - 1])
            s = _NOISE_S[i - 1] + t * (_NOISE_S[i] - _NOISE_S[i - 1])
        return (s * cls.R_SCALE) ** 2

    def update(self, z, travel, sigma_a):
        Ts = self.TS
        if not sigma_a > 0:
            sigma_a = SIGMA_A_DEFAULT
        if not self.started:
            self.d, self.v = z, 0.0
            self.p11, self.p12, self.p22 = self.sensor_r(z), 0.0, self.SIGMA_V_START ** 2
            self.travel, self.head, self.started, self.nu = [0.0] * (self.N + 1), 0, True, 0.0
            return self.d
        self.travel[self.head] = travel
        self.head = (self.head + 1) % (self.N + 1)
        shown = self.travel[self.head]
        if abs(self.nu) > self.MANEUVER_NU:
            sigma_a *= self.MANEUVER_GAIN
        s2 = sigma_a * sigma_a
        q11, q12, q22 = s2 * Ts ** 4 / 4, s2 * Ts ** 3 / 2, s2 * Ts ** 2
        d_pred, v_pred = self.d + Ts * self.v - shown, self.v
        p11 = self.p11 + 2 * Ts * self.p12 + Ts * Ts * self.p22 + q11
        p12 = self.p12 + Ts * self.p22 + q12
        p22 = self.p22 + q22
        s = p11 + self.sensor_r(d_pred)
        kd, kv = p11 / s, p12 / s
        e = z - d_pred
        sd = math.sqrt(s)
        e = max(-self.GATE * sd, min(self.GATE * sd, e))
        self.nu += self.NU_ALPHA * (e / sd - self.nu)
        self.d, self.v = d_pred + kd * e, v_pred + kv * e
        self.p11, self.p12, self.p22 = (1 - kd) * p11, (1 - kd) * p12, p22 - kv * p12
        if self.d != self.d or self.v != self.v or abs(self.v) > self.MAX_SPEED:
            self.started = False
            return z
        return self.d

    def unseen(self):
        """Own travel the sensor does not show yet: all but the oldest in the ring."""
        if not self.started:
            return 0.0
        return sum(self.travel) - self.travel[self.head]


def sensor_step_mm(d):
    """pid_controller.c: the sensor's output steps by about this much (rig 2026-11-24)."""
    return 6.0 * (d / 450.0) ** 2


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
        self.sigma_a = SIGMA_A_DEFAULT
        self.controller = 0                 # REG_CONTROLLER: 0 PID, 1 PID with the predictor, 2 PID with its shaping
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
        ff = ffr = 0.0
        first = False
        if self.controller in (1, 6, 8, 9): # predictor: target estimate from the reading plus the own motion
            first = self._pred is None
            ym, ff = self._predict(ym)
            if self.controller == 8:        # without the Smith part
                ym += self._unseen
            if self.controller != 6:        # 6 (stage 4): without the setpoint profile
                rr, ffr = self._profile(rr, ym, first)
        elif self.controller in (3, 4, 7):  # stage 2: the Kalman estimate alone; stage 3: + Smith; 7: + profile
            first = self._pred is None
            self._predict(ym)
            ym = self._est - (self._unseen if self.controller in (4, 7) else 0.0)
            if self.controller == 7:
                rr, ffr = self._profile(rr, ym, first)
        elif self.controller == 5:          # stage 3 on the low-pass: + the own travel not yet seen (filtered)
            a = (tf or 1e-9) / ((tf or 1e-9) + ts)
            pos = self.position
            if getattr(self, "_sm", None) is None:
                self._sm = {"hist": [pos] * 7, "yf": ym, "pf": pos}
            S = self._sm
            delayed = S["hist"].pop(0)
            S["hist"].append(pos)
            S["yf"] = a * S["yf"] + (1 - a) * ym
            S["pf"] = a * S["pf"] + (1 - a) * delayed
            ym = S["yf"] - 1.08 * (pos - S["pf"])
        else:
            self._pred = None
        dead = (max(3.0, 0.5 * sensor_step_mm(ym)) if self.controller in (1, 6, 8, 9) else
                max(3.0, 0.5 * sensor_step_mm(float(self.setpoint))) if self.controller in (2, 3, 4, 5, 7) else 0.0)
        if self._pid_state is None:
            self._pid_state = [0.0, ym, math.copysign(max(abs(ym - rr) - dead, 0.0), ym - rr)]   # ui1, ymf1, e1
        ui1, ymf1, e1 = self._pid_state
        a = tf / (tf + ts)
        ymf = a * ymf1 + (1 - a) * ym                       # the reading through the low-pass Tf
        e = (ym if self.controller in (1, 3, 4, 5, 6, 7, 8, 9) else ymf) - rr
        e_raw = e   # plain PID: on the low-passed reading
        if self.controller in (1, 2, 3, 4, 5, 6, 7, 8, 9):   # pid_controller.c: deadband, half gain to 10 mm at a still target (no
            e = math.copysign(max(abs(e) - dead, 0.0), e)          # target speed fed forward), double beyond 20 mm
            up = kp * e if ff != 0.0 else 0.5 * kp * e if abs(e) <= 10.0 else kp * (e - math.copysign(5.0, e))
            if abs(e) > 20.0 and self.controller != 9:
                up += kp * (e - math.copysign(20.0, e))
        else:
            up = kp * e
        ud = kp * td / ts * (ymf - ymf1) if td > 0 else 0.0
        ui = 0.0
        if ti > 0:
            ui = ui1 + kp * ts / ti * (e + e1) / 2
            u_try = up + ui + ud + ff
            if (u_try > MAX_SPEED_MM_S and e > 0) or (u_try < -MAX_SPEED_MM_S and e < 0):
                ui = ui1
            ui = max(-MAX_SPEED_MM_S, min(MAX_SPEED_MM_S, ui))
        if self.controller in (1, 2, 3, 4, 5, 6, 7, 8, 9):   # correction (P + target speed) slew-limited below 60 mm/s
            c = max(-MAX_SPEED_MM_S, min(MAX_SPEED_MM_S, up + ff))
            if self.controller == 9:        # the braking curve: stop-safe speed for this error
                lim = 5000.0 * (math.sqrt(0.103 ** 2 + 2 * (abs(e_raw) + 5.0) / (1.08 * 5000.0)) - 0.103)
                c = max(-lim, min(lim, c))
            cl = 0.0 if first else getattr(self, "_corr", 0.0)
            step = 1000.0 * ts
            self._corr = c if abs(c) >= 60.0 else max(cl - step, min(cl + step, c))
            self.u = max(-MAX_SPEED_MM_S, min(MAX_SPEED_MM_S, self._corr + ffr))
        else:
            self.u = max(-MAX_SPEED_MM_S, min(MAX_SPEED_MM_S, up + ui + ud + ff))
        self._pid_state = [ui, ymf, e]

    def _profile(self, r, m, init):
        """pid_controller.c profile(): the setpoint moves to r along a trapezoid (400 mm/s, 3000 mm/s^2) from the
        distance at the start; returns the profiled setpoint and its speed fed forward."""
        rate, acc, ts, K = 400.0, 3000.0, SAMPLE_PERIOD_S, 1.08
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
        """pid_controller.c predict() with kalman2_filter.c: own travel per frame (K x travel) into the two-state
        filter, delayed by KALMAN2_DELAY_SAMPLES; v capped at 30 mm/s; m = d + v tau - Unseen;
        ff = deadband(v, max(8 mm/s, sensor step per s)) / K."""
        K, ts, n = 1.08, SAMPLE_PERIOD_S, _Kalman2.N
        y = float(round(y))                 # App_DistanceMm: whole mm
        pos = self.position
        if self._pred is None:
            self._pred = {"kf": _Kalman2(), "last": pos}
            init = True
        else:
            init = False
        P, kf = self._pred, self._pred["kf"]
        travel = pos - P["last"]
        P["last"] = pos
        if init or abs(travel) > 8.0:       # new start or new zero
            kf.started = False
            travel = 0.0
        d = kf.update(y, K * travel, self.sigma_a)
        v = max(-30.0, min(30.0, kf.v)) if kf.started else 0.0
        ff = math.copysign(max(abs(v) - max(8.0, sensor_step_mm(d)), 0.0), v) / K
        self._est = d                       # the estimate alone (controller 3), and the unseen travel (4)
        self._unseen = kf.unseen()
        return d + v * n * ts - kf.unseen(), ff

    def set_controller(self, n):
        self._wire(0.0015)
        self._update()
        if n not in (0, 1, 2, 3, 4, 5, 6, 7, 8, 9):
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

    def set_sigma_a(self, x):
        """REG_KALMAN_SIGMA_A: 0, negative or NaN means the default."""
        self._wire(0.002)
        self._update()
        self.sigma_a = float(x) if x == x and x > 0 else SIGMA_A_DEFAULT

    def read_sigma_a(self):
        return self.sigma_a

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
