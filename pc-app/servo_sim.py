"""Simulated control node with LinMot and Sharp sensor, same interface as ServoLink.

For trying the app without the rig and for the automatic test. Models: the datasheet curve of the
GP2Y0A02YK0F, sensor noise, the LT1789 input clipping and output floor, the RP1 wiper offset, a
voltage frame every 10 ms (the sensor updating every 38 ms), the LinMot moving at the calibration speed, the 1 s PC watchdog of
calibration mode, and the user placing the target a few mm off in later rounds.
"""

import random
import time

import numpy as np

from servo_link import (CAL_END_MARGIN_MM, COMMAND_CALIBRATE, COMMAND_RUN, COMMAND_STOP, SAMPLE_PERIOD_S,
                        CurveParams, Status)

# GP2Y0A02YK0F, datasheet Fig. 2 (white paper), far side
CURVE_CM = [15, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160]
CURVE_V = [2.75, 2.53, 2.0, 1.55, 1.25, 1.05, 0.9, 0.82, 0.73, 0.66, 0.6, 0.55, 0.5, 0.47, 0.44, 0.42]
WIPER_V = 0.33
CLIP_V = 2.3                # LT1789 input range: V3.3_A - 1 V
FLOOR_V = 0.06              # LT1789 output swing low
NOISE_V = 0.004             # sensor noise, standard deviation; new with every sensor update
SENSOR_PERIOD_S = 0.0383    # GP2Y0A02YK0F, datasheet Fig. 1: the output holds between updates
CAL_SPEED_MM_S = 20.0
PC_TIMEOUT_S = 1.0


def sensor_voltage(d_mm):
    """PB1 voltage without noise: sensor curve, clipped at the LT1789 input, minus the wiper."""
    v = np.interp(d_mm / 10.0, CURVE_CM, CURVE_V)
    return max(min(v, CLIP_V) - WIPER_V, FLOOR_V)


class SimServo:
    """realtime_factor None: virtual time, sleep() returns at once (tests). A number: wall-clock time
    runs that much faster (GUI demo)."""

    def __init__(self, realtime_factor=None, placement_error_mm=4.0, seed=1):
        self.name = "simulator"
        self._factor = realtime_factor
        self._t0 = time.monotonic()
        self._virtual = 0.0
        self._rng = random.Random(seed)
        self._placement_error = placement_error_mm
        self._target_distance = 300.0       # true distance at LinMot position 0
        self._placements = 0
        self.direction = +1                 # +: positive travel moves the sensor away from the target
        self.mode = COMMAND_STOP
        self.stroke = 0
        self.target = 0.0
        self.position = 0.0
        self._last_t = 0.0
        self._last_request = 0.0
        self._last_request_real = time.monotonic()
        self.curve = None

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

    def user_placed_target(self, distance_mm):
        """The PC asked the user to put the target here; later placements are a few mm off."""
        err = 0.0 if self._placements == 0 else self._rng.uniform(-self._placement_error, self._placement_error)
        self._placements += 1
        self._target_distance = distance_mm + err

    # ---------------------------------------------------------------- device model
    def _update(self):
        t = self.clock()
        dt = t - self._last_t
        self._last_t = t
        # the firmware's watchdog counts real time; in virtual time (tests) the virtual gap
        gap = t - self._last_request if self._factor is None else time.monotonic() - self._last_request_real
        if self.mode == COMMAND_CALIBRATE:
            if gap > PC_TIMEOUT_S:
                self.mode = COMMAND_STOP        # the firmware stops the calibration without the PC
            else:
                step = CAL_SPEED_MM_S * dt
                e = self.target - self.position
                self.position += max(-step, min(step, e))
        self._last_request = t
        self._last_request_real = time.monotonic()

    def _true_distance(self):
        return self._target_distance + self.direction * self.position

    def _voltage(self):
        update = int(self.clock() / SENSOR_PERIOD_S)
        noise = random.Random(update * 7919 + 13).gauss(0.0, NOISE_V)
        return sensor_voltage(self._true_distance()) + noise

    # ---------------------------------------------------------------- ServoLink interface
    def read_status(self):
        self._update()
        sample = int(self.clock() / SAMPLE_PERIOD_S)
        v = max(self._voltage(), 0.0)
        dist = 0
        if self.curve is not None:
            d = float(self.curve.distance_mm(v))
            dist = int(round(d)) if 200 <= d <= 1500 else 0
        return Status(command=self.mode, state=self.mode, distance_mm=dist, sensor_state=0,
                      voltage_v=round(v * 10000) / 10000.0, sample_count=sample & 0xFFFF,
                      linmot_mm=round(self.position * 10) / 10.0, cal_target_mm=self.target, stroke_mm=self.stroke,
                      curve_count=self.curve.count if self.curve else 0)

    def set_command(self, command):
        self._update()
        if command == COMMAND_CALIBRATE and self.stroke > 0 and self.mode == COMMAND_STOP:
            self.mode = COMMAND_CALIBRATE
            self.position = 0.0             # the user retracted it by hand: here is the zero
            self.target = 0.0
        elif command == COMMAND_RUN and self.curve is not None and self.mode == COMMAND_STOP:
            self.mode = COMMAND_RUN
        else:
            self.mode = COMMAND_STOP

    def set_stroke(self, mm):
        self._update()
        if not 50 <= mm <= 1000:
            raise ValueError("stroke rejected (Modbus exception 3)")
        self.stroke = int(round(mm))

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
