"""Distance sensor calibration: the sweep with the LinMot, round alignment, noise and the curve fit.
No GUI here; calibrate_screen.py drives it. Plan and decisions: docs/sensor-calibration.md.
"""

import datetime
import json
import threading
from dataclasses import asdict, dataclass, field

import numpy as np

from servo_link import (CAL_END_MARGIN_MM, COMMAND_CALIBRATE, COMMAND_STOP, INPUT_INVERSE, INPUT_VOLTAGE,
                        SAMPLE_PERIOD_S, CurveParams)

CAL_SPEED_MM_S = 20.0       # calibration.c
POSITION_TOLERANCE_MM = 0.1
STATE_ESTOP, STATE_CALIBRATING = 2, 3


@dataclass
class Settings:
    stroke_mm: float = 290.0        # usable LinMot stroke, from the slider label and the frame
    start_mm: float = 200.0         # nearest distance sensor-target (measured carefully: the absolute reference)
    end_mm: float = 1500.0          # farthest distance
    step_mm: float = 1.0
    overlap_mm: float = 30.0        # between rounds, for the alignment
    settle_s: float = 0.15          # after each move, before reading
    readings_per_step: int = 6      # 10 ms readings per step (the sensor updates every 28-48 ms)
    overlap_readings: int = 40      # per step inside an overlap (~10 sensor updates): the alignment needs less noise
    dwell_every: int = 20           # steps between two noise dwells
    dwell_s: float = 2.5            # standstill per noise dwell
    away: bool = True               # positive LinMot travel moves the sensor away from the target

    def usable_stroke(self):
        return self.stroke_mm - CAL_END_MARGIN_MM

    def check(self):
        if self.end_mm <= self.start_mm:
            raise ValueError("The end distance must be larger than the start distance.")
        if self.usable_stroke() <= self.overlap_mm + 10 * self.step_mm:
            raise ValueError("The stroke is too short for this overlap.")
        if self.step_mm <= 0 or self.readings_per_step < 1 or self.dwell_every < 1:
            raise ValueError("Step, readings per step and dwell interval must be positive.")


@dataclass
class Round:
    lo_mm: float                    # distance range covered
    hi_mm: float

    @property
    def travel_mm(self):
        return self.hi_mm - self.lo_mm

    def zero_distance(self, away):  # distance at LinMot position 0, where the user places the target
        return self.lo_mm if away else self.hi_mm


def plan_rounds(s):
    s.check()
    rounds, lo = [], s.start_mm
    while True:
        hi = min(lo + s.usable_stroke(), s.end_mm)
        rounds.append(Round(lo, hi))
        if hi >= s.end_mm - 1e-6:
            break
        lo = hi - s.overlap_mm
    if not s.away:                      # the LinMot start is the far end of each round: begin far away
        rounds.reverse()
    return rounds


def step_count(r, s):
    return int(np.floor(r.travel_mm / s.step_mm + 1e-9)) + 1


def in_overlap(k, n_rounds, travel, r, s):
    return (k > 0 and travel <= s.overlap_mm) or (k < n_rounds - 1 and travel >= r.travel_mm - s.overlap_mm)


def step_cost_s(s, readings):
    move = s.step_mm / CAL_SPEED_MM_S + 0.1     # approach and position check
    return move + s.settle_s + readings * SAMPLE_PERIOD_S + 0.05


def estimate_s(s):
    total = 0.0
    rounds = plan_rounds(s)
    for k, r in enumerate(rounds):
        n = step_count(r, s)
        for i in range(n):
            ov = in_overlap(k, len(rounds), i * s.step_mm, r, s)
            total += step_cost_s(s, s.overlap_readings if ov else s.readings_per_step)
        total += (n // s.dwell_every) * s.dwell_s + r.travel_mm / CAL_SPEED_MM_S + 1.0
    return total


@dataclass
class CalibrationData:
    settings: Settings
    points: list = field(default_factory=list)     # dict: round, travel_mm, distance_mm, voltage_v, std_v, n
    dwells: list = field(default_factory=list)     # dict: + min_v, max_v
    shifts_mm: list = field(default_factory=list)  # alignment shift per round
    date: str = ""
    note: str = ""

    def arrays(self):
        d = np.array([p["distance_mm"] for p in self.points])
        v = np.array([p["voltage_v"] for p in self.points])
        return d, v


class Cancelled(Exception):
    pass


class CalibrationRun:
    """Runs the sweep in a worker thread. `emit(kind, **data)` reports to the GUI:
    instruction(text, wait), progress(fraction, eta_s), point(round, distance_mm, voltage_v),
    status(status), warning(text), done(data), cancelled(), error(text)."""

    def __init__(self, link, settings, emit):
        self.link = link
        self.s = settings
        self.emit = emit
        self.proceed = threading.Event()
        self.cancel = threading.Event()
        self.rounds = plan_rounds(settings)
        self.total_cost = estimate_s(settings)
        self.done_cost = 0.0
        self.t_start = None

    def start(self):
        threading.Thread(target=self._main, daemon=True).start()

    # ---------------------------------------------------------------- helpers
    def _progress(self, cost):
        self.done_cost += cost
        frac = min(self.done_cost / self.total_cost, 1.0)
        elapsed = self.link.clock() - self.t_start
        rate = elapsed / self.done_cost if self.done_cost > 0 else 1.0
        self.emit("progress", fraction=frac, eta_s=max(self.total_cost - self.done_cost, 0.0) * rate)

    def _status(self, need_calibrating=True):
        if self.cancel.is_set():
            raise Cancelled()
        st = self.link.read_status()
        if need_calibrating and st.state != STATE_CALIBRATING:
            why = "the emergency stop is active" if st.state == STATE_ESTOP else \
                  "the control node left calibration mode (PC link lost for 1 s, or the USER button)"
            raise RuntimeError(f"Calibration stopped: {why}.")
        return st

    def _wait_user(self, text, need_calibrating):
        """Waits for Continue; polls meanwhile, because calibration mode stops after 1 s without a request."""
        self.proceed.clear()
        self.emit("instruction", text=text, wait=True)
        while not self.proceed.is_set():
            self.emit("status", status=self._status(need_calibrating))
            self.link.sleep(0.2)
        self.emit("instruction", text="Running...", wait=False)

    def _move_to(self, mm):
        self.link.set_cal_target(mm)
        st = self._status()
        timeout = self.link.clock() + abs(st.linmot_mm - mm) / CAL_SPEED_MM_S + 5.0
        while abs(st.linmot_mm - mm) > POSITION_TOLERANCE_MM:
            if self.link.clock() > timeout:
                raise RuntimeError(f"The LinMot did not reach {mm:.1f} mm (at {st.linmot_mm:.1f} mm).")
            self.link.sleep(0.02)
            st = self._status()
        return st

    def _samples(self, n=None, seconds=None):
        """New voltage readings, each once (by the sample counter): n of them, or for `seconds`."""
        st = self._status()
        last, values = st.sample_count, []
        t_end = self.link.clock() + (seconds or 0.0)
        timeout = self.link.clock() + (n or 0) * SAMPLE_PERIOD_S + (seconds or 0.0) + 2.0
        while (n is not None and len(values) < n) or (seconds is not None and self.link.clock() < t_end):
            if self.link.clock() > timeout:
                raise RuntimeError("No new voltage from the sensor node (sensor link?).")
            self.link.sleep(SAMPLE_PERIOD_S / 2)
            st = self._status()
            if st.sample_count != last:
                last = st.sample_count
                values.append(st.voltage_v)
        return np.array(values)

    # ---------------------------------------------------------------- the sweep
    def _main(self):
        try:
            self.emit("done", data=self._run())
        except Cancelled:
            self._stop()
            self.emit("cancelled")
        except Exception as e:          # report every failure to the user, never leave the LinMot moving
            self._stop()
            self.emit("error", text=str(e))

    def _stop(self):
        try:
            self.link.set_command(COMMAND_STOP)
        except Exception:
            pass

    def _run(self):
        s = self.s
        data = CalibrationData(settings=s, date=datetime.datetime.now().isoformat(timespec="seconds"))
        sign = 1.0 if s.away else -1.0
        first = self.rounds[0].zero_distance(s.away)
        self._wait_user(
            "1. Home the drive (Home button): the slider stops at its 0 mm, 10 mm from the end stop.\n"
            f"2. Place the target {first:.0f} mm from the sensor. Measure carefully: this is the absolute "
            "reference of the whole curve.\nThen press Continue.", need_calibrating=False)
        self.link.user_placed_target(first)
        self.link.set_stroke(s.stroke_mm)
        self.link.set_command(COMMAND_CALIBRATE)
        self._status()                      # raises if the control node refused (e-stop, stroke)
        self.t_start = self.link.clock()

        for k, r in enumerate(self.rounds):
            d0 = r.zero_distance(s.away)
            if k > 0:
                self._wait_user(
                    f"Round {k + 1} of {len(self.rounds)}: the LinMot is back at its start.\n"
                    f"Move the target to {d0:.0f} mm from the sensor (roughly is enough: the overlap "
                    "with the last round corrects it). Then press Continue.", need_calibrating=True)
                self.link.user_placed_target(d0)
            for i in range(step_count(r, s)):
                travel = i * s.step_mm
                readings = s.overlap_readings if in_overlap(k, len(self.rounds), travel, r, s) else s.readings_per_step
                self._move_to(travel)
                self.link.sleep(s.settle_s)
                v = self._samples(n=readings)
                p = {"round": k, "travel_mm": travel, "distance_mm": d0 + sign * travel,
                     "voltage_v": float(v.mean()), "std_v": float(v.std()), "n": int(v.size)}
                data.points.append(p)
                self.emit("point", round=k, distance_mm=p["distance_mm"], voltage_v=p["voltage_v"])
                cost = step_cost_s(s, readings)
                if i > 0 and i % s.dwell_every == 0:
                    w = self._samples(seconds=s.dwell_s)
                    data.dwells.append({**p, "voltage_v": float(w.mean()), "std_v": float(w.std()),
                                        "n": int(w.size), "min_v": float(w.min()), "max_v": float(w.max())})
                    cost += s.dwell_s
                self._progress(cost)
                if k == 0 and travel >= 40.0 and travel - s.step_mm < 40.0:
                    self._check_direction(data.points)
            self._move_to(0.0)
            self._progress(r.travel_mm / CAL_SPEED_MM_S + 1.0)

        self.link.set_command(COMMAND_STOP)
        data.shifts_mm = align_rounds(data)
        return data

    def _check_direction(self, points):
        """On the far side the voltage falls about 5 mV per mm near 20-30 cm. A flat start is the clipped
        plateau, not a wrong direction, so only a clear rise warns."""
        d = np.array([p["distance_mm"] for p in points])
        v = np.array([p["voltage_v"] for p in points])
        if np.polyfit(d, v, 1)[0] > 0.0005:
            self.emit("warning", text="The voltage rises while the distance should grow. Check the direction "
                                      "setting, or the target is closer than about 15 cm (fold-back).")


# ---------------------------------------------------------------- after the sweep
CLIP_MARGIN_V = 0.02        # points closer than this to the lowest voltage count as clipped (amplifier floor)
MIN_ALIGN_SLOPE = 2e-5      # V/mm; a flatter overlap cannot tell the distance, so the round keeps its placement


def clip_floor_v(data):
    """Voltage below which a point is at the amplifier's floor (the far end clipped by the offset)."""
    v = np.array([p["voltage_v"] for p in data.points])
    return float(np.percentile(v, 1)) + CLIP_MARGIN_V


def usable_d_max(data):
    """Farthest distance whose voltage is above the clip floor."""
    d, v = data.arrays()
    above = d[v > clip_floor_v(data)]
    return float(above.max()) if above.size else float(d.max())


def align_rounds(data):
    """Shifts each round so that its overlap with the previous round lies on it; returns the shifts [mm].
    The same distance gives the same voltage in both rounds, so the shift is the placement error.
    A straight line through the previous round's overlap (short enough to be straight) turns each
    voltage of the new round into a distance; averaging over the overlap keeps the noise down.
    Clipped points (at the amplifier's floor) say nothing about the distance and are left out; a round
    without a usable overlap keeps its hand placement (shift 0)."""
    floor = clip_floor_v(data)
    shifts = [0.0]
    rounds = sorted({p["round"] for p in data.points})
    for k in rounds[1:]:
        prev = [p for p in data.points if p["round"] == k - 1 and p["voltage_v"] > floor]
        cur = [p for p in data.points if p["round"] == k]
        use = [p for p in cur if p["voltage_v"] > floor]
        shift = 0.0
        if use:
            cd = np.array([p["distance_mm"] for p in use])
            cv = np.array([p["voltage_v"] for p in use])
            po = [p for p in prev if cd.min() <= p["distance_mm"] <= cd.max()]  # previous round's part of the overlap
            if len(po) >= 5:
                pd = np.array([p["distance_mm"] for p in po])
                pv = np.array([p["voltage_v"] for p in po])
                a, b = np.polyfit(pd, pv, 1)                        # V = a d + b
                ov = (cd >= pd.min()) & (cd <= pd.max())
                if ov.sum() >= 5 and abs(a) > MIN_ALIGN_SLOPE:
                    shift = float(np.mean((cv[ov] - b) / a - cd[ov]))
        for p in cur:
            p["distance_mm"] += shift
        for w in data.dwells:
            if w["round"] == k:
                w["distance_mm"] += shift
        shifts.append(shift)
    return shifts


@dataclass
class Fit:
    curve: CurveParams
    rms_mm: float
    max_mm: float
    d_range: tuple


def fit_curve(data, degree, input_kind=INPUT_INVERSE, d_min=None, d_max=None):
    d, v = data.arrays()
    d_min = d.min() if d_min is None else d_min
    d_max = d.max() if d_max is None else d_max
    use = (d >= d_min) & (d <= d_max) & (v > 0)
    if use.sum() < degree + 2:
        raise ValueError("Too few points in the fit range for this degree.")
    u = 1.0 / v[use] if input_kind == INPUT_INVERSE else v[use]
    offset, scale = (u.max() + u.min()) / 2.0, (u.max() - u.min()) / 2.0 or 1.0
    coef = np.polynomial.polynomial.polyfit((u - offset) / scale, d[use], degree)
    curve = CurveParams(input_kind, float(offset), float(scale), [float(c) for c in coef])
    err = curve.distance_mm(v[use]) - d[use]
    return Fit(curve, float(np.sqrt(np.mean(err ** 2))), float(np.max(np.abs(err))), (float(d_min), float(d_max)))


def noise_table(data, curve=None):
    """Per noise dwell: distance, standard deviation [mV] and, with a curve, [mm] (std_V x |dd/dV|)."""
    rows = []
    for w in sorted(data.dwells, key=lambda w: w["distance_mm"]):
        row = {"distance_mm": w["distance_mm"], "voltage_v": w["voltage_v"], "std_mv": 1000 * w["std_v"],
               "p2p_mv": 1000 * (w["max_v"] - w["min_v"]), "n": w["n"]}
        if curve is not None:
            dv = 0.002
            slope = abs(float(curve.distance_mm(w["voltage_v"] + dv) - curve.distance_mm(w["voltage_v"] - dv)) / (2 * dv))
            row["std_mm"] = w["std_v"] * slope
        rows.append(row)
    return rows


# ---------------------------------------------------------------- calibration file
def save(path, data, fit=None):
    doc = {"format": "ele340-calibration-1", "date": data.date, "note": data.note,
           "settings": asdict(data.settings), "points": data.points, "dwells": data.dwells,
           "shifts_mm": data.shifts_mm}
    if fit is not None:
        doc["fit"] = {**fit.curve.to_dict(), "rms_mm": fit.rms_mm, "max_mm": fit.max_mm, "d_range": fit.d_range}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1)


def load(path):
    with open(path, encoding="utf-8") as f:
        doc = json.load(f)
    data = CalibrationData(Settings(**doc["settings"]), doc["points"], doc["dwells"], doc.get("shifts_mm", []),
                           doc.get("date", ""), doc.get("note", ""))
    curve = CurveParams.from_dict(doc["fit"]) if "fit" in doc else None
    return data, curve
