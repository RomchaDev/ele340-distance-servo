"""Distance sensor calibration: the sweep with the LinMot, round alignment, noise and the curve fit.
No GUI here; calibrate_screen.py drives it. Plan and decisions: docs/sensor-calibration.md.
"""

import datetime
import json
import threading
from dataclasses import asdict, dataclass, field

import numpy as np

from servo_link import (CAL_END_MARGIN_MM, COMMAND_CALIBRATE, COMMAND_STOP, INPUT_INVERSE,
                        SAMPLE_PERIOD_S, CurveParams)

CAL_SPEED_MM_S = 20.0       # calibration.c
POSITION_TOLERANCE_MM = 0.1
STATE_ESTOP, STATE_CALIBRATING = 2, 3


@dataclass
class Settings:
    stroke_mm: float = 290.0        # usable LinMot stroke, from the slider label and the frame
    start_mm: float = 200.0         # nearest distance sensor-target
    end_mm: float = 1500.0          # farthest distance
    step_mm: float = 1.0
    overlap_mm: float = 5.0         # least overlap between rounds: a check that neighbouring rounds agree
    line_mm: float = 100.0          # spacing of the drawn lines on the ruler: every round starts on one
    settle_s: float = 0.15          # after each move, before reading
    readings_per_step: int = 6      # 10 ms readings per step (the sensor updates every 28-48 ms)
    overlap_readings: int = 40      # per step inside an overlap (~10 sensor updates): the alignment needs less noise
    dwell_every: int = 20           # steps between two noise dwells
    dwell_s: float = 2.5            # standstill per noise dwell
    away: bool = True               # positive LinMot travel moves the sensor away from the target

    def usable_stroke(self):
        """The usable stroke: the LinMot stroke minus the end margin the control node keeps [mm]."""
        return self.stroke_mm - CAL_END_MARGIN_MM

    def spacing(self):
        """Distance between the placements of two rounds: whole ruler lines, leaving at least the overlap."""
        return np.floor((self.usable_stroke() - self.overlap_mm) / self.line_mm + 1e-9) * self.line_mm

    def overlap(self):
        """The actual overlap of two neighbouring rounds: usable stroke minus spacing [mm]."""
        return self.usable_stroke() - self.spacing()

    def check(self):
        """Raises ValueError if the distances, stroke, step, readings per step or dwell interval make no sweep."""
        if self.end_mm <= self.start_mm:
            raise ValueError("The end distance must be larger than the start distance.")
        if self.spacing() < self.line_mm:
            raise ValueError("The stroke is too short to reach from one ruler line to the next with this overlap.")
        if self.step_mm <= 0 or self.readings_per_step < 1 or self.dwell_every < 1:
            raise ValueError("Step, readings per step and dwell interval must be positive.")


@dataclass
class Round:
    lo_mm: float                    # distance range covered
    hi_mm: float

    @property
    def travel_mm(self):
        """The LinMot travel of the round: the length of its distance range [mm]."""
        return self.hi_mm - self.lo_mm

    def zero_distance(self, away):  # distance at LinMot position 0, where the user places the target
        return self.lo_mm if away else self.hi_mm


def plan_rounds(s):
    """Rounds whose placement (the target's distance with the LinMot at 0 mm) is on a drawn ruler line, one
    spacing apart, near first. Each round takes its absolute distance from its own placement, so an error
    in one round does not carry into the next; the overlap only checks that neighbours agree."""
    s.check()
    u, step, line = s.usable_stroke(), s.spacing(), s.line_mm
    rounds = []
    if s.away:                          # placement at the round's near end
        lo = np.ceil(s.start_mm / line - 1e-9) * line
        while True:
            rounds.append(Round(float(lo), float(lo + u)))
            if lo + u >= s.end_mm - 1e-6:
                return rounds
            lo += step
    hi = np.floor((s.start_mm + u) / line + 1e-9) * line   # placement at the round's far end
    while True:
        rounds.append(Round(float(hi - u), float(hi)))
        if hi >= s.end_mm - 1e-6:
            return rounds
        hi += step


def step_count(r, s):
    """Number of points in round r: one per step over its travel, both ends included."""
    return int(np.floor(r.travel_mm / s.step_mm + 1e-9)) + 1


def in_overlap(k, n_rounds, travel, r, s):
    """True if the point at `travel` in round k lies in its overlap with the previous or the next round."""
    ov = s.overlap()
    start_end, end_end = travel <= ov, travel >= r.travel_mm - ov
    if not s.away:                      # travel brings the target closer: the previous (nearer) round is at the end
        start_end, end_end = end_end, start_end
    return (k > 0 and start_end) or (k < n_rounds - 1 and end_end)


def step_cost_s(s, readings):
    """Estimated time of one step [s]: the move and its check, settling and `readings` readings."""
    move = s.step_mm / CAL_SPEED_MM_S + 0.1     # approach and position check
    return move + s.settle_s + readings * SAMPLE_PERIOD_S + 0.05


def estimate_s(s):
    """Estimated time of the whole sweep [s]: every step, the noise dwells and each round's move back."""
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
    shifts_mm: list = field(default_factory=list)  # shift applied per round (0: placements trusted)
    mismatch_mm: list = field(default_factory=list)  # per round: how far it lies off the previous one
    date: str = ""
    note: str = ""

    def arrays(self):
        """Distances and voltages of all points, as two numpy arrays."""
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
        """Keeps the link, settings and emit; plans the rounds and the total time estimate."""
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
        """Runs the sweep (_main) in a daemon thread."""
        threading.Thread(target=self._main, daemon=True).start()

    # ---------------------------------------------------------------- helpers
    def _progress(self, cost):
        """Adds a step's planned time to the done part; reports the fraction and the time left at the actual pace."""
        self.done_cost += cost
        frac = min(self.done_cost / self.total_cost, 1.0)
        elapsed = self.link.clock() - self.t_start
        rate = elapsed / self.done_cost if self.done_cost > 0 else 1.0
        self.emit("progress", fraction=frac, eta_s=max(self.total_cost - self.done_cost, 0.0) * rate)

    def _status(self, need_calibrating=True):
        """Reads the status; raises Cancelled on cancel, RuntimeError if the node has left calibration mode."""
        if self.cancel.is_set():
            raise Cancelled()
        st = self.link.read_status()
        if need_calibrating and st.state != STATE_CALIBRATING:
            why = "the stop button SW1 is pressed" if st.state == STATE_ESTOP else \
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
        """Moves the LinMot to `mm`, waits until it is within 0.1 mm (RuntimeError on timeout); returns the status."""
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
        """Runs the sweep and reports done, cancelled or error; stops the LinMot on cancel or error."""
        try:
            self.emit("done", data=self._run())
        except Cancelled:
            self._stop()
            self.emit("cancelled")
        except Exception as e:          # report every failure to the user, never leave the LinMot moving
            self._stop()
            self.emit("error", text=str(e))

    def _stop(self):
        """Sends STOP to the control node, ignoring any error."""
        try:
            self.link.set_command(COMMAND_STOP)
        except Exception:
            pass

    def _run(self):
        """The sweep: placement prompts, each round's steps and noise dwells, the overlap check; returns the data."""
        s = self.s
        data = CalibrationData(settings=s, date=datetime.datetime.now().isoformat(timespec="seconds"))
        sign = 1.0 if s.away else -1.0
        first = self.rounds[0].zero_distance(s.away)
        self._wait_user(
            "1. Home the drive (Home button): the slider stops at its 0 mm, 10 mm from the end stop.\n"
            f"2. Place the target exactly {place_text(first, s)}: every round takes its distance from "
            "its placement.\nThen press Continue.", need_calibrating=False)
        self.link.user_placed_target(first)
        self.link.set_stroke(s.stroke_mm)
        self.link.set_command(COMMAND_CALIBRATE)
        self._status()                      # raises if the control node refused (stop button, stroke)
        self.t_start = self.link.clock()

        for k, r in enumerate(self.rounds):
            d0 = r.zero_distance(s.away)
            if k > 0:
                self._wait_user(
                    f"Round {k + 1} of {len(self.rounds)}: the LinMot is back at its start.\n"
                    f"Move the target exactly {place_text(d0, s)}. Then press Continue.",
                    need_calibrating=True)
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
        data.mismatch_mm = align_rounds(data, apply=False)
        data.shifts_mm = [0.0] * len(self.rounds)
        for k, m in enumerate(data.mismatch_mm):
            if abs(m) > OVERLAP_WARN_MM:
                self.emit("warning", text=f"Round {k + 1} lies {m:+.0f} mm off round {k} where they overlap. "
                          f"Check the placement {place_text(self.rounds[k].zero_distance(s.away), s)} "
                          "and repeat the sweep, or something besides the target was in the beam.")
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
OVERLAP_WARN_MM = 10.0      # neighbouring rounds further apart than this: a placement or the beam was off


def clip_floor_v(data):
    """Voltage below which a point is at the amplifier's floor (the far end clipped by the offset)."""
    v = np.array([p["voltage_v"] for p in data.points])
    return float(np.percentile(v, 1)) + CLIP_MARGIN_V


def usable_d_max(data):
    """Farthest distance whose voltage is above the clip floor."""
    d, v = data.arrays()
    above = d[v > clip_floor_v(data)]
    return float(above.max()) if above.size else float(d.max())


def place_text(d, s):
    """'on the 50 cm line (500 mm from the sensor)', or the distance alone off the lines."""
    if abs(d / s.line_mm - round(d / s.line_mm)) < 1e-6:
        return f"on the {d / 10:.0f} cm line ({d:.0f} mm from the sensor)"
    return f"{d:.0f} mm from the sensor"


def _overlap_shift(pd, pv, cd, cv, prev_in, cur_in):
    """Mean distance error of the new round's points cur_in, read on a line V(d) through prev_in."""
    if prev_in.sum() < 5 or cur_in.sum() < 5:
        return None
    a, b = np.polyfit(pd[prev_in], pv[prev_in], 1)              # V = a d + b
    if abs(a) <= MIN_ALIGN_SLOPE:
        return None
    return float(np.mean((cv[cur_in] - b) / a - cd[cur_in]))


def align_rounds(data, apply=True):
    """How far each round lies off the previous one in their overlap [mm]; with apply, each round is also
    shifted onto the previous one (for sweeps whose rounds were placed roughly).
    The same distance gives the same voltage in both rounds, so the shift is the placement error.
    Two passes. The first uses only voltages both rounds measured, so it works even when a placement
    error has shortened the overlap: a straight line V(d) through the previous round's points in that
    band turns the new round's voltages in it into distances. The second repeats this over the overlap
    in distance that the first pass found, where both rounds cover the same stretch and the line is
    not biased by points picked out by their noise. Clipped points (at the amplifier's floor) say
    nothing about the distance and are left out; a round without a usable overlap keeps its hand
    placement (shift 0)."""
    floor = clip_floor_v(data)
    shifts = [0.0]
    rounds = sorted({p["round"] for p in data.points})
    for k in rounds[1:]:
        prev = [p for p in data.points if p["round"] == k - 1 and p["voltage_v"] > floor]
        cur = [p for p in data.points if p["round"] == k]
        use = [p for p in cur if p["voltage_v"] > floor]
        shift = 0.0
        if prev and use:
            pd, pv = (np.array([p[f] for p in prev]) for f in ("distance_mm", "voltage_v"))
            cd, cv = (np.array([p[f] for p in use]) for f in ("distance_mm", "voltage_v"))
            lo, hi = max(pv.min(), cv.min()), min(pv.max(), cv.max())
            shift = _overlap_shift(pd, pv, cd, cv, (pv >= lo) & (pv <= hi), (cv >= lo) & (cv <= hi))
            if shift is not None:
                sd = cd + shift
                lo, hi = max(pd.min(), sd.min()), min(pd.max(), sd.max())
                second = _overlap_shift(pd, pv, sd, cv, (pd >= lo) & (pd <= hi), (sd >= lo) & (sd <= hi))
                shift += second or 0.0
            shift = shift or 0.0
        if apply:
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
    """Fits a polynomial distance(u), u = 1/V or V scaled to -1..1, over d_min..d_max; returns it with its errors."""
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
    """Writes the calibration (settings, points, dwells and, if given, the fit) to a JSON file."""
    doc = {"format": "ele340-calibration-1", "date": data.date, "note": data.note,
           "settings": asdict(data.settings), "points": data.points, "dwells": data.dwells,
           "shifts_mm": data.shifts_mm, "mismatch_mm": data.mismatch_mm}
    if fit is not None:
        doc["fit"] = {**fit.curve.to_dict(), "rms_mm": fit.rms_mm, "max_mm": fit.max_mm, "d_range": fit.d_range}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1)


def load(path):
    """Reads a calibration file: returns (CalibrationData, the stored curve or None)."""
    with open(path, encoding="utf-8") as f:
        doc = json.load(f)
    data = CalibrationData(Settings(**doc["settings"]), doc["points"], doc["dwells"], doc.get("shifts_mm", []),
                           doc.get("mismatch_mm", []), doc.get("date", ""), doc.get("note", ""))
    curve = CurveParams.from_dict(doc["fit"]) if "fit" in doc else None
    return data, curve
