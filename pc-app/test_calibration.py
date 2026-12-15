"""Runs a whole calibration against the simulator (virtual time, a few seconds) and checks the result.
python test_calibration.py
"""

import os
import tempfile

import numpy as np

import calibration as cal
from servo_link import (INPUT_INVERSE, INPUT_VOLTAGE, CurveParams, float_to_regs, parse_curve, regs_to_float)
from servo_sim import SimServo, sensor_voltage


def run_sim(settings, direction=+1):
    sim = SimServo(realtime_factor=None, placement_error_mm=5.0, seed=3)
    sim.direction = direction
    placed = []
    original = sim.user_placed_target

    def placed_hook(d):
        original(d)
        placed.append(sim._target_distance - d)     # the simulated placement error
    sim.user_placed_target = placed_hook

    events = []
    run = None

    def emit(kind, **data):
        events.append((kind, data))
        if kind == "instruction" and data["wait"]:
            run.proceed.set()                       # the "user" presses Continue at once
    run = cal.CalibrationRun(sim, settings, emit)
    run._main()                                     # synchronously, in this thread
    return sim, events, placed


def firmware_convert(curve, volts):
    """curve.c in float32: Horner, as on the microcontroller."""
    f = np.float32
    u = f(1.0) / f(volts) if curve.input == INPUT_INVERSE else f(volts)
    x = (u - f(curve.offset)) / f(curve.scale)
    d = f(curve.coef[-1])
    for c in reversed(curve.coef[:-1]):
        d = d * x + f(c)
    return float(d)


def main():
    # register packing
    assert abs(regs_to_float(*float_to_regs(-1234.5678)) + 1234.5678) < 1e-3
    c = CurveParams(INPUT_INVERSE, 1.5, 0.75, [1.0, -2.0, 3.5])
    regs = [c.count] + c.to_registers()
    back = parse_curve(regs)
    assert back.input == c.input and back.coef == c.coef and back.offset == 1.5, back
    assert len(c.to_registers()) == 1 + 2 + 2 + 22

    s = cal.Settings(stroke_mm=290, start_mm=200, end_mm=1500, step_mm=1.0, overlap_mm=30,
                     settle_s=0.15, readings_per_step=6, dwell_every=20, dwell_s=2.5)
    rounds = cal.plan_rounds(s)
    print(f"rounds: {[(r.lo_mm, r.hi_mm) for r in rounds]}, estimate {cal.estimate_s(s) / 60:.1f} min")

    sim, events, placed = run_sim(s)
    kinds = [k for k, _ in events]
    assert "done" in kinds, [e for e in events if e[0] in ("error", "warning")]
    data = [d for k, d in events if k == "done"][0]["data"]
    assert sim.mode == 0, "the LinMot must be stopped at the end"
    warnings = [d["text"] for k, d in events if k == "warning"]
    assert not warnings, warnings
    print(f"points {len(data.points)}, dwells {len(data.dwells)}, virtual time {sim.clock() / 60:.1f} min")

    # rounds start on ruler lines; placements are trusted, the overlap check sees the placement errors
    assert all(r.zero_distance(s.away) % s.line_mm == 0 for r in rounds), rounds
    assert data.shifts_mm == [0.0] * len(rounds)
    for k in range(1, len(rounds)):
        m, err = data.mismatch_mm[k], placed[k] - placed[k - 1]
        print(f"round {k}: placement error vs previous {err:+.2f} mm, overlap check {m:+.2f} mm")
        assert abs(m - err) < 2.0, (k, m, err)     # the far rounds are flat and noisy
    # roughly placed rounds (older sweeps): shifting each onto the previous one recovers the placement errors
    rough = cal.CalibrationData(data.settings, [dict(p) for p in data.points], [dict(w) for w in data.dwells])
    for k, (shift, err) in enumerate(zip(cal.align_rounds(rough), placed)):
        assert abs(shift - err) < 2.0, (k, shift, err)

    # fit and check against the true sensor model between 25 and 140 cm
    for degree, kind in [(4, INPUT_INVERSE), (6, INPUT_INVERSE), (10, INPUT_INVERSE), (6, INPUT_VOLTAGE)]:
        fit = cal.fit_curve(data, degree, kind, d_min=250, d_max=1450)
        d_true = np.linspace(260, 1400, 50)
        errs = [firmware_convert(fit.curve, sensor_voltage(d)) - d for d in d_true]
        print(f"degree {degree} {'1/V' if kind else 'V  '}: fit rms {fit.rms_mm:6.2f} mm, max {fit.max_mm:6.1f} mm; "
              f"float32 vs model max {np.max(np.abs(errs)):6.1f} mm")
    fit = cal.fit_curve(data, 6, INPUT_INVERSE, d_min=250, d_max=1450)
    assert fit.rms_mm < 30, fit.rms_mm

    rows = cal.noise_table(data, fit.curve)
    std = np.array([r["std_mv"] for r in rows])
    print(f"noise: {len(rows)} dwells, std {std.min():.1f}-{std.max():.1f} mV (simulated 4.0 mV); "
          f"{rows[0]['std_mm']:.1f} mm at {rows[0]['distance_mm']:.0f} mm, {rows[-1]['std_mm']:.1f} mm at {rows[-1]['distance_mm']:.0f} mm")
    assert 3.0 < np.median(std) < 5.0

    # the controller takes the curve while stopped, refuses it while calibrating
    stored = sim.write_curve(fit.curve)
    assert stored is not None and stored.count == fit.curve.count

    # file round trip
    path = os.path.join(tempfile.gettempdir(), "ele340-cal-test.json")
    cal.save(path, data, fit)
    data2, curve2 = cal.load(path)
    assert len(data2.points) == len(data.points) and curve2.coef == fit.curve.coef
    os.remove(path)

    # sensor moving towards the target: rounds run from far to near
    s2 = cal.Settings(stroke_mm=720, start_mm=200, end_mm=1500, away=False)
    sim2, events2, placed2 = run_sim(s2, direction=-1)
    assert "done" in [k for k, _ in events2], [e for e in events2 if e[0] in ("error", "warning")]
    data2 = [d for k, d in events2 if k == "done"][0]["data"]
    r2 = cal.plan_rounds(s2)
    assert all(r.hi_mm % s2.line_mm == 0 for r in r2), r2
    for k in range(1, len(r2)):
        assert abs(data2.mismatch_mm[k] - (placed2[k] - placed2[k - 1])) < 1.0, (k, data2.mismatch_mm, placed2)
    print(f"towards: rounds {[(r.lo_mm, r.hi_mm) for r in r2]}, overlap check {np.round(data2.mismatch_mm, 2)}")
    warned = [d["text"] for k, d in events2 if k == "warning"]
    big = [k for k in range(1, len(r2)) if abs(placed2[k] - placed2[k - 1]) > cal.OVERLAP_WARN_MM + 1]
    assert len(warned) >= len(big), (warned, big)

    # the PC link watchdog: no request for over 1 s stops calibration mode
    sim3 = SimServo()
    sim3.set_stroke(290)
    sim3.set_command(3)
    sim3.sleep(1.5)
    assert sim3.read_status().state == 0
    print("all checks passed")


if __name__ == "__main__":
    main()
