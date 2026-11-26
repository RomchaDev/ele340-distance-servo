# Sensor output steps, 2026-11-26

Fixed target, the slider swept in open loop at 5 mm/s over 0-200 mm and back, recorded every 10 ms (`sweep.py`;
columns t_ms, distance_mm, voltage_v, linmot_mm, speed_cmd_mm_s). Four target placements: A 561 mm, B 719 mm,
C 938 mm, D 1130 mm (reading with the slider at 0), together 350-1130 mm.

`levels.py` finds the output's voltage levels (peaks of the voltage histogram), each level's centre in slider travel
and in reported distance, and the spacing of neighbouring levels. `steps.png`: the step against the distance.

Result (45 level pairs; the first and last level of each sweep, cut by its ends, left out):

- The output moves in **constant voltage steps of 19.8 ± 2.4 mV** over the whole range (370-1080 mm).
- In real distance (slider travel) the step is **7.15·(d/450)^1.97 mm**: quadratic, as a constant voltage step on a
  curve whose slope falls with 1/d² gives.
- In reported distance (what the controller sees) it is **7.13·(d/450)^1.86 mm** (rms 1.2 mm), since the calibration
  curve's slope error changes with the distance. The firmware's `sensor_step_mm` = 6·(d/450)² (rms 1.8 mm) is
  10-15 % low at 450-700 mm (e.g. 7.4 instead of 8.6 mm at 500 mm) and right from about 900 mm.
