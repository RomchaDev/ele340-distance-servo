# Calibration and time-delay plan (resume point)

Trigger: "let's come back to the calibration and time delay plan". Read this file first, then
`results-2026-12-14.md` (what was found) and continue at the first step not marked done.

## Why

Two problems found on 2026-12-14:
1. **Curve not accurate beyond ~650 mm.** The near-first sweep chained every round to the previous one; the chain
   drifted (-30 to -35 mm at 900-1050 mm against the ruler). Fix in `pc-app/calibration.py`: every round now
   starts on a drawn ruler line (30, 50, ... 150 cm) and takes its distance from that placement; the overlap
   between rounds is only a check (warning above 10 mm). The curve on the node now is a stopgap
   (`calibration-20261214-184447-anchored.json`, rounds shifted by hand onto ruler readings, 6 mm rms at the
   anchors, 650-855 mm rests on an inconsistent round).
2. **Dead time depends on distance?** A whole-run fit of the step runs (commanded position shifted by tau,
   matched to the reading) gave ~32 ms at 250-400 mm and ~65 ms beyond 450 mm; the firmware uses 70 ms
   everywhere. The estimate depends on the curve, so it must be redone after the new curve. Now built into the
   Step response screen ("tau after the pulses", `step_fit.delay_fit`, 2 ms grid, 0-200 ms).

## Steps

| # | Step | Who | State |
|---|---|---|---|
| 1 | Two-round check: rounds on the 70 and 90 cm lines (Calibrate, nearest 495, farthest 900). Does the -20...+20 mm drift of the old 650-855 mm round repeat (systematic) or not (disturbance)? | Arthur + Claude | **done 15.12** (`calibration-20261215-141406.json`): rounds agree within 2 mm at 700 mm; against the 14.12 ruler readings +10 mm at 750, -4 at 900 (a near-constant offset, likely the 90 cm placement ~7 mm short). The old round's -13...+17 mm swing does not repeat: it was a disturbance. Not written to the node. **Void:** a board LED blinking in the sensor's view put noise into this run (as in earlier sweeps); the full sweep's rounds 3-4 repeat these two rounds |
| 2 | Full sweep, rounds on the 30, 50, 70, 90, 110, 130, 150 cm lines (nearest 100, farthest 1500, ~15 min). Keep it if no overlap warning; write to node; screenshot to `docs/images/final-tests/` | Arthur + Claude | **run 15.12** (`calibration-20261215-143649.json`, screenshot `ft1-calibrate-20261215.png`; fit 183-1150 mm, 5.6 mm rms). Rounds agree at the 30/50/70 cm boundaries within 0.3/1.5/0.5 mm. At the 90 and 110 cm boundaries the round placed on the line (platform home) and the next round (platform 205 mm out) differ by +27 and -52 mm at the same distance: beyond ~85 cm the reading depends on the platform position. Stop rule: Roman asked. **Cause found:** the target was too small for the beam far away. A larger white target on the 90 and 110 cm lines (`calibration-20261215-145242.json`) meets within 2.9 mm at 900 mm (small target: 27.7 mm) and reads 0.010-0.029 V higher at 700-1100 mm. Full sweep redone with the large target; this run is not used. **Final: `calibration-20261215-151202.json`** (large target): round boundaries at 30/50/70/90/110/130 cm within +1.4/+2.9/-0.6/-2.0/+13.5/-0.2 mm; degree 8 over 184-1150 mm, 5.1 mm rms, band bias within 2.5 mm; **written to the node**; screenshot `ft1-calibrate-20261215.png`. All later tests use the large target |
| 3 | Delay estimate in the step software | Claude | **done** (test passes) |
| 4 | Step series, 3 runs each, target on the 40, 50, 70, 90, 100 cm lines (`lab/step_series.py`) (travel 150 mm, 100 mm/s) -> delay and K against distance | Arthur + Claude | **done 15.12** (`logs/steps-2026-12-15.jsonl`, large target, 3 runs per line, delay = tau after the pulses): 40 cm K 1.008 +- 0.006, 65 +- 3 ms; 50 cm 0.977 +- 0.005, 51 +- 5 ms; 70 cm 0.956 +- 0.021, 37 +- 8 ms; 90 cm 0.980 +- 0.018, 111 +- 10 ms; 100 cm 1.067 +- 0.046, 98 +- 12 ms. K within 0.96-1.07: the curve holds. Delay: no steady trend near (65, 51, 37 ms), about 100-110 ms at 90-100 cm; mean of the five 72 ms vs 70 ms in the firmware. (The first 90 cm try got an empty recording from the node, IndexError; the repeat was fine.) |
| 5 | Proposed: no delay table for now (firmware keeps 70 ms); FT3 at the 90 cm line decides. Only if the delay really varies: distance table for the delay in the Kalman/Smith predictor (like the noise table in `kalman2_filter.c`), build, flash control node, **re-home the drive** | Claude | pending |
| 5b | **CHECKPOINT before the main tests.** Calibration and the delay question settled: Claude writes Arthur a short summary (curve: overlap mismatches and error at the scale lines; FT2: K and delay per distance; whether a delay table was added) and Arthur sends it to Roman, "all good" or what is off. Wait for Roman's answer before FT3 | Arthur + Claude | pending |
| 5c | **Flagship FT3 done 15.12** (`logs/series-2026-12-15.jsonl`, PLANT_K 1.00 flashed, re-homed): Kp 6, 7 and sigma_a 150 / 600 meet all 10 targets at all three lines; Kp 8, 9, 10 miss only P5 at 90 cm (4.2-5.6 mm, inside the sensor-step deadband of ~10 mm there). Choice: Kp 8, sigma_a 150 (smallest P4, 4.7/19.0 mm; P2 at most 0.4 mm). Overshoot is lowest at 90 cm: no sign of the delay mismatch, no delay table. Summary sent to Roman | Arthur + Claude | waiting for Roman |
| 5d | **FT3 others done 15.12**: without Smith Kp 3 / sigma_a 300 (preset) and Kp 3 / sigma_a 600 meet 29 of 30 (P2 at 40 cm, 9.6 / 11.9 mm; no setting meets P2 at 40 cm); chosen: preset (smaller P4 at 100 mm/s). Without Kalman: best Kp 4, Tf 20 ms (preset) 22 of 30 (P4 at every line, P1 at 60 / 90 cm); no setting meets P4. Two Measures were refused (samples overwritten, while a simulator check ran on the laptop) and repeated by the runner. `lab/chosen.json` written; preset 1 set to Kp 8, sigma_a 150 | Claude | done |
| 6 | **FT3** controller tuning (`lab/controller_series.py tune`), then **FT4** final comparison (`verify chosen.json`) -- see "Controller series" below | Arthur + Claude | pending (runner tested on the simulator) |
| 7 | **FT5** last case (hold the control node's reset 5 s: sensor node LD6 off, back after release); **FT6** reading against the scale (`lab/ft2.py`); **FT7** holding against the scale; **FT8** ten-minute run with a hand | Arthur + Claude | pending |

## Stop rule

If anything looks wrong -- a calibration with an overlap warning or a curve visibly off at the scale lines, a
step series whose K is far from 1, a controller that oscillates or stops, a refused Measure that a retry does
not fix, or anything else that does not behave as expected -- **stop and ask Arthur to call Roman** (he is
available) before going on. Do not work around it. Besides that, Arthur reports to Roman at two fixed
checkpoints: after calibration and the delay question (step 5b), and after the flagship's tuning (FT3).

## Controller series (FT3 and FT4)

Target lines 40, 60 and 90 cm (Measure holds 50 mm short of the target, then steps 50 mm closer and back:
holds 350, 550, 850 mm). Order is controller by controller, each at all three lines before the next one, so a
controller that fails far away shows up early: flagship -> without Smith -> without Kalman, 9 placements.

| Controller | Kp tried | Second parameter tried | Start value (report, FT3 intro) |
|---|---|---|---|
| 1 flagship (Kalman + Smith) | 6, 7, 8, 9, 10 | sigma_a 150, 600 | fast-stop bound 1/(K theta) ~ 9 |
| 3 without Smith (Kalman) | 2, 2.5, 3, 4, 7 | sigma_a 150, 600 | SIMC 1/(2 K tau) = 6.95, overshoots, so downwards |
| 2 without Kalman (low-pass) | 3.5, 4, 4.5, 5, 5.5 | Tf 10, 40 ms | SIMC 1/(2 K (tau + Tf)) = 5.35 |

Commands (rig app running, drive homed, zero taken):

    cd docs/tests/system/lab
    $env:PYTHONIOENCODING="utf-8"; python controller_series.py tune --only 1     # flagship, 3 lines
    # CHECKPOINT: Claude reviews the flagship at all three lines. If one setting meets every target at all
    # three, go on. If it lags, overshoots or jitters at some line, stop: find the cause first (delay table,
    # step 5) and tell Roman, before any time goes into the other controllers.
    # Either way, Claude writes Arthur a short summary (setting per line, targets met or missed) and asks him to
    # send it to Roman: "all good" or what is off. Wait for Roman's answer before the next command.
    python controller_series.py tune --only 3,2   # without Smith, then without Kalman
    # Claude picks the best setting per controller from the log, writes chosen.json, e.g.
    #   {"1": {"Kp": 8}, "3": {"Kp": 3, "sigma_a": 150}, "2": {"Kp": 4.5, "Tf": 0.02}}
    python controller_series.py verify chosen.json      # 3 runs per controller per line, 3 placements

Every run goes to `docs/tests/system/logs/series-<date>.jsonl` (controller, line, settings, P1-P6). P4 and P6
in the report are recomputed from the plant model with K and tau of FT2 at each line before they go into
Tables tab:sys-ft3 / tab:sys-ft4. Choice rule: most targets met over the three lines, then the smallest P4.

Arthur's signals from the laptop: **2 beeps** = move the target to the line printed on screen (and said in
chat), **1 beep** = placement seen, Measure running, keep out of the beam; **5 beeps** = phase done;
**3 long beeps** = fault, nothing moves, tell Claude. If a Measure is refused, the runner retries up to three
times by itself. A Measure that fails with "samples were overwritten before they were read" means the PC
stalled for several seconds (seen only with the CPU-bound simulator running beside it): close other heavy
programs, run only the rig app.

## Report

Sections in Overleaf (11-system-tests.tex, Final Tests): FT1 recalibration, FT2 plant at five distances, FT3
tuning (one longtable, three sections), FT4 final comparison, FT5 errors (filled, last case open), FT6 reading
against the scale, FT7 holding, FT8 long run. Every open cell is `\todo{}`; fill from the logs, then set the
verdicts and the series table `tab:sys-series` in 11a-hardware-tests.tex.

## How to resume on the laptop

- Rig app: `cd pc-app; python pid_app.py` (tool API on port 8773, connects to COM7 by itself). Only one instance:
  check for stale `python` processes first.
- Helpers in `docs/tests/system/lab/`: `api.py` (`api("cal_state")`, `api("status")`, ...), `watch_cal.py`
  (prints the calibration's instructions until done), `ft2.py` (FT2 recorder).
- Before anything moves: drive homed in LinMot Talk, then take the zero (sensor node USER button 3 s, or
  Rig... -> Take zero here). After any control node flash: re-home first.
- Placements: target front face **exactly** on the line, square to the beam, centred; keep out of the beam.

## Arthur's part for steps 1 and 2

1. Calibrate screen shows "Place the target exactly on the 70 cm line": put it there, press Continue.
2. Keep out of the beam; when asked, move it exactly onto the next line (90 cm), press Continue.
3. Say "done" in chat; Claude checks the result before anything is written to the node.
4. Step 2 is the same with seven lines, starting at 30 cm.
