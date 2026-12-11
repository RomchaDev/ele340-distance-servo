# Control tuning procedure (repeatable)

How to get from the rig to PID gains: measure the plant with the step app, compute the design with
`pc-app/control_model.py`, then test and fine-tune in closed loop. Theory and the long-form plan:
[control-design-plan.md](control-design-plan.md). Last run: 2026-11-19 (results at the end).

## 1. Plant measurement (step app)

Rig: 24 V on (0.3 A limit), LinMot drive on, control node on COM7 (FT232R), sensor node connected.
Firmware with open-loop mode 4 and the recorder (registers 52–187, `docs/communication.md`). The zero is
set when the app writes the stroke after homing (step 0 tick).

1. Press **Home** on the rig. The slider stops at the drive's 0 mm; the firmware takes it as its zero.
2. Fix the target so the distance at the homed position is **400–500 mm** (flat, matte, square to the beam,
   clamped). Keep it still during the series. SW1 within reach.
3. `cd pc-app; python step_app.py` → choose the COM port → Connect. Step 0 shows the live distance (green =
   inside 400–500 mm); tick "Drive homed and target placed".
4. New run → speed → Run. Do **5 runs at 100 mm/s and 5 at 150 mm/s** (travel limit 200 mm, stroke 210).
   50 mm/s is not used: the sensor's resting value drifts by ~2 mm, which at 50 mm/s moves τ by ~40 ms.
   Each run: 1 s standstill, speed step, stops when the speed has settled (+1 s), uploads the control
   node's recording (10 ms samples, 1 ms timestamps), returns to 0.
5. Each run: **Fit** (model y = y0 − K·u·(t − τ) after τ; starting point Auto). Check: RMS ≈ 2 mm, residuals
   without a pattern, τ_p ≈ u/4000 s (the firmware's 2000 mm/s² ramp).
6. The runs are saved as `pc-app/data/step/<date>/run-<n>-v<u>.json`; Export table (CSV) for the record.

The same through the tool API (port 8771, `python api_call.py --port 8771`): `connect`, `target_check`
(`homed: true` only after a person has homed and placed the target), `new_run {speed}`, `start_run`,
`run_state`, `fit {id}`, `runs`, `overlay`, `screenshot`.

## 2. Design (control_model.py)

```
cd pc-app
python control_model.py --selftest
python control_model.py --runs data/step/<date>          # runs at >= 100 mm/s
```

It reads K and τ − τ_p ("after the pulses") of every run, and writes to `data/model/<date>/`:
`control-model.md` (tables below), `variants.json` (gains for the closed-loop tests), `bode.png`,
`simulation.png`.

**What it computes, and why:**
- Plant `P(s) = K e^(−τs)/s`, K = mean of the runs.
- **Design dead time τ_d = mean + 1 std + Ts/2** of the delay after the pulses:
  - the firmware's acceleration ramp (τ_p) is left out: in closed loop it only limits large speed jumps;
  - + 1 std: the delay really varies (the sensor updates every 38 ms out of sync with the step, σ ≈ 11 ms
    from that alone), so the mean alone would be exceeded half the time;
  - + Ts/2: the controller holds its output for 10 ms (zero-order hold); not in the open-loop test.
  - Check: τ_d is about the smallest value that keeps PM ≥ 45° at the largest delay measured after the
    pulses and PM ≥ 30° at the largest raw τ (with the ramp).
- **SIMC (Skogestad) gains**, lecture 11-04: Kp = 1/(K(Tc + τ_d)), Ti = k1(Tc + τ_d), Td = 0.
- **Variants** A–G (docs/control-design-plan.md 6.2) and **P** (pole placement, for comparison):
  A standard (Tc = τ, k1 = 4), B k1 = 1.44, C Tc = 2τ, D Tc = 0.8τ, E P only, F PID (A + Td = τ/2, series →
  parallel), P PID with the three closed-loop poles (Padé model) at one point, the fastest that keeps
  PM ≥ 40°.
- **Margins** of L(jω) = C(jω)P(jω) with the full controller (D term with its filter included): crossover
  ω_c, phase margin PM, gain margin GM, delay margin DM = PM/ω_c; at τ_d and at the two worst cases.
  Any change of the controller (adding D, changing Tf, other gains) → run the script again; the margins
  change.
- **Simulation** of the firmware's algorithm (10 ms PID, ±200 mm/s, 2000 mm/s², conditional integration,
  D on the filtered measurement) with the mean dead time and the measured sensor noise model: 10 mm and 50 mm setpoint
  steps, a target moving at 100 mm/s for 1 s, and the standstill noise of the speed command (2 mm sensor
  noise).

**Choosing what to test first:** PM ≥ 45° at τ_d and ≥ 30° at the worst case; then the moving-target error
and the standstill speed noise (the servo's job), then the setpoint steps.

## 3. Closed-loop tests (pid_app)

Firmware: the PID of `controllers/pid_controller.c` (defaults = variant A). The stroke write sets the zero (home
first); each test ends by driving back to 0 in open-loop mode.

1. Home the drive; fix the target so the distance at the homed position is **about 550 mm**. Tests run at
   450–500 mm, where the step test measured the plant and the sensor is quiet; at 650–750 mm the sensor's
   readings scatter about twice as much (glitches of ±15 mm at 0.54 V).
2. `python pid_app.py` → COM port → Connect → tick "Drive homed and target placed" (writes the stroke).
3. Choose a preset (from `data/model/<date>/variants.json`) or type Kp, Ti, Td; the margins update live.
4. Per variant: setpoint step 500 → 450 mm, moving target 500 → 400 → 500 mm at 100 mm/s (a moving setpoint
   with a fixed target gives the same error as a moving target), standstill at 500 mm (free run, target
   kept still).
5. The step and moving-target metrics use the **real distance** c − K·p(t) from the LinMot's pulse count
   (target fixed): free of sensor error, it is the servo's actual motion. Settling band ±max(5 % of the step,
   3 × the noise of the last 2 s). The simulated response (same gains, noise-free) is shown and measured
   with the same band.

Fine-tuning rules (one change at a time; check the margins in the app first):
- ringing / too much overshoot → larger Tc (1.2τ, 1.5τ);
- too slow → smaller Tc, not below 0.8τ;
- moving-target error recovers too slowly → smaller k1 (towards 1.44), keep PM ≥ 35°;
- speed command too noisy at standstill → larger Tc (smaller Kp).

## 4. Results 2026-11-19

**Plant** (step test, 10 runs at 100/150 mm/s, `pc-app/data/step/2026-11-19/`): K = 1.017 ± 0.011; delay
after the pulses 48.0 ± 13.6 ms (max 67.5 ms); τ_p = 24.6 / 37.0 ms at 100 / 150 mm/s (= u/4000 s).
Design dead time τ_d = 48.0 + 13.6 + 5 = **66.6 ms**.

**Sensor noise** (from the closed-loop runs, `servo_sim` / `control_model` model): each Sharp reading has its
own error, std 2.8 mm while the LinMot moves (1.0 mm at rest), held until the next reading (28.7–47.9 ms),
so it shows as bursts of 3–5 frames. A median over 3 frames does not remove it (rig data: 3.17 → 3.02 mm);
a low-pass on the measurement trades margin for noise exactly like a lower gain (A + 20 ms: speed noise
24.6 → 19.0 mm/s, PM 47° → 38°; re-tuned to 47°: the moving-target error grows from 6.3 to 9.9 mm). So no
measurement filter: the sensor sets the noise floor.

**Design** (control_model.py; PM at τ_d, and at the largest delay after the pulses / the largest raw τ):

| Var | Kp [1/s] | Ti [s] | Td [ms] | ω_c [rad/s] | PM | GM | DM | PM at 72 / 103 ms |
|---|---|---|---|---|---|---|---|---|
| **A** SIMC, Tc = τ, k1 = 4 | **7.38** | **0.533** | 0 | 7.7 | 46.9° | 2.96 | 106 ms | 44° / 31° |
| B k1 = 1.44 | 7.38 | 0.192 | 0 | 8.7 | 25.8° | 2.54 | 52 ms | 23° / 8° |
| C Tc = 2τ | 4.92 | 0.799 | 0 | 5.1 | 56.7° | 4.54 | 192 ms | 55° / 46° |
| D Tc = 0.8τ | 8.20 | 0.480 | 0 | 8.6 | 43.6° | 2.65 | 89 ms | 41° / 26° |
| E P only | 7.38 | – | 0 | 7.5 | 61.4° | 3.14 | 143 ms | 59° / 46° |
| F PID, Td = τ/2 (series) | 7.84 | 0.566 | 31.4 | 8.8 | 58.0° | 2.31 | 115 ms | 55° / 40° |
| P pole placement | 13.97 | 0.250 | 25.4 | 14.2 | 40.2° | 1.89 | 49 ms | 35° / 11° |

**Rig** (`pc-app/data/pid/2026-11-19/`, measured / simulated noise-free; screenshots `docs/images/pid-app/rig-*`):

| Var | Step 500→450: rise, overshoot, settling (band) | Moving target 100 mm/s: max / mean error | Standstill: sensor std, speed std |
|---|---|---|---|
| A | 0.21 / 0.22 s, 13 / 7 %, 0.22 s (±10 mm) | 11.1 / 8.6 mm, **3.5** / 3.3 mm | 3.5 mm, 26 mm/s |
| C | 0.23 / 0.26 s, 11 / 9 %, 0.26 s (±7 mm) | 14.9 / 14.9 mm, 8.7 / 8.5 mm | 3.0 mm, **15 mm/s** |
| E | 0.20 / 0.22 s, 9 / 1 %, 0.28 s (±5 mm) | 11.9 / 9.0 mm, 7.4 / 7.8 mm | 3.0 mm, 23 mm/s |

The model agrees with the rig (rise within 30 ms; C's moving-target errors equal); the extra overshoot is the
sensor noise (simulated with noise: A 11 ± 2.6 %). A setpoint weight (b = 0.5, tested as variant G) brought
nothing against the noise and was removed.

**Choice: A (Kp 7.38 s⁻¹, Ti 0.533 s, Td 0)**, the firmware default: it follows a moving target with half the
error of C or E (the integral removes the lag), at the cost of ~26 mm/s speed jitter from the sensor noise.

## 5. Changes 2026-11-20: faster drive, predictor, deadbands

- **Speed:** 5 µm per pulse (firmware and LinMot Talk), limits 500 mm/s and 5000 mm/s² (were 200 mm/s, 2000 mm/s²).
  Checked with a ruler (100.0 mm commanded = about 100 mm moved) and the LinMot Talk oscilloscope: the drive lags its
  demand by 0.38 mm at 150 mm/s (2.5 ms), so the coarser pulses add no delay. A new step test (target at 530-573 mm)
  gave larger and inconsistent delays (63-100 ms): the calibration slope at 450-570 mm is 4-8 % off (K 1.04-1.08) and
  the sensor is noisier there, which biases the line fit; the plant's dead time is taken as unchanged (48 ms).
- **Effect on A:** without the 200 mm/s saturation, a 50 mm step overshoots 20 mm (P2 fails).
- **Predictor** (controller 1, see firmware README): the target estimate takes the own motion out of the reading, so
  the controller sees the dead time only in the target's motion. Simulated with the rig's plant: step overshoot 15 → 3 mm.
- **Deadbands:** with the predictor, errors within ±3 mm and target speeds below 15 mm/s are ignored. A softer
  controller or more filtering only trades jitter for slowness; the deadband removes the motion at a still target.
- **Rig, 2026-11-20** (target at about 570 mm; `pc-app/data/pid/2026-11-20/`):

| | A (PID) | Predictor, P Kp 12, deadbands (default) |
|---|---|---|
| Step 500 → 450 mm: rise / overshoot / settling | 0.14 s / 20.2 mm / 0.49 s | 0.16 s / 0.8 mm / 0.21 s |
| Standstill: slider std / range, speed std, time still | 2.43 / 11.6 mm, 26 mm/s, 4 % | 0.86 / 3.5 mm, 5.5 mm/s, 68 % |

- **P4 (moving target) and the predictor:** the moving-setpoint test is equivalent to a moving target only when the
  controller sees nothing but e = y − r; the predictor also follows the estimated target speed, which a fixed target
  does not have. So the ramp test (13 mm mean) does not measure it; the simulation with a moving target gives a mean
  of about 8.5 mm (5.1 mm without the deadbands). Hand tests in Operate show the qualitative behaviour.

## 6. Smoother following of slow targets (2026-11-20, evening; simulated, rig test pending)

An Operate session (124 s, target moved by hand) showed stop-and-go on slow targets: 0.8 starts per second, bursts of
about 80 ms, the slider at 4× the target's speed. Cause: a target at 15-20 mm/s is cut off by the 15 mm/s speed
deadband, so the 3 mm error deadband lets the lag build up and Kp 12 catches it up in a burst. A deadband scaled by
the estimated target speed did not help in simulation (3.7 → 3.5 starts/s; the speed estimate is too noisy to switch
on). Changes (simulated with the rig's plant and sensor noise; `control_model.py`, `EST`):

| | Kp 12, deadbands 3 mm / 15 mm/s | Kp 6, 3 mm / 8 mm/s, speed filter 300 ms, setpoint profile |
|---|---|---|
| Slow target 20 mm/s: starts/s, command roughness | 3.9, 7.2 mm/s per frame | 1.5, 3.9 |
| Sine target, peak 50 mm/s: mean error | 4.2 mm | 6.0 mm |
| Standstill: speed jitter, slider wander | 4.7 mm/s, 0.58 mm | 2.3 mm/s, 0.31 mm |
| 50 mm setpoint step: rise, overshoot | 258 ms, 0.5 mm | 127 ms, 3.2 mm |

The setpoint profile (400 mm/s, 3000 mm/s², fed forward) makes setpoint steps fast without a high Kp; with the lower
Kp the feed-forward of the target's speed carries the following and P only corrects the rest.

## 7. Kalman predictor (2026-11-24)

The predictor's smoothing filters (60 ms on the target, 300 ms on its speed) are replaced by Artem's two-state Kalman
filter (distance, target speed; `controllers/kalman2_filter.c`). Its input is the own travel × K, delayed by the dead
time; the controller gets d + v·τ minus the own travel the sensor has not seen yet, and the target speed as
feed-forward. Kp 6 and the setpoint profile stay. Rig sessions with the target moved by hand and fixed-target steps
then showed four problems; each was traced in the recorded data (replaying the firmware's computation on it) and the
simulator (`control_model.py`, sensor stepping added).

1. **Skipped distance frames (firmware bug).** 10.6 % of the controller's sample intervals were 20 ms: the Modbus
   slave looked up every register by a linear search over the whole map, so the recorder readout (120 registers) stalled
   the 1 ms loop for milliseconds (~10 missed deadlines per second). The controller held its last speed for 20 ms and
   the setpoint profile ran ahead: a 50 mm step moved the slider 5 mm too far. Fix: direct lookup by address; the
   intervals are now exactly 10 ms.
2. **The dead time is 70 ms, not 60.** With regular frames, 7 samples keep the filter's speed estimate closest to zero
   during fixed-target steps (phantom speed 11-17 instead of 17-27 mm/s): 48 ms after the pulses plus the mean age of
   the sensor's held reading (~19 ms).
3. **Overshoot when the hand stops.** The node learns of the stop ~0.1 s late (dead time plus detection), and the
   slider keeps following the old speed. The speed fed forward and projected is capped at 30 mm/s (3 mm in 0.1 s,
   the noise); a faster target is caught up by P. In simulation at 500 mm: overshoot 19.7 → 1.4 mm mean, 31 → 5.5 mm max;
   a 100 mm/s target lags 19 instead of 8 mm (P4 must be redefined: following fast targets and stopping without
   overshoot exclude each other). The filter's σA is also raised ×15 while the innovations stay on one side, so the
   speed estimate follows a start or stop within 0.2-0.3 s instead of 0.3-0.6 s (replay of the hand session).
4. **The sensor's output steps.** With a fixed target it holds a level until the distance has changed by ~7 mm at
   450 mm, ~15 mm at 700 mm, ~20 mm at 850 mm, then jumps (a constant voltage step on a curve whose slope falls with
   d²). After a stop, a stale level makes the slider creep, and the filter reads "I move, the distance does not
   change" as target motion. The deadbands grow with the distance: max(3 mm, half a step) and max(8 mm/s, one step per
   second). P has half the gain for the first 10 mm beyond the deadband (only while the target stands still, since
   2026-11-26: a moving target gets the full gain, so P adds no lag; P4 5.6 / 21.1 mm instead of 8.8 / 25.8 mm in
   simulation) and double beyond 20 mm, and a correction
   below 60 mm/s changes speed at most 1000 mm/s², so a step or a small move gives a gentle correction and a large
   one starts at once.

| Rig | Before (Kalman port, K 1.08, 60 ms) | Now |
|---|---|---|
| Step 500 → 450 mm, fixed target: overshoot (reading) | 5.9 / 4.3 mm | 1.5 / 0.0 / 1.3 / 3.0 mm |
| ... slider travel past its final position | — | 2.6 / 0.2 / 2.0 / 3.6 mm |
| ... settling | 0.72 / 0.59 s | 0.21-0.37 s |
| Standstill at 500 mm (10 s): speed std, error std | 0.55 mm/s, 1.8 mm | 1.6 mm/s, 1.7 mm |
| Hand session at 700 mm: starts at standstill, peak of short corrections | 2.6 /s, 17 mm/s (deadbands 3 mm / 8 mm/s) | 0.8 /s, 11 mm/s |

Overshoot at a hand stop is now at most ~6 mm at 700 mm, inside the ±7 mm deadband there. At 700 mm and beyond the
sensor's steps limit the accuracy to about ± half a step; at 450-550 mm the system holds ±3-4 mm. The rejected
alternatives (simulated): a smaller measurement noise (R × 2: shook the speed estimate on the rig), ignoring
innovations smaller than a step (slower, more error), cutting the feed-forward only when the target decelerates (the
deceleration is seen too late) and a global speed limit (it would also slow setpoint steps, which need none).

## 8. Comparison chain (planned 2026-11-26)

What each part of the controller is worth, measured by adding one part at a time to a textbook baseline. The
difference between neighbouring stages is that part's contribution; the order decides how the credit is split, so the
report states it. Every stage is tuned to its best (procedure below), so a stage is never judged with gains made for
the previous one.

| Stage | Controller | Added | Kp starts from (SIMC, τc = θ_eff) |
|---|---|---|---|
| 0 | P(I) on the reading through a first-order low-pass Tf (controller 0) | The textbook baseline; SIMC PI as a side variant, to show why I is left out | θ + Tf (117 ms at Tf 50 ms) → 3.97 1/s |
| 1 | + shaping | Error deadband max(3 mm, half a sensor step); half gain for small errors, double beyond 20 mm (no speed estimate yet: half gain at every small error); slew limit on corrections below 60 mm/s | as 0 |
| 2 | Kalman filter instead of the low-pass | The distance estimate only (own travel as input, no projection, no feed-forward); still as old as the reading | θ (67 ms) → about 6.9 1/s |
| 3 | + Smith | Adds back the own travel the sensor has not shown yet: K × the counted travel over the last θ. Counting, not a guess; it relies on K and θ. On the low-pass the added travel passes the same filter Tf | the remaining delay; Kp then limited by noise |
| 4 | + target prediction (Kalman only: needs the speed estimate) | Projection v·τ, speed feed-forward capped at 30 mm/s, speed deadband max(8 mm/s, one sensor step per second), half gain only while the target stands still | as 3 |
| 5 | + setpoint profile | A setpoint change follows a planned path (3000 mm/s², up to 400 mm/s) with its speed fed forward; changes only P1-P3. Stage 5 is the current controller | as 3 |
| 6 | + optimised gain curve | P as a curve u(e), slider speed against error past the deadband, instead of the hand-set 0.5× / 1× / 2× steps: a monotone curve through 4-5 points (e.g. 0, 5, 10, 20, 40 mm), saturating at the maximum speed. The curve sets the lag at every target speed (u(e) = (v − v_ff)/K); the points are optimised in simulation for the smallest P4 with P1-P3 and P6 holding and the slopes within the stability limit of the remaining delay; the small-error slope is set on the rig by the jitter (P5) | — |

- **Shaping before the filters:** without deadbands every variant hunts on the sensor's level flicker, and P5 fails
  for all of them; stage 0 stays as the one reference without them.
- **Decision after stage 2:** the Kalman filter is *clearly better* than the low-pass if, both at their best tuning, it
  is at least 20 % better on the P4 lag or on the P5 jitter and no more than 10 % worse on any other target. Then
  stages 3-5 build on the Kalman filter only; otherwise stage 3 runs on both filters, stage 5 on the better one.
- **Expected:** 0 → 1 a calm standstill (P5) with more lag; 1 → 2 a higher Kp at the same noise; 2 → 3 faster
  corrections and steps; 3 → 4 following a moving target (P4) and stops without overshoot (P2); 4 → 5 P1-P3 only.
  In stages 2-4 a setpoint jump meets a higher Kp and may overshoot; stage 5 removes that.
  5 → 6: P4 at 100 mm/s (the medium-error slope is held back by a doubling set for the delay-bound controller);
  P4 at 30 mm/s barely, as the deadband and the speed deadband set it.

**Tuning procedure, at every stage:**

1. **Start from SIMC** with the stage's effective delay θ_eff: Kp = 1/(2·K·θ_eff), Ti = 8·θ_eff (K = 1.08).
2. **Simulation search** (`control_model.simulate` with the sensor's noise and output steps, at 500 mm): a grid over
   Kp and Ti, with Ti = 0 (pure P) among the options, and the stage's own new parameter if it has one (Tf at stage 0,
   σA at stage 2, the speed cap at stage 4). The shaping keeps its designed values.
3. **Choice by a fixed rule:** first the hard targets must hold (P2 ≤ 5 mm after steps and stops, P5 jitter
   ≤ 10 mm/s, P6 ≥ 45° / 30°); among the gains that pass, the smallest P4 lag; if none passes everything, the one with
   the fewest misses, named.
4. **Rig tuning:** Measure (P1-P3, P5) for the simulation's choice and its neighbours (Kp 0.6-1.25 × the choice and
   the stage's own parameter one step either side; automated through the app's API, ~25 s each), choice by the same
   rule on the rig's values, then a hand test of the best (P2 on stops, standstill). The simulator's sensor does not
   flicker between levels, so P2 and P5 can come out worse on the rig; the rig's values decide.
5. **Record** per stage: the SIMC gains, the tuned gains and their distance from SIMC, P1-P6 simulated and measured.

On the rig: at least stages 0, 1 and 5, plus whichever of 2-4 changes the most in simulation (each needs its
controller choice in the firmware). Expected at stage 0: Ti goes to 0 (SIMC PI overshoots ~14 mm on steps and
~18 mm on stops in simulation at every Tf) and Kp lands near the SIMC value unless the rig's jitter forces it lower.

### 8.1 Stage 0: SIMC P(I) on the low-passed reading (2026-11-26)

**Search** (simulation, 500 mm, 4 seeds): Tf 30/50/70/100 ms × Kp 0.6-2.0 × SIMC × Ti 0 or 1-4 × 8θ_eff, 96 sets.
No set meets every target. Every PI fails P2: SIMC PI overshoots 13-14 mm on steps and 17-19 mm on stops at every Tf
(the integral pays back the lag it removes); a longer Ti overshoots less but keeps the lag. Pure P sets miss 2
targets at best. Among those, the rule's tie-break (smallest P4) would take Tf 30 ms, Kp 6.0 (1.25 × SIMC), which
misses P2 by 2.6 mm and P5 by 9 mm/s; the misses are weighed by how far they exceed the limit instead, which takes
SIMC P exactly: Tf 50 ms, Kp 3.97 1/s, Ti 0 (misses P2 on stops by 0.9 mm and P5 at the limit); the rig tuning below moves it to Tf 60 ms.

| SIMC, Tf 50 ms | P1 rise | P2 step | P2 stop (mean / max) | P3 | P4 30 / 100 | P5 sse / jitter | P6 |
|---|---|---|---|---|---|---|---|
| P, simulated | 0.26 s | 2.9 mm | 3.5 / 5.9 mm | 0.32 s | 7.1 / 23.6 mm | – / 10.0 mm/s | 62° / 53° |
| P, rig (Measure, session 14-46-24) | 0.22 s | 6.8 mm | – | 0.23 s | (model) 7.1 / 23.5 mm | 0.1 mm / 8.5 mm/s | 62° / 53° |
| P, rig hand test (14-48-12) | | | 3.7 / 8.8 mm | | | | |
| PI (Ti 0.93 s), simulated | 0.26 s | 13.8 mm | 17.8 / 22.1 mm | 1.23 s | 0.8 / 2.8 mm | – / 8.3 mm/s | 50° / 42° |
| PI, rig (Measure, 14-46-54) | 0.20 s | 15.1 mm | – | 0.90 s | (model) 1.1 / 2.2 mm | 0.0 mm / 9.6 mm/s | 47° / 38° |
| Textbook SIMC PI, no low-pass (Kp 6.95, Ti 0.533 s), simulated | 0.13 s | 13.3 mm | 16.9 / 22.5 mm | 1.38 s | 1.1 / 1.4 mm | – / 29.9 mm/s | 47° / 31° |
| Textbook SIMC PI, rig (Measure, 14-52-47) | 0.11 s | 26.3 mm | – | 0.56 s | (model) 0.9 / 2.2 mm | 0.1 mm / 22.0 mm/s | 47° / 31° |

**Rig tuning** (Measure at 500 mm, target fixed, one run each; P4 and P6 from the model with those gains):

| Tf | Kp (× SIMC) | P1 rise | P2 step | P3 | P4 30 / 100 | P5 jitter | Misses |
|---|---|---|---|---|---|---|---|
| 50 ms | 2.38 (0.6) | 0.55 s | 1.8 mm | 0.54 s | 12.4 / 39.9 mm | 5.0 mm/s | P1, P4 |
| 50 ms | 3.18 (0.8) | 0.35 s | 2.2 mm | 0.35 s | 10.1 / 31.1 mm | 6.2 mm/s | P1, P4 |
| 50 ms | 3.60 (0.91) | 0.32 s | 3.5 mm | 0.45 s | 8.4 / 26.5 mm | 7.9 mm/s | P1, P4 |
| 50 ms | 3.97 (1.0) | 0.25 s | 6.1 mm | 0.25 s | 7.1 / 23.5 mm | 7.8 mm/s | P2 (+21 %) |
| 50 ms | 4.96 (1.25) | 0.17 s | 9.1 mm | 2.36 s | 4.4 / 19.5 mm | 10.5 mm/s | P2, P3, P5 |
| 60 ms | 3.30 (0.9) | 0.29 s | 4.1 mm | 0.28 s | 10.4 / 29.4 mm | 6.4 mm/s | P4 (+30 / +18 %) |
| **60 ms** | **3.66 (1.0)** | **0.25 s** | **3.7 mm** | **0.27 s** | **8.5 / 26.1 mm** | **6.1 mm/s** | **P4 (+6 / +4 %)** |
| 60 ms | 4.00 (1.09) | 0.23 s | 5.7 mm | 2.29 s | 7.7 / 23.1 mm | 8.6 mm/s | P2 (+13 %), P3 |
| 70 ms | 2.03 (0.6) | 0.65 s | 2.0 mm | 2.02 s | 14.6 / 46.7 mm | 3.6 mm/s | P1, P3, P4 |
| 70 ms | 2.71 (0.8) | 0.43 s | 1.6 mm | 0.59 s | 11.4 / 34.1 mm | 4.8 mm/s | P1, P4 |
| 70 ms | 3.39 (1.0) | 0.29 s | 2.9 mm | 0.33 s | 10.0 / 28.2 mm | 6.1 mm/s | P4 |
| 70 ms | 4.24 (1.25) | 0.21 s | 8.7 mm | 0.23 s | 7.4 / 22.2 mm | 9.0 mm/s | P2 (+74 %) |

**Stage 0 result: SIMC P on the reading through a 60 ms low-pass, Kp 3.66 1/s** (= 1/(2·K·(θ + Tf)), Ti 0). At each filter (50, 60, 70 ms) the SIMC Kp was the best of the Kp values tried around it. Every
row with the fewest misses has one; weighed by how far it exceeds the limit, the 60 ms row (P4 by 4-6 %) beats the
50 ms SIMC row (P2 by 21 % on steps, 76 % on stops). Hand test (session 15-27-37): stops from ≤ 250 mm/s without
overshoot, a stop from 533 mm/s 11.7 mm (both SIMC P settings overshoot fast stops by about 2 mm per 100 mm/s: a
bare P cannot see the stop coming); at standstill 5.1 corrections per second (Tf 50: 10.7), delay 270 ms. The figures
`ctrl-stage0-*.png` show this controller as stage 0.

- **The textbook SIMC PI** (θ only, no filter: Kp = 1/(2Kθ) = 6.95 1/s, Ti = 8θ = 0.533 s) overshoots 25-26 mm on
  both steps of the rig (13 mm simulated) and never stands still: during the 10 s hold the slider travels 150 mm over
  an 11 mm range, the command scattering 22 mm/s. Figures (script `docs/report-src/control/stage0_figs.py`):
  `ctrl-stage0-steps.png` (the 500 → 450 mm step of the three variants, distance from the slider's travel, ±5 mm band
  = P2), `ctrl-stage0-hold.png` (the slider during the hold, target still) and `ctrl-stage0-hand.png` (hand tests at
  500 mm, SIMC P at Tf 60 ms (15-27-37) and textbook SIMC PI (14-55-46): the target's position from the reading and the
  slider's, r + K·p). In its hand test the textbook PI overshoots the stops by up to ~30 mm (one clean stop at
  305 mm/s: 29.7 mm) and swings at every reversal; the SIMC P stays within 9 mm.
- **The I term is left out**, as at the design stage: the plant integrates, so P reaches every fixed setpoint; I only
  removes the lag behind a moving target and pays it back as overshoot, on the rig as in simulation.
- **The P on the rig** steps faster than simulated (0.22 s) but overshoots 6.8 mm instead of 2.9 mm, and in the hand
  test stops from 410-430 mm/s overshoot 8-9 mm. At standstill it is never quite still: 10.7 corrections per second,
  the slider creeping 5.7 mm/s (the predictor controller at 350 mm: 1.2/s, 0.2 mm/s). Without a deadband, P follows
  the low-passed reading inside one sensor level (7 mm at 500 mm) until the level flips, so the slider wanders by up to
  a step; the simulator's sensor does not flicker between levels and does not show it. Delay behind a moving target:
  250 ms (predictor: 190 ms). Stage 1 adds the shaping against exactly this.

### 8.2 Stage 1: + shaping (2026-11-26)

Controller 2 in the firmware (`pid_controller.c`): the plain P on the low-passed reading with the predictor's shaping
that needs no speed estimate: error deadband max(3 mm, half a sensor step at the setpoint), half gain for the first
10 mm beyond it (always: no speed estimate tells a moving target from a still one), double gain beyond 20 mm, slew
limit 1000 mm/s² on corrections below 60 mm/s. No setpoint profile, no predictor.

**Search** (simulation, as stage 0, plus Tf 0-20 ms): with the deadband taking over the noise, a shorter filter
pays; the best is SIMC P at Tf 20 ms (Kp 5.35): steps 0.4 mm, stops ≤ 5 mm, jitter 1.1 mm/s, missing only P4
(13.2 / 25.2 mm: the deadband and the half gain add lag). Every PI still fails P2 by 16-17 mm.

**Rig tuning** (Measure at 500 mm; P4 from the model):

| Tf | Kp (× SIMC) | P1 rise | P2 step | P3 | P4 30 / 100 | P5 jitter | Misses |
|---|---|---|---|---|---|---|---|
| 10 ms | 6.04 (1.0) | 0.11 s | 9.7 mm | 0.61 s | 13.3 / 23.5 mm | 0.0 mm/s | P2, P4 |
| 20 ms | 5.90 (1.1) | 0.12 s | 13.7 mm | 0.74 s | 12.8 / 24.8 mm | 0.0 mm/s | P2, P4 |
| 20 ms | 5.35 (1.0) | 0.13 s | 12.8 mm | 0.95 s | 13.5 / 25.6 mm | 0.4 mm/s | P2, P4 |
| 20 ms | 5.10 (0.95) | 0.13 s | 6.2 mm | 0.95 s | 14.0 / 25.6 mm | 0.0 mm/s | P2, P4 |
| 20 ms | 4.80 (0.9), 3 runs | 0.15 s | 1.0 / 4.1 / 8.7 mm | 0.23-1.16 s | 14.5 / 26.4 mm | 0.4-0.7 mm/s | P2 (1 of 3), P4 |
| **20 ms** | **4.30 (0.8), 2 runs** | **0.16 s** | **0.0 / 0.3 mm** | **0.20-0.23 s** | **15.2 / 28.9 mm** | **0.0 mm/s** | **P4 (+90 / +16 %)** |
| 30 ms | 4.79 (1.0) | 0.14 s | 11.4 mm | 0.93 s | 15.7 / 26.9 mm | 0.5 mm/s | P2, P4 |

The step overshoot is a threshold effect of the double gain: a 50 mm setpoint jump puts ~46 mm of error past the
deadband, the effective gain there is 2 × Kp (10.7 1/s at Kp 5.35, about twice SIMC), the command saturates near
400 mm/s and whether the slider stops in time depends on timing that varies from run to run (Kp 4.8: 1-9 mm). In the
full controller a setpoint change goes through the profile (stage 5), so large errors come only from a fast target,
which the double gain is for: the double gain and the profile belong together. Steady error at 500 mm: ~1.2 mm (the
slider rests anywhere inside its 3.7 mm deadband).

**Stage 1 result: P with shaping on the reading through a 20 ms low-pass, Kp 4.3 1/s (0.8 × SIMC), Ti 0.** In
absolute terms a sharper controller than stage 0 (a third of the filtering, a higher Kp): the deadband does the noise
suppression the filter did. Hand test (session 16-10-17): stops from up to 365 mm/s overshoot at most 3.6 mm (mean
1.0 mm, 6 stops); delay behind a moving target 210 ms (stage 0: 270 ms); standstill: no correction at all in Measure
(jitter 0, against 6.1 mm/s for stage 0). It misses only P4: the deadband and the half gain add lag.

### 8.3 Stage 2: Kalman filter instead of the low-pass (2026-11-26)

Controller 3 in the firmware: stage 1's shaping on the Kalman filter's distance estimate (own travel as its input,
as old as the reading), no Smith, no target prediction, no feed-forward. Its own parameter: σA.

**Search** (simulation, Kp around SIMC with θ alone, 6.95 1/s, × 0.6-1.5; Ti 0 or 1-2 × 8θ; σA 100 / 300 /
1000): every PI fails P2 by 12-15 mm on steps and ~20 mm on stops; the best P is 0.8 × SIMC (Kp 5.56), at σA 1000
(stops ≤ 2 mm) or 300 (stops up to 9.5 mm), missing P4 (12.6-14.6 / 24.4-24.6 mm).

**Rig tuning** (Measure at 500 mm; P4 and P6 from the model, P6 now without the low-pass for this controller):

| σA | Kp (× SIMC) | P1 rise | P2 step | P3 | P4 30 / 100 | P5 sse / jitter | Misses |
|---|---|---|---|---|---|---|---|
| 1000 | 4.90 (0.7) | 0.16 s | 0.0 mm | 0.24 s | 15.5 / 26.3 mm | 0.2 mm / 0.4 mm/s | P4 |
| **1000** | **5.56 (0.8), 2 runs** | **0.14 s** | **0.05 / 0.0 mm** | **0.20 s** | **14.7 / 24.5 mm** | **0.7-0.9 mm / 0.4-0.7 mm/s** | **P4 (+84 %)** |
| 1000 | 6.25 (0.9) | 0.12 s | 4.2 mm | 0.52 s | 12.8 / 24.9 mm | 0.7 mm / 0.4 mm/s | P4 |
| 1000 | 6.95 (1.0), 2 runs | 0.12 s | 4.3 / 8.3 mm | 0.46-0.62 s | 12.6 / 22.4 mm | 0.6-0.9 mm / 0.3-0.8 mm/s | P4, P2 (1 of 2) |
| 300 | 4.90 (0.7) | 0.17 s | 0.0 mm | 0.30 s | 13.3 / 25.8 mm | 0.8 mm / 0.0 mm/s | P4 |
| 300 | 5.56 (0.8) | 0.14 s | 0.0 mm | 0.24 s | 12.5 / 25.1 mm | 0.9 mm / 0.4 mm/s | P4 |

**Stage 2 result: the Kalman estimate with shaping, Kp 5.56 1/s (0.8 × SIMC), σA 1000.** As in stage 1, a higher
Kp overshoots a setpoint jump unreliably through the double gain. Hand test (session 16-26-47): still at standstill
(0.44 corrections/s, 0.5 mm/s), delay behind a moving target 190 ms (stage 1: 210 ms), but stops from 300-470 mm/s
overshoot 10 mm on average and up to 20 mm, followed by a slow creep back. A replay of the filter on the log shows
the cause: its estimate follows the reading within ~17 mm at the fastest moments, but during a fast own move the
sensor has not yet shown up to 39 mm of the slider's travel, and without the Smith part the controller keeps pushing
~70 ms too long; the rest (~10 mm) lies in the half-gain, slew-limited zone and is corrected slowly. Stage 3 adds
exactly that travel back.

**Decision after stage 2:** the Kalman filter is not *clearly better* by the rule fixed before (P4 3 % / 15 % better,
needed 20 %; jitter both ~0; stops worse, though from faster moves and for a reason stage 3 removes). So stage 3 runs
Smith on both filters, which is also the fair comparison.

### 8.4 Stage 3: + Smith, on both filters (2026-11-26/27)

Controllers 4 (Kalman estimate − K × the own travel the reading does not show yet, `Kalman2_Unseen`) and 5 (the
low-passed reading − K × (position now − the position one dead time ago through the same low-pass)), each with stage
1's shaping. With the own motion's delay out of the loop, SIMC no longer limits Kp (residual delay ~10 ms); the noise,
the margins and the response to target motion do.

**Two criteria came out of this stage** (targets, §P6 in `docs/report-notes.md`): the phase margin of a Smith
controller is rated at the residual delay (the delay model's error, 7.5 / 27.5 ms), since the full-delay margin no
longer says whether the loop settles by itself; and **P6c**, the worst amplification of target motion ≤ 1.4, since the
target's own motion still reaches the controller θ late. At Kp 16-20 the rig showed why: a target ringing at ~4 Hz
made the distance swing more than the target (the slider moves almost in antiphase), and normal hand moves produced
bang-bang swings (Kp 20: 17 episodes in 221 s) that died out once the target stood still. The model's peak:
1.22 (Kp 4.3) … 1.39 (Kp 10) … 1.52 (Kp 16) … 1.60 (Kp 20) for Kalman + Smith; the low-pass's lag makes it reach 1.4
already at Kp 7 (Tf 20 ms). The double gain makes the effective gain 2 × Kp on large errors (1.63 at Kp 11 × 2), a
known exceedance left to the gain curve (stage 6). Rated with P6c, the earlier picks miss it slightly: stage 0 1.48,
stage 1 1.42, stage 2 1.44.

**Rig tuning** (Measure at 500 mm; P4, P6 and P6c from the model):

| Controller | σA / Tf | Kp | P1 rise | P2 step | P3 | P4 30 / 100 | P5 jitter | P6c | Notes |
|---|---|---|---|---|---|---|---|---|---|
| 4 Kalman + Smith | 300 | 9 | 0.32-0.33 s | 0.0 mm | 0.61 s | 13.2 / 25.8 mm | 0.0 | 1.37 | end creep on both steps |
| 4 | 300 | 16 | 0.11 / 0.36 s | 0.2 mm | 0.17 s | 9.3 / 22.0 mm | 0.0 | 1.52 | |
| 4 | 1000 | 16 | 0.11 s | 0.0 mm | 0.18 s | 10.5 / 23.1 mm | 0.0 | 1.52 | hand test: dribbling, stops ≤ 18.5 mm |
| 4 | 300 | 20, 2 runs | 0.11 s | 0.0 / 2.3 mm | 0.17-0.18 s | 8.7 / 20.7 mm | 0.0-0.7 | 1.60 | hand test: bang-bang swings |
| 4 | 300 | 25 | 0.11 s | 4.2 mm | 0.25 s | 9.1 / 18.8 mm | 0.0 | — | |
| **4** | **300** | **10, 2 runs** | **0.29 / 0.58 s** | **0.0 mm** | **0.45-0.76 s** | **12.0 / 25.1 mm** | **0.0** | **1.39** | **stage 3 result** |
| 4 | 1000 | 10 | 0.51 s | 0.0 mm | 0.75 s | 13.1 / 26.2 mm | 0.3 | 1.39 | |
| 5 low-pass + Smith | 50 ms | 9 / 12 / 16 | 0.46 / 0.34 / 0.12 s | 0.0 mm | 0.64 / 0.73 / 0.17 s | 13.6-11.7 / 30.5-26.6 mm | 0.1-0.3 | 1.6+ | |
| 5 | 20 ms | 16 / 20 | 0.14 / 0.11 s | 0.0 / 3.1 mm | 0.31 / 0.17 s | 10.9-10.6 / 24.8-22.9 mm | 0.4-0.9 | 1.6+ | |
| 5 | 20 ms | 7 | 0.60 s | 0.0 mm | 0.92 s | 14.4 / 31.7 mm | 0.5 | 1.40 | low-pass + Smith at P6c |

**Stage 3 result: Kalman + Smith with shaping, Kp 10 1/s, σA 300** (the highest gain within P6c). Hand test
(session 2026-11-27 17-11-26, with ringing flicks): 3 bang-bang episodes per minute, mostly 3 reversals (Kp 16: 15,
Kp 20: 4.6 with up to 9), still at standstill (0.8 corrections/s, creep 0.3 mm/s), stops 3.6 mm on average, up to
19.9 mm, delay 230 ms; a target ringing at 2.5-3 Hz is followed at 0.06-0.76 of its swing without running away.
It misses P1 (the step ends in a slow creep: the slider stops a few mm short and the half gain with the slew limit
covers the rest; the setpoint profile of stage 5 removes it) and P4 (12.0 / 25.1 mm).

**Kalman against the low-pass, at equal target-motion amplification (P6c = 1.4):** Kalman + Smith Kp 10 lags
12.0 / 25.1 mm, low-pass + Smith Kp 7 14.4 / 31.7 mm: 17 % / 21 % better, and it rises faster. That meets the
"clearly better" rule (≥ 20 % on P4): stages 4-5 build on the Kalman filter only.

### 8.5 Stage 4: + target prediction (2026-11-27)

Controller 6: the flagship's predictor without the setpoint profile: Kalman + Smith with the target's speed (capped
30 mm/s) projected over the dead time and fed forward, the speed deadband, half gain only while the target stands
still. Its own parameter, the speed cap, is a firmware constant (30 mm/s on the rig).

**Search** (simulation, Kp 4.3-12, σA 300 / 1000, cap 20 / 30 / 45 mm/s): the prediction meets P4 (5-7 / 15-18 mm
against 12 / 25 mm in stage 3); the cap trades P4 against the stop overshoot as designed (cap 20: stops ≤ 5 mm,
P4 7.0 / 17.8; cap 30: P4 5.0 / 17.3, stops up to 7.9 mm; cap 45: P4 4.4 / 14.1, stops up to 8.9 mm); P6c limits Kp
to 10 as before.

**Rig tuning** (Measure at 500 mm, cap 30 mm/s; P4, P6 and P6c from the model):

| σA | Kp | P1 rise | P2 step | P3 | P4 30 / 100 | P5 jitter |
|---|---|---|---|---|---|---|
| 1000 | 10 | 0.64 s | 1.4 mm | 1.35 s | 5.2 / 17.6 mm | 1.5 mm/s |
| **300** | **10** | **0.59 s (0.45 s in a second run)** | **0.4 mm** | **0.69 s** | **5.9 / 15.7 mm** | **0.0-2 mm/s** |
| 1000 | 8 | 0.51 s | 0.2 mm | 2.31 s | 7.8 / 17.6 mm | 1.6 mm/s |
| 300 | 8 | 0.67 s | 0.0 mm | 1.13 s | 5.7 / 18.2 mm | 0.0 mm/s |

**Stage 4 result: Kp 10, σA 300, cap 30 mm/s.** By the targets it is better than stage 3: it meets P4 and misses P1
(as stage 3) and P2 on stops (hand test only, as stage 3). P1: the step back to 500 mm ends in a creep (the slider
stops ~8 mm short where the sensor holds a level, and the half gain with the slew limit covers the rest), not a slow
move; without the profile the 90 % point of a step lies in the shaping's slow zone, so the rise time hardly depends
on Kp. Hand test (session 2026-11-27 17-21-05): it follows a moving target much better (delay 170 ms against 230 ms,
tracking error 7.3 against 16.9 mm rms) but is livelier at standstill (1.4 corrections/s, creep 1.8 mm/s against
0.8 / 0.3) and overshoots stops more (mean 5.6 mm, up to 39 mm; from 300-440 mm/s 8-15 mm): the fake target speeds
from the sensor's level jumps switch to full gain and are fed forward, and the trusted 30 mm/s adds to a stiff P.
Kp 6 (the flagship's gain) would likely be calmer at a small P4 cost; not measured, left to stage 6's gain curve.

### 8.6 Stage 5: + setpoint profile (2026-11-27)

Controller 1, the flagship: stage 4 with the setpoint profile (3000 mm/s², up to 400 mm/s, its speed fed forward).
For the comparison, controller 7 is the flagship without the target prediction (Kalman + Smith + shaping + profile),
to see what the prediction is worth once the profile is in place. All at σA 300, cap 30 mm/s.

**Rig tuning** (Measure at 500 mm; P4, P6c from the model):

| Controller | Kp | P1 rise | P2 step | P3 | P5 sse / jitter | P4 30 / 100 | P6c |
|---|---|---|---|---|---|---|---|
| 1 flagship | 10, 2 runs | 0.14-0.15 s | 1.8 / 0.3 mm | 0.22 s | 1.2-1.3 mm / 0.0-0.5 mm/s | 4.8 / 16.0 mm | 1.39 |
| **1 flagship** | **6** | **0.15 s** | **0.3 mm** | **0.23 s** | **1.2 mm / 1.7 mm/s** | **5.6 / 21.1 mm** | **1.27** |
| 7 no prediction | 10 | 0.14 s | 4.0 mm | 0.40 s | 1.2 mm / 0.0 | 11.4 / 25.0 mm | 1.39 |
| 7 no prediction | 6 | 0.14 s | 0.5 mm | 0.21 s | 1.1 mm / 0.0 | 15.2 / 31.7 mm | 1.27 |

The profile fixes P1 (0.14 s against 0.3-0.6 s in stages 3-4): a step now runs on a planned path instead of ending
in the shaping's slow zone. All four meet P1-P3 and P5; without the prediction P4 is missed at both gains.

**Hand tests at 500 mm** (stop overshoot by the target's speed before the stop, mean / max mm (count); p90 v = the
90th percentile of the target's speed, how hard the test was):

| Controller, Kp, session | p90 v | Stops < 200 mm/s | 200-350 | > 350 | Still: corrections/s, creep | Delay | Bang-bang/min |
|---|---|---|---|---|---|---|---|
| 1, Kp 10, 17-34-47 | 411 mm/s | 1.0 / 2.9 (5) | 4.7 / 7.0 (3) | 7.8 / 16.8 (24) | 2.4, 0.9 mm/s | 210 ms | 4.7 |
| **1, Kp 6, 17-39-18** | **256 mm/s** | **1.2 / 4.5 (9)** | **2.5 / 6.8 (3)** | **4.0 / 12.4 (8)** | **0, 0** | **210 ms** | **3.8** |
| 7, Kp 10, 17-49-01 | 265 mm/s | 0.4 / 0.9 (5) | 0.0 (1) | 0.0 (1) | 0.7, 1.6 mm/s | 230 ms | 3.5 |
| 7, Kp 10, 17-52-04 (fast stops, 18 s) | 369 mm/s | — | — | 4.8 / 9.8 (3) | 3.5, 1.0 mm/s | 190 ms | 10.2 |
| 7, Kp 6, 17-46-18 | 197 mm/s | 0.6 / 3.1 (10) | 0.1 (1) | 0.4 / 0.7 (4) | 2.2, 3.6 mm/s | 230 ms | 3.9 |

**Stage 5 result: the flagship, Kp 6, σA 300.** Findings:

- **The prediction is what meets P4** (5.6 / 21.1 against 15.2 / 31.7 mm at Kp 6) and costs almost nothing at stops:
  without it fast stops still overshoot (4.8 / 9.8 mm at Kp 10); the clean stops of the first controller-7 test came
  from gentle moves. The overshoot after a fast stop comes from the dead time (the stop is seen θ late while the
  slider keeps moving), not from the speed feed-forward.
- **Kp 6 beats Kp 10** with the prediction: Kp 10 meets every Measure and model target and has more P4 margin, but
  overshoots fast stops more (7.8 / 16.8 against 4.0 / 12.4 mm; its test was also faster, p90 411 against 256 mm/s),
  corrects at standstill (2.4/s against none) and sits at the P6c limit (1.39 against 1.27). A stiffer gain turns the
  stale error after a stop into a faster correction, and the sensor's level jumps into corrections at standstill.
- **Both miss P2 on the worst fast stop** (5 mm); the mean stays within it at Kp 6.
- **Open: the Smith part's case.** At Kp 6 the Smith part raises Kp only a little over stage 2's 5.56 (its gain on the
  steps and the margins aside); its case rests on a higher gain being usable. Stage 6 tries to make Kp 10 best by
  shaping the gain against the error and the target's speed (where the halving and doubling apply, or a curve), so
  the stop overshoot and the standstill corrections drop while P4 keeps Kp 10's margin.

### 8.7 Stage 6: gain shaping and the flagship's gain (2026-11-27)

Aim: a higher gain than stage 5's Kp 6 without the stop overshoot, since the Smith part is worth most where it allows
a gain the full dead time would not.

**Gain curve, simulation** (flagship at Kp 10, 500 mm; fast stops added: target at 200 / 350 / 500 mm/s, stopping
within 0.08 s): the doubling beyond 20 mm and a taper at large errors (0.5-0.7 × Kp beyond 20-30 mm) change the stop
overshoot by fractions of a mm, since a stop ends at a small error. The gain at small errors while the target moves
decides it: half gain for the first 5-8 mm also while moving brings the stops to Kp 6's (2.0-2.5 / 5 mm) and the lag to
Kp 6's (6.0-6.6 / 18-21 mm). Every curve lies on the same trade-off as plain Kp 6-10: the stop is seen one dead time
late, so lag ≥ v·t_b − ε (P4's derivation), and no curve beats Kp 6 on both. The doubling is not needed at Kp 8-10
(at 100 mm/s the error stays below 20 mm); without it the gain never exceeds Kp, so P6c holds at every error size.

**Without the Smith part** (controller 8: the flagship with the own unseen travel left in the distance, Kp 6, rig
Measure 18-01-36): rise 0.13 s, step overshoot **18.7 mm** (P2 fails; simulation 12.8 mm), settle 0.78 s, P4
3.6 / 14.5 mm, P6c 1.48 (fails), full-delay PM 65° / 52°. The controller keeps driving for a dead time it does not see:
less lag, large overshoot; simulated stops 10-23 mm. Stops were not hand-tested (the step overshoot was decisive).
The Smith part stays.

**The flagship's gain, rig** (Measure at 500 mm: all pass, no step overshoot at Kp 7-8, rise 0.14-0.15 s, jitter 0;
hand tests at 500 mm, fast stops = target faster than 350 mm/s before the stop; p90 v = how hard the test was):

| Kp | P4 30 / 100 | P6c | Session | p90 v | Fast stops: n, median, > 5 mm, > 10 mm, mean / max | Still: corrections/s, creep |
|---|---|---|---|---|---|---|
| 6 | 5.6 / 21.1 mm | 1.27 | 17-39-18 | 256 mm/s | 8, 2.1 mm, 25 %, 12 %, 4.0 / 12.4 mm | 0, 0 (5 s still) |
| 7 | 5.6 / 20.5 mm | 1.31 | 18-04-34 | 300 mm/s | 34, 2.3 mm, 29 %, 9 %, 3.9 / 13.5 mm | 1.9/s, 2.9 mm/s |
| **8** | **6.1 / 18.2 mm** | **1.34** | **18-14-43** | **374 mm/s** | **8, 1.6 mm, 25 %, 0 %, 2.9 / 8.8 mm** | **1.1/s, 0.75 mm/s (10 s still)** |
| 9 | 5.4 / 16.8 mm | 1.37 | 18-19-23 | 397 mm/s | 10, 2.5 mm, 30 %, 0 %, 2.8 / 6.8 mm | — (0.4 s still) |
| 10 | 4.8 / 16.0 mm | 1.39 | 17-34-47 | 411 mm/s | 24, 8.3 mm, 71 %, 33 %, 7.8 / 16.8 mm | 2.4/s, 0.9 mm/s |
| 10, repeat | 4.8 / 16.0 mm | 1.39 | 18-21-21 | 326 mm/s | 7, 0.1 mm, 14 %, 0 %, 1.5 / 7.8 mm (200-350 mm/s: 4.0 / 10.6 mm) | 0.7/s, 0.7 mm/s (7.5 s still) |

Kp 8 also in session 18-08-56 outside the blue-box parts (below): 15 fast stops, mean 2.7 mm, max 9.0 mm. Kp 9
Measure: one of two runs settled in 1.17 s (end creep), the other in 0.23 s. The P4
values come from the model with sensor noise (± 0.5 mm between runs). The bang-bang episodes of 18-14-43 (6.7/min) are
all fast back-and-forth hand moves (target swing 160-240 mm), not oscillation at a still target.

**Stage 6 result: the flagship at Kp 8, σA 300** (stage 5's shaping unchanged; firmware default). With a good
target Kp 8, 9 and 10 (repeat) stop alike within the tests' scatter (fast stops 1.5-2.9 mm on average, worst
6.8-8.8 mm); Kp 8 has the most evidence (23 fast stops, none above 10 mm; a calm 10 s hold) and a margin on P6c
(1.34 against Kp 10's 1.39 at the 1.4 limit; the first Kp 10 test, stops up to 16.8 mm, shows that edge), for ~2 mm
more lag at 100 mm/s than Kp 10. 44 % above stage 2's SIMC gain (5.56), which the Smith part makes usable.

**The gain as a curve of the target's speed (controller 9).** While the slider follows a target at speed v it lags
e = v / (K·Kp); when the target stops it is seen θ late, the slider runs on v·θ and brakes over v²/(2·K·a)
(a = 5000 mm/s², the firmware's ramp). The overshoot stays within ε = 5 mm (P2) if
Kp(v) ≤ (v/K) / (v·θ + v²/(2·K·a) − ε): with θ = 103 ms (largest) 14.9 / 9.6 / 8.1 / 7.3 / 6.6 1/s at 100 / 200 /
300 / 400 / 500 mm/s. So the best gain does depend on the speed, but it falls with it (braking grows with v²): the
double gain bends the wrong way, and at small and medium speeds the bound approaches 1/(K·θ) ≈ 9 1/s, which derives
the rig's best Kp 8-10 (Kp 8 = 1/(K·0.116 s)). The same shape (linear near zero, a braking curve far from it) is the
proximate time-optimal servomechanism (PTOS, Workman et al. 1987); the fal function of ADRC (Han 2009) also lowers the
gain at large errors. Controller 9 = the flagship with the double gain replaced by this bound as a cap on the
correction, |P + target speed| ≤ a·(√(θ² + 2(|e| + ε)/(K·a)) − θ) (active beyond ~40 mm at Kp 8); the half gain at a
still target stays (its criterion is the noise, P5).

Simulation (Kp 8, hand-like moves and stops within 80 / 20 ms from 200-500 mm/s): stops within ~1 mm of the flagship,
P4 unchanged (at 100 mm/s the error stays below 20 mm), since hand moves of 50-250 mm are too short for the slider to
reach the steady lag where the curves differ. Rig (Kp 8): Measure alike (step overshoot 0-4.3 mm for both, scattering
between runs); hand test 18-56-07 (p90 364 mm/s, target peaks up to 940 mm/s): fast stops 3.5 / 6.5 mm (n 7, none above
10 mm), still 1.0 corrections/s, creep 2.3 mm/s, against the flagship's 2.9 / 8.8 mm (n 8), 1.1/s, 0.75 mm/s; the
slider runs at full speed half as often (7 % against 14 % of the time). No significant improvement: the flagship keeps
the double gain; controller 9 and the derivation stay as the reasoning for the gain.

**A target that misleads the sensor.** A blue box moved slowly towards the sensor made the reading jump 150-500 mm too
far for 0.1-0.2 s (14 jumps in session 18-08-56, the first with the slider still: 483 → 681 mm in 0.1 s; 0-4 in the
sessions with a hand). The controller chases each at full speed and the swings bring the next jump: 7 reversals in
6 s. Likely the box's surface (a glossy face or an edge in the light spot of the triangulating sensor); not verified.
The jump builds over ~5 samples, so the Kalman filter's innovation gate passes it. The same box at Kp 10 (session
18-27-00) gave one jump and no chasing, but its reading jittered ±15 mm on some slow approaches and the slider
followed (distance error up to 39 mm, 11.7 mm rms over 3 s): the effect depends on how the box is held, not on the
gain. Hand tests use a hand or a matt white target; the controller is tuned for a good target. A worse target needs a
better sensor or less reaction to fast changes of the reading (a lower gain or more filtering, which also slow the
reaction to real moves; or a plausibility check on the target's acceleration, which a fast hand flick resembles).

### 8.8 The three demonstration controllers, retuned (2026-12-11)

For the demonstration the chain is reduced to three controllers, each retuned on the rig: **without Kalman**
(controller 2, stage 1: P with shaping on the reading through a 20 ms low-pass), **without Smith** (controller 8, the
flagship without the Smith part) and the **flagship** (controller 1). Figures and their script:
`docs/report-src/control/demo_figs.py` → `figures/ctrl-demo-steps.png` (the 500 → 450 mm step of each at its best
gain, and without Smith at Kp 7), `ctrl-demo-track.png` (simulated target moving at 30 / 100 mm/s),
`ctrl-demo-hand.png` (the two hand tests and the lag by target speed). Logs: `pc-app/data/operate/2026-12-11`.
The firmware's controller list starts with these as presets: IDs 1 flagship, 2 without Kalman, 3 without Smith
(controller 8 above); `control_model.py` still numbers them 1, 2, 8 (and low-pass + Smith 5).

**Measure at 500 mm** (P4 and P6c from the model; misses in bold):

| Controller | Kp | Session(s) | P1 rise | P2 step | P3 | P4 30 / 100 | P6c | Misses |
|---|---|---|---|---|---|---|---|---|
| without Kalman, Tf 20 ms | 3.8 | 15-04-54 | 0.25 s | 0.0 mm | 0.49 s | 16.2 / 28.5 mm | 1.36 | P4 |
| | **4.0** | 15-09-31, 15-11-20 | 0.18 s | 0.0 mm | 0.25-0.26 s | 16.6 / 27.7 mm | 1.39 | P4 |
| | 4.3 (stage 1) | 15-04-29 | 0.16 s | 0.0 mm | 0.23 s | 15.2 / 28.9 mm | **1.42** | P4, P6c |
| | 4.8 | 15-05-18 | 0.15 s | 0.0 mm | 0.22 s | 14.5 / 26.4 mm | **1.49** | P4, P6c |
| without Smith | 2.5 | 15-09-07 | 0.14 s | **5.9 mm** | 0.75 s | 7.3 / **27.3 mm** | 1.17 | P2, P4 |
| | **3.0** | 15-08-43, 15-10-31, 15-10-56 | 0.13-0.14 s | **6.3-8.7 mm** | 0.96-**1.15 s** | 6.1 / 23.5 mm | 1.21 | P2 (3 of 3), P3 (2 of 3) |
| | 3.5 | 15-08-18 | 0.13 s | **7.4 mm** | 0.96 s | 5.2 / 21.6 mm | 1.25 | P2 |
| | 4.0 | 15-06-32, 15-09-55 | 0.12-0.13 s | **8.2-12.1 mm** | 0.89-**1.10 s** | 4.2 / 19.6 mm | 1.29 | P2, P3 (1 of 2) |
| | 5.0 | 15-06-07 | 0.12 s | **11.1 mm** | 0.99 s | 3.6 / 17.5 mm | 1.38 | P2 |
| | 6.0 | 15-05-43 | 0.12 s | **19.3 mm** | 0.83 s | 3.6 / 14.5 mm | **1.48** | P2, P6c |
| | 7.0 | 15-06-56 | 0.11 s | **19.3 mm** | **2.35 s** | 3.0 / 12.9 mm | **1.60** | P2, P3, P6c |
| flagship | 7.0 | 15-07-21 | 0.15 s | 0.0 mm | 0.23 s | 5.6 / 20.5 mm | 1.31 | — |
| | **8.0** | 15-03-57, 15-11-45 | 0.15 s | 0.0 mm | 0.22-0.23 s | 6.1 / 18.2 mm | 1.34 | — |
| | 9.0 | 15-07-45 | 0.15 s | 0.0 mm | 0.23 s | 5.4 / 16.8 mm | 1.37 | — |

All hold still at 500 mm (jitter 0-1 mm/s, steady error ≤ 0.2 mm). Choices: without Kalman **Kp 4.0** (the highest
gain within P6c; stage 1's 4.3 was chosen before P6c existed and now misses it by 0.02); without Smith **Kp 3.0**
(no gain meets P2: the step overshoot falls with Kp but stays ≥ 6 mm even at Kp 2.5, where P4 is lost; Kp 3 misses
only P2 and partly P3, by the slow creep back after the overshoot); flagship **Kp 8** (unchanged).
After the firmware restructure (`controller.c`, same evening) the three defaults were measured again: flagship
16-28-08 identical (0.15 s, 0.0 mm, 0.22 s); without Smith 16-28-33 4.7 mm, 0.53 s; without Kalman 16-28-59 0.19 s,
0.0 mm, 0.41 s: within the run-to-run spread above. With the controller list (ids 1-3, Compare screen, same
evening): flagship 17-57-10 0.14 s, 0.0 mm, 0.22 s; without Kalman 17-57-34 0.21 s, 0.1 mm, 0.38 s; without Smith
17-57-59 0.13 s, 7.7 mm, 1.11 s, so the 4.7 mm of 16-28-33 was a low draw and Kp 3 misses P2 (and here P3) as chosen.

**Hand tests at 500 mm**, same pattern (still, slow steady moves ~30 mm/s, medium ~100 mm/s, fast stops; both p90 of
the target's speed 134 mm/s): without Kalman 15-15-13 (28 s), flagship 15-17-27 (39 s). Lag = the real distance minus
the setpoint in the direction of the target's motion, median over the samples in each speed band:

| Target speed | 15-50 mm/s | 50-100 mm/s | 100-200 mm/s | 200-400 mm/s |
|---|---|---|---|---|
| without Kalman (Kp 4) | 14.1 mm | 24.9 mm | 28.7 mm | 49.7 mm |
| flagship (Kp 8) | 5.1 mm (−64 %) | 12.4 mm (−50 %) | 17.3 mm (−40 %) | 37.7 mm (−24 %) |

The simulation predicted the same (P4 16.6 → 6.1 mm at 30 mm/s, 27.7 → 18.2 mm at 100 mm/s). Stops: without Kalman
0.5 / 0.5 mm below 200 mm/s (n 4), 2.5 / 3.9 mm above 350 mm/s (n 3); flagship 0.1 / 0.5 mm (n 7 below 350 mm/s),
7.8 / 13.1 mm above 350 mm/s (n 4; the 2026-11-27 Kp 8 test: 2.9 / 8.8 mm, n 8). Standstill: no correction in either.

**Findings:**
- **Kalman's value is the target's speed.** At a still target and in setpoint steps the two look alike (both still,
  both step in 0.15-0.2 s without overshoot); behind a moving target the flagship lags 2-3× less at slow and medium
  speeds, visible by eye at ~30 mm/s (the slider stays on the hand) and on the plot at any speed. The relative gain
  shrinks with speed, because at high speed most of the lag is the dead time, which no controller avoids.
- **The cost is at fast stops.** Following closely, the flagship is still moving when a fast stop shows up 70 ms
  late, so it overshoots fast stops more (up to 13 mm here) than the lagging controller, which arrives after the
  target has stopped.
- **Smith's value is the gain.** Without it the flagship's gain must fall from 8 to 3 and the steps still overshoot
  (6-9 mm, creeping back for ~1 s; 19 mm at Kp 6-7), with a higher lag at 100 mm/s (23.5 against 18.2 mm).
- **Demonstration:** Smith with setpoint steps (without Smith at Kp 3: a visible overshoot and creep); Kalman with
  slow, steady hand moves (fast moves hide the difference).
