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
