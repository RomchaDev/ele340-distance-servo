# Control System chapter: brief for the report session (2026-11-19)

**Task.** Write the report's Control System chapter in Overleaf (project 6a9937e157995e7ae3cd8f67): plant
model, its identification by an open-loop step response with curve fitting, the Skogestad (SIMC) controller
design, the discrete implementation, and placeholders for the closed-loop results. Roman wants the
**approach and the mathematics** in full; code only as short snippets; screenshots of the PC app where they
show the method. Compile to 0 errors / 0 warnings and report back with the page count and open `\todo`s.

**Status of the work (write it as the product, present tense; never invent numbers).**
- Done and tested on the rig: open-loop test mode 4 and the recorder in the control-node firmware
  (2026-11-19, flashed, register checks pass), the stored sensor calibration curve (valid 176–1150 mm).
- Built and tested against the simulator: the PC app `pc-app/step_app.py` (PySide6 + pyqtgraph) that runs
  the step test, uploads the recording and fits the model (screenshots below).
- **Not measured yet:** K, τ, T, the controller gains, all closed-loop results. Write these sections fully
  (method, equations, how the numbers are obtained) as if done, with every measured or derived number as
  `\todo{measure: …}` / `\todo{from step test}` so Roman fills them in later. Values that are pure theory
  (margins in Table "SIMC margins", formulas, the lecture example) are real and go in as numbers.

**Read first:** skill `ele340-report-writing` (style, figures, Overleaf workflow), memory files
`report-sentence-style`, `report-no-change-history`; `docs/control-design-plan.md` sections 4–6 (the full
method this chapter documents; the chapter must agree with it); `docs/communication.md` (registers 52–187);
`firmware/README.md` (modes, recorder). Lectures (cite by date and title):
`C:\personal\ele340-lectures\10-28 - Control system overview and discrete PID.pdf`,
`11-04 - Skogestad PID tuning and exam review.pdf`, `11-04 - Skogestad tuning example.pdf`
(handwritten slides: read the pages as images).

## Placement

New part `\part{Control System}\label{part:control}` between Firmware and System Tests, one file
`sections/14-control.tex` (or split into `14a-control-model`, `14b-control-design` if it passes ~10 pages).
Figures `figures/ctrl-*.png`, labels `sec:ctrl-…`, `fig:ctrl-…`, `tab:ctrl-…`, `eq:ctrl-…`. Update the
introduction's report-structure paragraph and `00c` "Functional tests" (`\todo` for closed loop → this part).
Equations: `equation`/`align` with `\label`, `\mathrm{e}^{-\tau s}` style, units with `\SI`.

## Chapter outline and content

### 1. Control Task and Loop Structure (`sec:ctrl-loop`)
- One paragraph: the controller keeps the distance y between the sensor and the target at the setpoint r by
  commanding the LinMot's **speed** u; the target moves by hand (a disturbance d). Runs on the control node
  once per new distance (every 10 ms, Ts = 10 ms).
- **Figure `ctrl-loop` (draw, blockstyle as in `fw_layers.py`):** r → (Σ: y − r) → C(s) → u [mm/s] →
  LinMot (1/s, position p) → K → e^{−τs} (drive, sensor, filter, ADC, RS-422) → (Σ: −K·p + d) → y, fed back.
  Mark which blocks run where: C on the control node; LinMot = drive + motor; sensor chain = sensor node.
- **Table `ctrl-signals`:** r setpoint [mm]; y measured distance [mm]; e = y − r [mm]; u speed command
  [mm/s], positive towards the target; p LinMot position [mm]; d target movement [mm]; K plant gain [–];
  τ dead time [s]; T time constant of the speed response [s]; Ts = 10 ms.

### 2. Plant Model (`sec:ctrl-plant`)
- Physics in one sentence each: the LinMot follows the commanded speed (its drive closes its own position
  loop on the step/direction pulses, 1 µm per pulse), so its position is the integral of u; moving p
  towards the target shortens the distance by K·p; the measurement arrives τ later; the speed builds up with
  a lag T (firmware acceleration ramp, drive).
- Time domain:
  ```latex
  T\,\ddot y(t) + \dot y(t) = -K\,u(t-\tau) + \dot d(t)            % (eq:ctrl-ode)
  ```
  With T = 0 this is the lecture's model `\dot y = -K u(t-\tau)` (lecture 11-04).
- Laplace domain (deviation from the start distance):
  ```latex
  Y(s) = D(s) - P(s)\,U(s), \qquad P(s) = \frac{K\,\mathrm{e}^{-\tau s}}{s\,(T s + 1)}   % (eq:ctrl-plant)
  ```
  1/s = LinMot (speed in, position out), K = scale, e^{−τs} = dead time, 1/(Ts+1) = lag of the speed.
- **Why K is a steady-state gain** (Roman asked; explain it in 2–3 lines): K belongs to the speed, not the
  distance. Writing v_y = ẏ: `T\dot v_y + v_y = -K u(t-\tau)`; at steady state `\dot v_y = 0`, so
  `v_{y,\infty} = -K u`; K = |slope of the distance| / commanded speed. Equivalently `V_y(s)/U(s) =
  K e^{-\tau s}/(Ts+1)` → K at s = 0. The distance itself has no steady state (it ramps). K ≠ 1 means the
  calibration curve's slope is off (the LinMot itself moves exactly 1 µm per pulse).
- **Sign convention, derived once** (`eq:ctrl-loop`): with `U = C (Y - R)`:
  ```latex
  Y = D - P C (Y - R) \;\Rightarrow\; Y(s) = \underbrace{\frac{L}{1+L}}_{T(s)} R(s) + \underbrace{\frac{1}{1+L}}_{S(s)} D(s),\qquad L(s) = C(s)P(s)
  ```
  The two minus signs (error y − r; positive speed shortens the distance) cancel, so the standard formulas
  apply with K > 0 and positive gains. Name T(s) closed loop (setpoint → distance), S(s) sensitivity
  (target movement → error), L(s) open loop. (Careful: T(s) the transfer function vs T the time constant:
  write the transfer function as `T(s)` always with the argument, or rename it `G_{cl}(s)`; pick one and say so.)
- **Where the dead time comes from — table `ctrl-delay`** (expected contributions; the total is measured
  in section 3): sensor output update every 38.3 ± 9.6 ms plus up to 5 ms output delay (GP2Y0A02YK0F
  datasheet, timing chart — check the page); MAX7407 40 Hz low-pass (group delay, `\todo{value or omit}`);
  one voltage frame every 10 ms (sensor node, ADC + RS-422, ≤ 10 ms, ~1 ms transfer); control-node
  operation ≤ 1 ms; zero-order hold of the controller output, Ts/2 = 5 ms on average; LinMot drive
  following the pulses `\todo{small, from the fit}`. Expected total 40–80 ms; lecture 11-04 gives 40–50 ms
  for this setup — use whatever the lecture says exactly.

### 3. Identification by an Open-Loop Step Response (`sec:ctrl-ident`)
- **Method in one paragraph** (lecture 11-04: "measure K and τ from a step"): no controller; the PC
  commands a speed step 0 → u in open-loop mode; the control node records the distance; a model is fitted.
- **Expected response — derive it** (`eq:ctrl-step`): `U(s) = u/s`,
  ```latex
  Y(s) = -\frac{K u\,\mathrm{e}^{-\tau s}}{s^2 (T s + 1)},\qquad
  \frac{1}{s^2(Ts+1)} = \frac{1}{s^2} - \frac{T}{s} + \frac{T^2}{Ts+1}
  ```
  ```latex
  y(t) = \begin{cases} y_0, & t < \tau\\[2pt]
  y_0 - K u\left[(t-\tau) - T\left(1-\mathrm{e}^{-(t-\tau)/T}\right)\right], & t \ge \tau \end{cases}
  ```
  and the speed of the distance `\dot y(t) = -K u (1 - \mathrm{e}^{-(t-\tau)/T})` for t ≥ τ: a delayed
  first-order step, 63 % at t = τ + T. For t ≫ τ + T the distance is a straight line
  `y \approx y_0 - K u\,(t - \tau - T)`: the lecture's tangent construction (ramp extrapolated back to y0)
  hits y0 at τ + T, i.e. it measures the **apparent dead time** θ = τ + T of the simpler model K e^{−θs}/s.
- **Figure `ctrl-step-sketch` (draw, illustration only, no data):** three stacked panels on one time axis:
  speed command u (step at 0); speed of the distance (dead time τ, then exponential, 63 % mark at τ + T,
  final value −K·u); distance y (flat y0, then curve into the ramp with slope −K·u; dashed asymptote hitting
  y0 at τ + T). Labels τ, T, θ = τ + T, slope −K·u.
- **Test setup (`sec:ctrl-ident-setup`):** drive homed; target fixed so the distance at the homed position
  is 400–500 mm (the Sharp sensor is less noisy at shorter distances; the run moves the sensor up to 200 mm
  closer and the distance stays above ~250 mm, inside the curve's 176–1150 mm); speeds 50, 100 and 150 mm/s,
  5 runs each `\todo{as done}`; 1 s standstill before the step; the run stops when the speed has been
  constant for 0.5 s or at the travel limit; then the LinMot returns to its zero.
- **Firmware support (short):** open-loop mode (command 4): the LinMot runs at the test speed in register
  62 through `LinMot_SetSpeed` (ramp 2000 mm/s², braking before the soft limits 0 … stroke − 5 mm), no
  controller; stops if the PC is silent for 1 s. Short listing of `HandleOpenLoop`
  (`firmware/control-node/controllers/open_loop.c`, ~20 lines). **Recorder** (`recorder.c`): one sample per
  voltage frame, stamped with the control node's 1 ms tick (time, distance 0.1 mm, voltage 0.1 mV, LinMot
  position 0.1 mm, speed command); 800 samples = 8 s in 8 KB RAM; the PC's write of the test speed stamps the
  step time; the PC uploads through a 24-sample register window. **Why:** a poll over USB takes 16 ms
  (FT232R latency timer) with jitter, a quarter of the dead time to be measured; the control node's tick
  removes USB and Windows timing completely. Measured on the rig: 10.0 ms mean spacing (7–13 ms, frame
  arrival jitter), event stamp correct, 161 samples uploaded in 0.48 s. Small table of the sample layout.
- **Curve fitting (`sec:ctrl-fit`) — the core of this section, explain for a reader who never did it:**
  - Unknowns θ = (K, τ, T, y0). Nonlinear least squares: choose θ to minimise
    ```latex
    J(\boldsymbol\theta) = \sum_{i=1}^{N} \bigl(y_i - y(t_i;\boldsymbol\theta)\bigr)^2
    ```
    over all N samples of the run (about 150–300). Solved iteratively (trust-region reflective method with
    bounds, `scipy.optimize.curve_fit`): from a starting point it linearises the model around the current
    parameters, `y(t;\theta+\Delta) \approx y(t;\theta) + J_\theta \Delta`, solves the linear least-squares
    step for Δ, and repeats until J stops falling. Bounds keep it physical (0.5 < K < 1.5, 0 ≤ τ ≤ 0.3 s,
    1 ms ≤ T ≤ 0.3 s).
  - **Starting point** (why needed: J has local minima in τ): a straight line fitted to the constant-speed
    part gives K0 = −slope/u and τ0 from its crossing with y0 (minus T0); T0 = 20 ms; y0 = mean before the
    step. Shown and editable in the app.
  - **Uncertainty:** the covariance `\mathrm{Cov}(\hat\theta) \approx s^2 (J^\mathsf{T} J)^{-1}` with
    `s^2 = J_{\min}/(N-4)`; ±1σ per parameter is the square root of the diagonal. Also RMS residual and R².
  - **Check of the model:** residuals y_i − y(t_i) must look like the sensor noise around zero (no pattern);
    a pattern means the model shape is wrong.
  - **What the data can and cannot tell apart (important, found in simulation):** with the sensor's
    ~2.5 mm noise, the fit cannot separate τ from T: runs with the same plant gave τ 0 / T 85 ms and
    τ 96 / T 0 ms, both with the same residuals, because a dead time and a short lag bend the ramp's start
    almost identically within the noise. **Their sum θ = τ + T (where the ramp's line crosses y0) and K are
    robust** (simulator: K 0.982 ± 0.01, θ 100 ± 12–17 ms over 6 runs, true K 0.98). So the chapter reports
    K and θ as the identified parameters; the 3-parameter split is shown only with its large ±σ, and the
    app warns when the split is undetermined. The 2-parameter fit (T fixed to 0: `K e^{-θs}/s`) is the
    lecture's model and gives θ directly. This is a result worth a sentence in the report: the
    identification is limited by the sensor noise, and the design (4.1) needs only θ.
  - **The sensor's own update** (every 38 ± 10 ms, held between updates) adds on average half its period
    to θ; it is part of the plant the controller sees and belongs in the dead-time table.
  - **The firmware's acceleration ramp:** the speed reaches u after u/2000 s (25–75 ms), which the fit
    absorbs into T (so T grows with u). The recorded LinMot position (the firmware's own pulse count) is
    fitted with the same model (K = 1) → τ_p, T_p; the drive-and-sensor part is τ − τ_p. `\todo{state
    which value is used for the design, see sec 4.1}`.
  - Snippet: the model function from `pc-app/step_fit.py` (~8 lines) `\todo{copy from the file}`.
- **PC application (`sec:ctrl-app`):** two or three screenshots with one paragraph: the guided steps (setup
  instruction with live distance → new run with speed and travel limit, stroke check → run with live plot
  and automatic stop → upload → fit with editable starting point and the equation shown → constants with
  ±σ, residuals, show/hide of points/curve/residuals/LinMot motion → run list and overlay to compare speeds);
  local tool API for scripting. Screenshot files: see "Screenshots" below.
- **Results (`sec:ctrl-ident-results`)** — placeholders: figure `ctrl-step-fit` (a representative run at
  100 mm/s: samples, fitted curve, residuals) `\todo{export from the app}`; table `ctrl-ident` with
  u [mm/s] | runs | K | θ = τ + T [ms] | RMS [mm] (mean ± std) `\todo{values}`; one sentence on the τ/T
  split (undetermined at this noise, see above); final K and θ for the design.

### 4. Controller Design with the Skogestad Method (`sec:ctrl-design`) — write as done
- **4.1 Model for the tuning.** SIMC (lecture 11-04) for an integrating process with dead time
  `K e^{-θs}/s`. The step test determines K and the sum τ + T, not the split (section 3); Skogestad's half
  rule treats a small lag as dead time anyway, so the design uses the apparent dead time from the test plus
  the zero-order hold of the controller output (the open-loop test applies the speed within 1 ms, the
  controller holds each output for Ts):
  ```latex
  \theta = (\tau + T) + \tfrac{T_s}{2}
  ```
  (SIMC for `K e^{-θs}/(s(Ts+1))` would give a PID with Td = T; with T not determinable, the PID is only a
  compared variant F with Td = θ/2, not the design.)
- **4.2 Desired closed loop and derivation** (`eq:ctrl-simc`): SIMC chooses the closed loop
  `M(s) = e^{-θs}/(T_c s + 1)` (after a setpoint step nothing happens for θ, then a first-order response
  with time constant Tc, the only tuning parameter) and solves `L/(1+L) = M` for C:
  ```latex
  C = \frac{M}{P(1-M)},\quad 1 - M = \frac{T_c s + 1 - \mathrm{e}^{-\theta s}}{T_c s + 1} \approx \frac{(T_c+\theta)\,s}{T_c s + 1}
  \;\Rightarrow\; C = \frac{1}{K (T_c + \theta)}
  ```
  (first-order Taylor e^{−θs} ≈ 1 − θs, used only in 1 − M). So P control suffices for setpoint steps;
  SIMC adds integral action against disturbances:
  ```latex
  K_p = \frac{1}{K (T_c+\theta)},\qquad T_i = k_1 (T_c+\theta),\qquad T_d = 0
  ```
  with k1 = 4 (standard) or 1.44 (faster disturbance rejection, more overshoot; lecture "Skogestad tuning
  example", which also gives the check K = 1, θ = 0.5 → Kp = 1, Ti = 4 or 1.44). Tc = θ (the standard,
  "fast and robust"); not below about 0.8θ. Numbers: `\todo{Kp, Ti from the measured K, θ}`.
- **4.3 Why the controller needs the integral (moving target)** (`eq:ctrl-ramp`): a target moving at
  constant speed v_t: `D(s) = v_t/s^2`, final-value theorem on `E = S D`:
  ```latex
  e_\infty = \lim_{s\to 0} s\,S(s)\,\frac{v_t}{s^2} = \lim_{s\to0}\frac{v_t}{s\,(1+L(s))}
  = \begin{cases} v_t/(K K_p) & \text{P controller}\\ 0 & \text{PI controller}\end{cases}
  ```
  Example for the report: v_t = 100 mm/s, Kp = 8 1/s → 12 mm lag with P only.
- **4.4 Closed-loop equations and stability** with `C(s) = K_p (T_i s + 1)/(T_i s)`:
  ```latex
  L(s) = \frac{K K_p (T_i s+1)\,\mathrm{e}^{-\theta s}}{T_i s^2},\quad
  T(s) = \frac{K K_p (T_i s+1)\,\mathrm{e}^{-\theta s}}{T_i s^2 + K K_p (T_i s+1)\,\mathrm{e}^{-\theta s}},\quad
  S(s) = \frac{T_i s^2}{T_i s^2 + K K_p (T_i s+1)\,\mathrm{e}^{-\theta s}}
  ```
  Poles with the first-order Padé approximation `e^{-θs} ≈ (1 − θs/2)/(1 + θs/2)`:
  ```latex
  \tfrac{T_i\theta}{2} s^3 + T_i\left(1-\tfrac{K K_p \theta}{2}\right) s^2 + K K_p\left(T_i-\tfrac{\theta}{2}\right) s + K K_p = 0
  ```
  `\todo{roots and damping for the chosen gains}`. Frequency response:
  `|L(j\omega)| = K K_p \sqrt{1+\omega^2 T_i^2}/(T_i\omega^2)`,
  `\angle L(j\omega) = -180^\circ + \arctan(\omega T_i) - \omega\theta`; crossover ω_c from |L| = 1; phase
  margin `PM = \arctan(\omega_c T_i) - \omega_c\theta`; gain margin `GM = 1/|L(j\omega_{180})|` where
  `\arctan(\omega T_i) = \omega\theta`; delay margin `DM = PM/\omega_c` (extra dead time the loop
  tolerates). With the SIMC rules these depend only on Tc/θ and k1 — **table `ctrl-margins` (real
  numbers, computed):**

  | Variant | Tc | k1 | ω_c·θ | PM | GM | DM/θ |
  |---|---|---|---|---|---|---|
  | A (standard) | θ | 4 | 0.51 | 47° | 2.96 (9.4 dB) | 1.6 |
  | B | θ | 1.44 | 0.58 | 26° | 2.54 (8.1 dB) | 0.8 |
  | C (calm) | 2θ | 4 | 0.34 | 57° | 4.54 (13.1 dB) | 2.9 |
  | D (fastest) | 0.8θ | 4 | 0.57 | 44° | 2.65 (8.5 dB) | 1.3 |
  | E (P only) | θ | – | 0.50 | 61° | 3.14 (9.9 dB) | 2.1 |

  Bandwidth ≈ ω_c: target movements slower than about ω_c/2π are followed. `\todo{Bode figure
  ctrl-bode from control_model.py}`.
- **4.5 Discrete implementation** (`sec:ctrl-impl`, lecture 10-28): runs once per new distance with
  Ts = 10 ms; parallel form; trapezoidal integral; D on the filtered measurement:
  ```latex
  e_k = y_k - r_{f,k},\qquad u_{P,k} = K_p e_k,\qquad
  u_{I,k} = u_{I,k-1} + \frac{K_p T_s}{T_i}\,\frac{e_k + e_{k-1}}{2},\qquad
  y_{f,k} = a\,y_{f,k-1} + (1-a)\,y_k,\; a = \frac{T_f}{T_f+T_s},\qquad
  u_{D,k} = \frac{K_p T_d}{T_s}\,(y_{f,k} - y_{f,k-1})
  ```
  `u_k = sat(u_P + u_I + u_D, ±200 mm/s)`; the LinMot ramps it at 2000 mm/s². Plus two additions found by
  simulating the loop with these limits (`docs/control-design-plan.md` 3.4, 5.8):
  **anti-windup by conditional integration** (the integral is frozen while the output is saturated and the
  error pushes further; a plain clamp gave 50 % overshoot on a 50 mm step in simulation, conditional
  integration 10 %); **setpoint weight b** as a setpoint prefilter `F(s) = (b T_i s + 1)/(T_i s + 1)`,
  `r_{x,k} = c\,r_{x,k-1} + (1-c) r_k`, `c = T_i/(T_i+T_s)`, `r_{f,k} = b r_k + (1-b) r_{x,k}`: it cancels
  part of the PI zero at −1/Ti, which causes ~30 % overshoot after small setpoint steps, and does not change
  the response to a moving target (S(s) is unchanged). D-filter choice: Tf > 5Ts = 50 ms (lecture 10-28);
  Tf = 50 ms delays a target at 200 mm/s by 10 mm. Gains, Tf and b are Modbus registers 52–61 (settable
  live). Listing: `\todo{pid_controller.c, after it is written}`.
- **4.6 Simulation** before the rig: discrete simulation of the loop as the firmware runs it (10 ms PID,
  speed and acceleration limits, dead time). `\todo{figure ctrl-sim: setpoint steps 10 mm and 50 mm and the
  100 mm/s ramp for variants A–E, with the measured K, θ}`.

### 5. Closed-Loop Tests (`sec:ctrl-tests`) — placeholders only
Procedure (setpoint sequence 700 → 690 → 700 → 650 → 750 → 700 → 600 → 700 mm, 3 s each; setpoint ramp
700 → 600 mm at 100 mm/s with b = 1, which tests exactly the moving-target response S(s); 10 s standstill),
recorded with the recorder; metrics: rise time 10–90 %, overshoot, settling time ±5 mm, steady-state error,
IAE, ramp error, standstill noise of distance and speed command. Table `ctrl-variants` (A–G, simulated vs
measured) `\todo{}`; figure overlay of step responses `\todo{}`; model versus measurement `\todo{}`;
final gains `\todo{}`.

### 6. Limitations (short list)
Speed ≤ 200 mm/s and acceleration ≤ 2 m/s² (a faster target outruns the servo); bandwidth ≈ ω_c from the
dead time; valid distance 176–1150 mm, setpoint 300–1000 mm; below 17 cm the sensor clips, below 9 cm it
folds back (the controller still backs away with a setpoint ≥ 300 mm); the curve's absolute offset is
uncertain by ~5 % until a precise reference measurement.

## Screenshots and images

In `C:\personal\ele340-distance-servo\docs\images\step-app\` (2796 × 1050 px full-window shots; look at
each before use, crop if the text gets too small at print width — check the ≥ 7 pt rule of the skill):
- `step-app-setup.png` — step 0, the setup instruction with the live distance (target placement).
- `step-app-stroke-warning.png` — the stroke check refusing a too-high speed for the travel.
- `step-app-run-fit.png` — run #2 (100 mm/s): measured points, fitted curve, LinMot motion, speed plot
  (−dy/dt smoothed vs recorded test speed), residuals, results panel with ±σ. **Main figure** for 3.
- `step-app-fit-panel.png` — the fit panel with the rendered equation and the editable starting point.
- `step-app-results.png` — the results panel alone (K, τ, T, τ+T, ±σ, RMS, R², τ_p).
- `step-app-comparison.png` — overlay of three runs (50/100/150 mm/s, y − y0) with the comparison table.
These come from the **simulator** (plant in `pc-app/servo_sim.py`: K = 0.98, dead time 55 ms, lag 15 ms,
sensor updates held ~38 ms, noise ~2.5 mm). Say so in every caption ("simulated plant …") until real runs
replace them; add `\todo{replace with rig runs}` next to each. Upload as `figures/ctrl-app-*.png`.
The app itself: `pc-app/step_app.py` (PySide6 + pyqtgraph), fit `pc-app/step_fit.py` (model function for the
snippet: `model()` or the equivalent at the top of the file), README section in `pc-app/README.md`.

## Do not
- Invent measured values; use `\todo{…}`.
- Touch other chapters except the introduction's structure paragraph and the `00c` functional-test line.
- Delete Overleaf files.
