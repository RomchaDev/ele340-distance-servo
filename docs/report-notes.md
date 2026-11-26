# Report notes

Things to do in the firmware part of the report (Overleaf) that are easy to forget. Remove an item once it is done.

## References to add

- **Timer Output (section 14), intro:** "the clock of the filter MAX7407 (TIM4, PD12), a fixed 5 kHz" (now 4 kHz, see "No averaging" below). Add a reference to the Sensor Node subsection that derives it (100 × the filter corner frequency) once that subsection exists.
- **Microcontroller Configuration, Timers and ADC:** the ADC paragraph refers to the whole Sensor Node section (`
ef{sec:fw-sensor}`) for the sample buffer. Point it to the subsection on the ADC buffer once it exists.
- **Timer Output (14.1), Choice of mode, sensor node bullet:** says the ADC samples have to come at the filter clock frequency, with `\ref{sec:fw-sensor}` to the whole Sensor Node section. Point it to the subsection that explains why, once it exists.

- **Task 6.6, Sensor input and filter (stage list):** "The filtering itself needs a clock from the microcontroller and is tested in the system integration." Not tested yet; point it to the calibration / Sensor Node section once the filtered signal is measured, or reword.

## Open decisions

- **`Core_Start` result ignored (kept for now, may change):** `main()` does not act on the `Result` that `Operations_Init` returns; the errors chapter says so. Option: on an error, light an LED and/or keep the LinMot disabled. If changed, update the sentence in 09c ("Errors at start-up are returned to `Core_Start`...") and `docs/error-handling.md` ("Not reported").

- **Sensor calibration (firmware and PC app done 2026-10-30, report partly):** `docs/sensor-calibration.md`. The sensor-control communication in the report is updated (09b: voltage message, line load, timing, `fw-stream-frame`; 09c: range check on the control node, register 9 bit 0 and 14, listings, `fw-errors`; 09a: `fw-operations`). Still to write: the calibration itself (Sensor Node chapter: voltage measurement, curve, PC app, noise; 09c's range paragraph already refers to `sec:fw-sensor` for the curve).

- **No averaging, 40 Hz filter (firmware, PC app, docs and report done 2026-11-17, except the Sensor Node chapter):** 09a/09b/09c/09d/Timer Output/6.2 and `fw-operations` are updated. Still to write in the Sensor Node chapter, the reason not to average (Roman wants it stated): the GP2Y0A02YK0F updates every 28-48 ms, and its own noise (±20 mV, Sharp FAQ in lecture 10-28 p. 1: ±10 mm at 20 cm to ±50-60 mm at 150 cm) changes only with its output, so all ADC samples between two updates carry the same error. Averaging them removes only ADC noise (LSB 0.73 mV) and adds delay: a 20 ms mean shows a new sensor value fully only 20-40 ms after it appears. The 40 Hz corner damps about 60 dB from 48 Hz, so mains hum and everything above half the 100 Hz send rate is gone before sampling; each new sensor value reaches the control node within 10 ms. Noise across sensor updates is left to the controller's filter.
  - Done 2026-11-19: the PID runs once per new distance (operation every 1 ms, Ts = 10 ms); the control chapter describes it.

- **Distance fold-back below 15 cm:** paused until the sensor is measured; the distance message is decided (the sensor node sends every voltage, the control node converts it) ("Measure first" in `docs/distance-fold-back.md`: LT1789 clipping, calibration sweep with the LinMot, noise, update timing). Then decide which safety net to implement and whether the near side can extend the range; the report gets a paragraph with the spacer as solution and the others as alternatives considered.

## Waiting for measurements

- **Task 6.6, stage 8 buck paragraph:** now ends with a reference to the CCM capture at full load in the System Integration Tests (`sec:sys-ripple`, `sys-buck-swnode.png`). Optional: a capture of the switch node with the board alone at 24 V (DCM) as a figure next to it.
- **Task 6.6, "The Assembled Boards" (`10-oppgave-6.6.tex`, end of the chapter):** `\todo` and an empty framed placeholder (`fig:asm-photos`). Fill in photos of both assembled boards, top and bottom, once the second board is soldered.
- **Task 6.6, appendix "RS-422 Loopback Test" (`app:asm-rs422`, Table `tab:asm-rs422`):** the chapter says the test passed on both boards. Fill in the second board's two results (normal loopback, pairs swapped); `\todo{result}` marks the cells.
- **Task 6.6, appendix "Second Board" (`A1-assembly-records.tex`):** `\todo` for the second board's stage readings (filled plan or a table like the first board's).
- **Task 6.6, appendix: ripple of the second board.** Test kit in `docs/tests/ripple-board2/` (also `Downloads\ripple-board2.zip`; README for the people, AGENT.md for their Claude). The testers add the table `tab:asm-ripple-board2` and the screenshots to the appendix themselves; Roman gets a message only if the result differs. Afterwards: check their appendix addition, and add one sentence in the Supply Ripple section that both boards were measured. On board 2, TG1/TG2 swap position (TG2 is next to the buck), so the pins differ from ours for the same function.

- **Error handling (15.4, Limitations):** update once the raw ADC value of a disconnected sensor and of a target beyond 150 cm are measured.

- **LinMot bring-up 2026-11-12 (firmware and docs done, report not):** drive settings in `firmware/README.md`, LinMot output section (Position Indexing, Step Dir, 1 µm, VA limits 0.3 m/s / 10 m/s², homing, zero offset 0, position limit = stroke); DIR low = positive (tested); 10 → 50 mm measured about 40 mm. Goes into the LinMot Output chapter. Also two firmware fixes found at bring-up: (1) the UART driver takes the idle line from the IRQ handler (`UART_IrqIdle`) — described in 09b (UART Driver) on 2026-11-17. (2) The PID operation no longer counts as a failed run while calibrating. (3) Calibrate right after power-up was stopped at once: "PC connected" came from the 100 ms health check, so for the first 100 ms it read "not connected"; now computed at call time (`update_pc_connected`). (4) The stroke register operation runs every 1 ms, so a calibrate command in the next request sees the new stroke (with 10 ms both could fall into one pass, command first). Also calibration now starts after the drive's homing instead of pushing the slider by hand (`docs/sensor-calibration.md`).

- **LinMot position and limits (firmware done, report not):** `linmot.c` now counts the pulses in hardware (TIM2 clocked by TIM3 via ITR2) and brakes before soft limits (v = sqrt(2 a d)). The ramp and braking run as their own 1 ms operation (`LinMot_Update`), not only when the controller sets a speed: on 2026-11-24 the sensor went out of range, the controller sent no new speeds, the pulses ran on past the limit to 212 mm and the slider hit the end; the drive faulted (following error) and our count no longer matched it. The drive's fault is not seen by the firmware (Limitations). Goes into the LinMot Output chapter; the MCU configuration chapter (pins/timers) then needs TIM2 too. Report frozen until the system is assembled.

- **Firmware changes of 2026-10-30 outside the sensor link, not in the report yet** (report frozen except the sensor-control communication):
  - 09b PC link: Modbus function 16 (write several registers): the functions table, the `Modbus_Poll` listings (length check now per function, `length_ok`, the function 16 branch) and the sentence "a length other than 8 bytes". Register table `tab:fw-regs`: registers 19-51 (voltage, sample counter, LinMot position, calibration target, stroke, curve), missed deadlines now 52 + `OP_ID`; timing table item (4) "All 30 registers".
  - Modes: command 3 = calibrate, state 3 = calibrating, running needs a stored curve (`set_mode` in `app_handlers.c`); 09a listing of `HandleStartStopButton` (now `set_mode`) and the operation-list line numbers; the new operations (stroke, calibration target and curve registers; calibration) are not in `fw-operations`.
  - 09c: errors around calibration (PC link lost during calibration stops it; a curve written while not stopped is refused; no curve: running refused) are in `docs/error-handling.md` only.
  - 09d: TIM2 as the LinMot pulse counter (set up in `linmot.c`, not CubeMX); the last flash page reserved for the curve (linker script).

- **System Integration Tests (`11-system-tests.tex`, `A2-system-test-records.tex`, written 2026-11-17):** sources and figure script in `docs/report-src/system-tests/`, data in `docs/tests/system/results-2026-11-16.md`. To add after calibration: the raw ADC values (sensor unplugged, target beyond 150 cm) for 15.4 Limitations, the link counters during calibration, and the step signal at maximum speed (PID bring-up).

## Sections still to write

- **Task 6.4 (`sections/09-oppgave-6.4.tex`):** schematic and footprint subsections are still a `\todo` above the Layout subsection. The layout's last paragraph says the board allocation was decided "after the tests in the system integration chapter": replace with `\ref` once that chapter exists.

- **Sensor Node** (`09b3-firmware-sensor.tex`): placeholder; written once the full system is assembled.
  - Check on the rig first: `sample` is 0 until the first conversion and the MAX7407 needs a few clock periods to settle, so the first readings after start-up may be too low (a range event on the control node). If so, skip the first reads.
- **LinMot Output** (`09b4-firmware-linmot.tex`): placeholder; the e-stop is already in 15.6, refer to it.

## Overleaf housekeeping

- `docs/report-src/09c-template.tex` (repo copy) predates the Result refactor; the Overleaf `09c-firmware-errors.tex` is current.

- Delete `sections/fw-layers.png` (uploaded to the wrong folder; the figure is `figures/fw-layers.png`).
- `sections/09e-firmware-commtest.tex` is no longer included from `main.tex`.

## Report sources

- `docs/report-src/` keeps the LaTeX sources and figure scripts that are not only in Overleaf (the scratchpad is cleaned regularly): `09c-template.tex`, `09d-firmware-cubemx.tex`, `fw_clock.py`. Overleaf stays the master; copy edits back here.

## Report revamp 2026-11-18 (product documentation)

Sources and change log in `docs/report-src/revamp-2026-11-18/README.md`. Follow-ups:

- **ADC sampling time:** decided 2026-11-18 to keep 181.5 cycles (R_AIN max 15 kOhm, about three times U6's output impedance); 601.5 cycles is named in Appendix `app:cur-adc` as the alternative.
- **Titles in the other session's chapters:** `09-oppgave-6.4.tex` and `10-oppgave-6.6.tex` still say "Task 6.4:" / "Task 6.6:", and 6.6 says "(Task 6.2: Current Consumption Analysis)"; the chapter is now "Current Consumption and Supply Capacity" (`sec:task62`). The current details 6.6 refers to (`sec:rs422-interface`, `sec:digital-power-supply`) moved to Appendix A, labels unchanged.
- **`\todo`s added:** intro photo of the assembled servo; AI chapter (other tools, LinMot setup, which chapters were AI-drafted, four team opinions, overall view); conclusion (calibration result, closed loop, below-20-cm behaviour, further limitations); 00c functional tests (calibration, LinMot output, closed loop references).
- **PC application:** no chapter yet; the product documentation needs one (calibration app, bring-up tool, simulator).

## Control system: Kalman predictor (2026-11-24)

Details in `docs/control-tuning-procedure.md` §7 and the firmware README (controller). For the Control System chapter:

- The controller is now Artem's two-state Kalman filter with the own motion as input (dead time 70 ms, K 1.08), projected to now; the target's speed is followed blindly only up to 30 mm/s (no overshoot when a target stops), deadbands and gain shaped to the sensor's output steps.
- **Performance targets revised (decided 2026-11-26; implemented in `pc-app/pid_metrics.py` and `pid_app.py`, described in `pc-app/README.md`):** all at 450-550 mm.
  - **P4 redefined** (old: mean |e| <= 8 mm, max <= 15 mm at 100 mm/s, rated by the setpoint ramp, which does not exercise the predictor and conflicts with stopping without overshoot). New, derived at the design stage (K = 1 by geometry, θ = 66.6 ms from the datasheet, SIMC Kp = 1/(2Kθ) ≈ 7.5 1/s) plus a margin: **P4a** steady lag <= 8 mm for a target at a constant 30 mm/s (derived 4 mm, ×2); **P4b** steady lag <= 25 mm at a constant 100 mm/s (derived 13 mm, ×2). Steady lag = mean error over the last 1 s of a 3 s constant-speed move, the same quantity as the derivation (the mean over the whole move would include the start). Derivation chain: P2 (below) sets the blind speed v_c = ε/t_b (ε 3 mm, t_b = θ + detection ≈ 0.1 s → 30 mm/s); lag at speed v = deadband + (v − v_ff)/(K·Kp). Physical bound for any controller: lag >= v·t_b − ε, so above ~30 mm/s a lag cannot be avoided without overshoot. Rated by a moving-target simulation of the firmware controller, with a hand test as a check; the ramp test stays as a setpoint-tracking check. Simulation (steady lag at 500 mm, model K 1.08): first 8.8 / 25.8 mm, a miss: the ×2 margin was used up by the error deadband (half a sensor step, 3.7 mm at 500 mm, +3.8 mm at 30 mm/s), the half gain for small errors (+1.5 / +5 mm), the speed deadband (+1.3 mm) and the sensor's steps and noise (+1.6 mm). Fix (2026-11-26): the half gain only while the target stands still (it exists against sharp corrections of sensor steps at a still target): 5.6 / 21.1 mm, hand-stop overshoot max 4.4 mm (P2 <= 5), standstill jitter unchanged; rig hand test pending. The model's K was 1.017 (step test of 2026-11-19); the rig's slope at 450-550 mm is 1.08, which the firmware uses: model regenerated with K 1.08 (data/model/2026-11-26). The limits do not depend on K (Kp from SIMC = 1/(2Kθ), so K·Kp = 1/(2θ)).
  - **P2 redefined: overshoot <= 5 mm, after a setpoint step and after a moving target stops** (old: <= 10 mm after a setpoint step, 20 % of the step, no derivation). Derived: blind speed 30 mm/s × blind time 0.13 s at the largest delay ≈ 4 mm, rounded up. Rig now: 0.5-0.7 mm after steps; simulation: max 3.4 mm after a target stop, none seen in hand tests.
  - **P5b speed jitter: <= 10 mm/s** (was 30): jitter is not acceptable; rig now 1.6 mm/s, none noticed in hand tests.
  - **P6 margins computed for the plain PID loop, full dead time** (not with the predictor taking the dead time out of the loop). P only, K 1.08: PM = 90° − K·Kp·θ. Kp 6: 65° at 66.6 ms, 52° at 103 ms (pass). Open point: the predictor's gain is 12 1/s for errors beyond 20 mm, where the same formula gives 41° / 14°; decide whether P6 rates the small-signal gain (3-6 1/s, around standstill) or the largest one.
  - Re-measure P1-P6 at 450-550 mm with a fixed target (the steps of 2026-11-24 were at 600 → 550 mm).
- **Sensor finding:** the GP2Y0A02's output holds a level until the distance changes by ~7 mm (450 mm), ~15 mm (700 mm), ~20 mm (850 mm), then jumps. This limits the accuracy far away (± half a step) and belongs in the sensor or limitations section.
- **Firmware bug found by the control work:** the Modbus register lookup stalled the 1 ms loop on large reads, so the controller skipped distance frames; fixed (direct lookup).
- **Hand tests over the range (2026-11-24, `pc-app/data/operate/2026-11-24`, sessions 14-43-49 at 350 mm, 14-40-34 at 700 mm, 14-41-59 and 14-46-13 at 1000 mm; target waved by hand, median 100 mm/s):** the slider is a delayed copy of the target: 190 ms at 350 mm, 250 ms at 700 mm, 290 ms at 1000 mm (70 ms of it the plant's dead time); RMS error 23 / 44 / 40 mm, 7 / 17 / 17 mm with the delay removed. Holding: -3 mm at 350 mm (the 3 mm deadband), -4 to +1 mm at 1000 mm while the reading flickers between levels 30 mm apart. Slow drift: ~5 mm behind at 13 mm/s (350 mm), ~25 mm behind at 30 mm/s (1000 mm, the speed feed-forward is off there: its deadband reaches the 30 mm/s cap; a cap or deadband scaled with the distance halves this lag in the simulation but doubles to triples the overshoot after a hand stop, since the noisier reading far away makes the filter notice a stop later — rejected for the no-overshoot policy). No overshoot when the target stops; a 0.3 s hand flick gets a full short move. The sensor drops out beyond 1150 mm; the slider stays inside its limits.
