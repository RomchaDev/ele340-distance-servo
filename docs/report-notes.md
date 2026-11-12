# Report notes

Things to do in the firmware part of the report (Overleaf) that are easy to forget. Remove an item once it is done.

## References to add

- **Timer Output (section 14), intro:** "the clock of the filter MAX7407 (TIM4, PD12), a fixed 5 kHz" (now 4 kHz, see "No averaging" below). Add a reference to the Sensor Node subsection that derives it (100 × the filter corner frequency) once that subsection exists.
- **Microcontroller Configuration, Timers and ADC:** the ADC paragraph refers to the whole Sensor Node section (`
ef{sec:fw-sensor}`) for the sample buffer. Point it to the subsection on the ADC buffer once it exists.
- **Timer Output (14.1), Choice of mode, sensor node bullet:** says the ADC samples have to come at the filter clock frequency, with `\ref{sec:fw-sensor}` to the whole Sensor Node section. Point it to the subsection that explains why, once it exists.

- **Task 6.6 (`10-oppgave-6.6.tex`), intro:** "The full function test of the board is described in the system integration chapter." Replace with `\ref` to that chapter once it exists.
- **Task 6.6, RS-422 Loopback Test (`sec:asm-rs422`), last paragraph:** "We therefore measure it with the oscilloscope in the system integration test, on the real link." Point it to that subsection once it exists. The measurements to do there (differential swing, rise/fall time against ADM3488 Table 4 p. 5, DI→RO delay, on the receiving board's TP3/TP4): `ele340-distance-servo-extras/docs-hardware/GRSN_test_plan_RS422_loopback.md`, Part A.
- **Task 6.6, Supply Ripple, Result paragraph:** "we repeat the same measurements at full load in the system integration test." Point it to the full-load ripple subsection once it exists.

## Open decisions

- **`Core_Start` result ignored (kept for now, may change):** `main()` does not act on the `Result` that `Operations_Init` returns; the errors chapter says so. Option: on an error, light an LED and/or keep the LinMot disabled. If changed, update the sentence in 09c ("Errors at start-up are returned to `Core_Start`...") and `docs/error-handling.md` ("Not reported").

- **Sensor calibration (firmware and PC app done 2026-10-30, report partly):** `docs/sensor-calibration.md`. The sensor-control communication in the report is updated (09b: voltage message, line load, timing, `fw-stream-frame`; 09c: range check on the control node, register 9 bit 0 and 14, listings, `fw-errors`; 09a: `fw-operations`). Still to write: the calibration itself (Sensor Node chapter: voltage measurement, curve, PC app, noise; 09c's range paragraph already refers to `sec:fw-sensor` for the curve).

- **No averaging, 40 Hz filter (firmware, PC app and docs done 2026-11-12, report not):** the sensor node sends one ADC sample every 10 ms; MAX7407 corner 40 Hz (TIM4 4 kHz) as in the lectures. Report changes:
  - Sensor Node chapter, the reason not to average (Roman wants it stated): the GP2Y0A02YK0F updates every 28-48 ms, and its own noise (±20 mV, Sharp FAQ in lecture 10-28 p. 1: ±10 mm at 20 cm to ±50-60 mm at 150 cm) changes only with its output, so all ADC samples between two updates carry the same error. Averaging them removes only ADC noise (LSB 0.73 mV) and adds delay: a 20 ms mean shows a new sensor value fully only 20-40 ms after it appears. The 40 Hz corner damps about 60 dB from 48 Hz, so mains hum and everything above half the 100 Hz send rate is gone before sampling; each new sensor value reaches the control node within 10 ms. Noise across sensor updates is left to the controller's filter.
  - 09b: voltage message every 10 ms: messages table 100 frames/s, 800 B/s, total 320 frames/s and 3,380 B/s, 29 %; reading may stop for 256 / 3380 ≈ 76 ms; any "20 ms" for the voltage in the text and timing table.
  - 09c: "converts every voltage frame (20 ms)" becomes 10 ms.
  - 09a: `fw-operations` re-rendered (`docs/report-src/fw-operations.png`: "Distance, 10 ms", "ADC sample, voltage"); upload.
  - 09d ADC paragraph: TIM4 at 4 kHz, next trigger 250 µs later (not 200 µs at 5 kHz), DMA writes into one variable (circular) instead of a buffer, DMA interrupts off.
  - Timer Output (14): filter clock 4 kHz instead of 5 kHz, wherever stated or calculated; hardware chapters that give the MAX7407 corner as 50 Hz, if any.
  - Open: `PID_PERIOD_MS` is 5 ms (TODO), so the PID sees each distance twice; set it to 10 ms or run it on each new value when the control is designed.

- **Distance fold-back below 15 cm:** paused until the sensor is measured; the distance message is decided (the sensor node sends every voltage, the control node converts it) ("Measure first" in `docs/distance-fold-back.md`: LT1789 clipping, calibration sweep with the LinMot, noise, update timing). Then decide which safety net to implement and whether the near side can extend the range; the report gets a paragraph with the spacer as solution and the others as alternatives considered.

## Waiting for measurements

- **Task 6.6, stage 8 buck paragraph (discontinuous mode, `10-oppgave-6.6.tex`):** currently argued from the calculation (ΔI_L/2 ≈ 24 mA at 10 V = board load) and Artur's remark about ringing before turn-on; no capture of our own in the report. Rewrite once the switch node is scoped at 24 V, board alone and full system (procedure in `ele340-distance-servo-extras/docs-hardware/GRSN_test_notes_2026-10-22.md`, section 5, "To do: measure the buck's conduction mode"): add the screenshots as a figure, state the measured duty cycle against the CCM value (≈ 22 % at 24 V), and also update the Supply Ripple "Result" paragraph.
- **Task 6.6, "The Assembled Boards" (`10-oppgave-6.6.tex`, end of the chapter):** `\todo` and an empty framed placeholder (`fig:asm-photos`). Fill in photos of both assembled boards, top and bottom, once the second board is soldered.
- **Task 6.6, appendix "RS-422 Loopback Test" (`app:asm-rs422`, Table `tab:asm-rs422`):** the chapter says the test passed on both boards. Fill in the second board's two results (normal loopback, pairs swapped); `\todo{result}` marks the cells.
- **Task 6.6, appendix "Second Board" (`A1-assembly-records.tex`):** `\todo` for the second board's stage readings (filled plan or a table like the first board's).

- **Error handling (15.4, Limitations):** update once the raw ADC value of a disconnected sensor and of a target beyond 150 cm are measured.

- **LinMot position and limits (firmware done, report not):** `linmot.c` now counts the pulses in hardware (TIM2 clocked by TIM3 via ITR2) and brakes before soft limits (v = sqrt(2 a d)). Goes into the LinMot Output chapter; the MCU configuration chapter (pins/timers) then needs TIM2 too. Report frozen until the system is assembled.

- **Firmware changes of 2026-10-30 outside the sensor link, not in the report yet** (report frozen except the sensor-control communication):
  - 09b PC link: Modbus function 16 (write several registers): the functions table, the `Modbus_Poll` listings (length check now per function, `length_ok`, the function 16 branch) and the sentence "a length other than 8 bytes". Register table `tab:fw-regs`: registers 19-51 (voltage, sample counter, LinMot position, calibration target, stroke, curve), missed deadlines now 52 + `OP_ID`; timing table item (4) "All 30 registers".
  - Modes: command 3 = calibrate, state 3 = calibrating, running needs a stored curve (`set_mode` in `app_handlers.c`); 09a listing of `HandleStartStopButton` (now `set_mode`) and the operation-list line numbers; the new operations (stroke, calibration target and curve registers; calibration) are not in `fw-operations`.
  - 09c: errors around calibration (PC link lost during calibration stops it; a curve written while not stopped is refused; no curve: running refused) are in `docs/error-handling.md` only.
  - 09d: TIM2 as the LinMot pulse counter (set up in `linmot.c`, not CubeMX); the last flash page reserved for the curve (linker script).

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
