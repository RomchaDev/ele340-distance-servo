# Report notes

Things to do in the report (Overleaf) that are easy to forget. Remove an item once it is done.

The report was brought up to date with the delivered system on 2026-12-14: firmware chapters (09a-09d,
A5), sensor, LinMot and PC application chapters (09b3, 09b4, 09f), control chapter (14, 00d, new
appendix A6 "Control Design Details", fixes in 03), test chapters (11a hardware tests H1-H4, 11 system
tests S1-S5 and final tests F1-F7, A2 "Test Records"), system design (00c), introduction and conclusion.
It compiles with 0 errors and 0 warnings (195 pages). Overleaf is the master; a snapshot of the uploaded
`main.tex` and `sections/` is in `docs/report-src/final-2026-12-14/`.

On 2026-12-14 (evening) the supervisor's comments on the 19 November draft were applied to the whole
report, following the writing guidelines in `docs/ele340-report-writing-guidelines.zip` (skill, README
and the commented PDF; share it with the team). Main changes: a summary before the contents, a reference
list with `\cite[location]{key}` everywhere, prose instead of run-in headings and bullet notes, table
captions above tables, American spelling, one name per thing (PC application, LinMot drive / linear
motor, movable platform, stop button SW1), new identifier prefixes (placement rules PL1-PL8, design
rules DR1-DR3, hardware tests HT1-HT4, system tests ST1-ST5, final tests FT1-FT7), schematic crops as
PNG, a new block diagram and function overview with the real 24 V wiring, a new subsection on the two
board layouts and a new appendix "Footprint Corrections". A snapshot is in
`docs/report-src/final-2026-12-14-review/` (with the figure scripts in `figure-scripts/`). It compiles with
0 errors and 0 warnings, 214 pages; the main text ends with the references on page 119.

## Final tests 2026-12-15 (fill in)

The Final Tests subsection (`sec:sys-final`, `11-system-tests.tex`, uploaded 2026-12-15) has eight series in
the order they run: FT1 recalibration on the scale lines, FT2 plant identification at five distances, FT3
controller tuning at three distances (one longtable `tab:sys-ft3`, three sections with the start-value
justification each), FT4 final comparison (`tab:sys-ft4`), FT5 errors while running (filled from 14.12;
one open case: control node reset held 5 s), FT6 reading against the scale (`tab:sys-ruler`), FT7 holding
against the scale, FT8 long run. Plan and commands: `docs/tests/system/plan-calibration-delay.md`.
After the tests:

- **Each FT series:** fill the `\todo{}` cells and the analysis, change `\planned{}` to `\passed{}` /
  `\failed{}`, set "Performed by" if someone else ran it.
- **FT3/FT4 tables:** fill from `docs/tests/system/logs/series-<date>.jsonl`; recompute P4 and P6 from the
  plant model with K and tau of FT2 at each line (`control_model.Model`), not the 70 ms default.
- **FT5 close target:** reported as "out of reach", not "too close" (fold-back); verdict says so. Decide
  whether the report keeps that as a known limit (no firmware change planned).
- **Control chapter:** Table `tab:ctrl-demo` has `\todo{final settings from FT3 / results of FT4}`; the
  conclusion and summary numbers (rise 0.14 s, lag 6.1/18.2 mm, 5.1/12.4 mm in hand tests) must follow FT4.
- **Conclusion and summary:** the accuracy sentences end in `\todo{result of FT2}` / `\todo{Add the measured
  accuracy ...}`: fill from FT6 (and FT7).
- **Test overview** (`tab:sys-series`, 11a): set the FT rows' result column.
- **A2 logs table** (`tab:sys-logs`): the FT row is `\todo{paths of the final logs}`.
- **Errors window:** `fig:sys-f5-errors` (FT5) is the rig screenshot of 14.12; `fig:pc-errors` in the PC
  chapter is still the simulator one, which can stay.
- **Simulation wording removed:** P4 and P6 are "computed from the plant model" everywhere (00d, 14-control
  `sec:ctrl-model`, summary, conclusion, A6); A6's table of simulated SIMC responses was dropped, the margin
  table stays. The A6 Stage 4 sentence on speed caps 20/45 mm/s is gone; only cap 30 on the rig remains.
- **Hardware tests** (HT1-HT4) and the TP stage readings / ripple photos (A1) are in the report and need
  nothing from the lab.

## Waiting for photos and the second board

- **Introduction:** `\todo` for a photo of the assembled servo (both nodes, LinMot, sensor, target).
- **"The Assembled Boards"** (`10-oppgave-6.6.tex`): empty placeholder `fig:asm-photos`; photos of both
  boards, top and bottom.
- **Appendix "RS-422 Loopback Test"** (`tab:asm-rs422`): the second board's two results.
- **Appendix "Second Board"** (`A1-assembly-records.tex`): the second board's stage readings.
- **Ripple of the second board:** test kit in `docs/tests/ripple-board2/`; afterwards check the testers'
  appendix addition (`tab:asm-ripple-board2`) and add one sentence in the Supply Ripple section.

## Other open `\todo`s

- **AI chapter** (`12-ai-workflow.tex`): the list of sections written without AI (the supervisor asked
  for full transparency), other tools, four team opinions, overall view.
- **Kalman theory** (`03-theory-kalman2.tex`): the noise values are dated to the calibration of
  2026-11-17, inferred from the file name `calibration-20261117-combined.json`; confirm.

## Facts worth checking before delivery

- The firmware README marks it as unconfirmed that position indexing uses the 1.0 m/s speed set; the
  LinMot chapter states 1.0 m/s.
- The Compare screenshot (`fig:pc-compare`) is from the simulator, which gives the low-pass controller a
  rise of 0.53 s where the rig measured 0.21 s; the caption points to the rig values. A rig screenshot
  after F4 would remove the mismatch.
- "Quantised output stage inside the sensor" (13.4 Output Steps) is our reading of the constant 20 mV
  steps; the datasheet does not confirm it, and the text says so.
- Residual delay 7.5 ms = Ts/2 + 2.5 ms drive lag (from `pid_metrics.py`) and "about 30 ms to detect a
  stop" (blind time 0.1 s) are inferred, not measured directly.

- **MAX3084 citations** (pp. 2, 3, 8): no datasheet in `docs/datasheets`, so the pages are unverified.
- **PM0214 citation** (02-oppgave-5-1, SysTick reload "Sec. 4.5.2"): from memory, not checked against
  the PDF.
- **Recorder readout:** 09b4 now says about 1000 samples/s (one 24-sample window is 253 bytes, about
  22 ms at 115200 baud); the firmware README still says 1500.

- **Settled 2026-12-14:** the LinMot drive runs from the same 24 V supply as the nodes (the supervisor's
  statement stands). Board 2 is a separate layout by Artem; its files are not in the repository (the
  `hardware/ELE340_project_Ivan` folder is an unrouted draft), and the report names no author. The
  accelerometer variant does not matter: LSM303DLHC and LSM303AGR have the same accelerometer address and
  registers, so 09d names both. The PC application now calls SW1 "Stop button SW1 pressed". Dates and
  settings in the platform-test screenshots are left as they are.

- **2026-12-14, recalibrated (FT1, `docs/tests/system/results-2026-12-14.md`):** the calibration now runs near first (reference on the 30 cm line, the platform does 30 → 9.5 cm, then each round one step farther), and the round alignment runs in two passes (shared voltage band, then the overlap in distance this finds). Report impacts: the calibration procedure text (order of rounds, where the reference is, why), the alignment description, the curve figure and its numbers (5.8 mm rms, 183-1150 mm), the near-end observation (the amplifier clips at 2.42 V below 175 mm, no fold-back seen down to 95 mm), the FT1 results. Screenshots in `docs/images/final-tests/`.
- **2026-12-14, curve positioned on ruler readings:** the chain-aligned curve was 30-35 mm short at 900-1050 mm. The final curve positions each calibration round on still readings taken with the target on a drawn line (step runs and far-end check, 248-1050 mm); error at those readings 6 mm rms, 14 mm max. For the report: the calibration method becomes "sweep for the shape, ruler readings for the position", and the far-end limitation (round 3 inconsistent by up to 40 mm, cause open) belongs in the sensor results. Details in `docs/tests/system/results-2026-12-14.md`.
- **2026-12-14, drive check fixed on the rig:** a sharp target motion stopped the flagship with "Drive not
  following" although the drive followed: a target moving away as fast as the platform also leaves the
  error unchanged. The check now runs once per run, on a move that starts within 1 s of the start
  (`DRIVE_START_MS`), so it needs the still target of a fresh start. Verified on the rig: after a flash
  without re-homing, Start with the target 100 mm off the setpoint stopped within about 1 s with LD10
  steady red; after re-homing, sharp moves away and back no longer stopped the servo. Report 09c and 14
  updated (Overleaf upload pending). Goes into FT5's first row.

## Open decisions

- **`Core_Start` result ignored:** `main()` does not act on the `Result` that `Operations_Init` returns;
  the errors chapter says so. If changed, update 09c and `docs/error-handling.md`.
- **Distance fold-back below 15 cm:** the conclusion's limitations say a very close target can read as a
  farther one; `docs/distance-fold-back.md` lists the possible safety nets.

## Overleaf housekeeping

Files no longer used by `main.tex` (do not delete without Roman; history keeps them):
- `sections/fw-layers.png` (wrong folder; the figure is `figures/fw-layers.png`).
- `sections/09e-firmware-commtest.tex` (it also defines the label `sec:fw-commtest`, which now lives in
  11a; including 09e again would clash).
- `sections/03-theory-kalman.tex`, `07-oppgave-6.1.tex`, `08-oppgave-6.2.tex`, `08b-oppgave-6.2-current.tex`,
  `08c-oppgave-6.3schematic_section.tex`, `09b-oppgave-6.4-footprints.tex` (content moved to 05, 09 and
  appendix "Footprint Corrections").
- Schematic PDF crops replaced by PNGs: `sch_buck.pdf`, `sch_ldo_ref.pdf`, `sch_interfaces.pdf`,
  `sch_button_da15.pdf`, `sch_analog.pdf`; and `figures/kf-cycle.png` (replaced by `ctrl-kf-cycle.png`).
- Figures no longer referenced by the control chapter: `ctrl-bode.png`, `ctrl-sim.png`,
  `ctrl-rig-steps.png`, `ctrl-rig-ramps.png`.
- The 8 accidental root duplicates of 2026-12-15 (same names as files in `sections/`) were deleted on
  2026-12-15; only `main.tex` is left in the root.
- Table 35 (series overview) is a full page that cannot break, so about a third of the page before it stays
  empty. Acceptable; a longtable would remove the gap if it matters.

## Report sources

- `docs/report-src/` keeps figure scripts and sources that are not only in Overleaf; Overleaf stays the
  master. Control figures: `docs/report-src/control/` (`demo_figs.py`, `sens_steps_figs.py`).
- Background for the control chapter: `docs/control-tuning-procedure.md` (§8 comparison chain, §8.8
  demonstration controllers), `pc-app/data/model/2026-11-26/control-model.md`.
- Background for errors and communication: `docs/error-handling.md`, `docs/communication.md`.

## 2026-12-15 flagship follow-up after the hand run (FT8 stopped at 7 min)
- FT3/FT4 (Measure, setpoint steps with a still target): flagship best at all three lines, nearly all targets met.
- The hand run then showed two issues Measure does not test: (1) after a sharp hand stop the platform goes ~10 mm past
  and returns in ~0.4 s (the hand itself recoils ~45 mm; sigma_a sets how fast the speed estimate drops); (2) small
  0.2-1.8 mm corrections ~40/min at rest, because the reading flips between two sensor steps (2 x deadband apart).
- Fixes: deadband hysteresis for a still target in pid.c (start past a full step, stop inside half a step); sigma_a
  chosen from a hand-stop comparison (300/600/150). Then FT4 flagship and FT8 rerun.
- Roman's decision: only the flagship gets these tests and adjustments. The other two stay as measured in FT3/FT4
  (before the hysteresis); the report says so. The hysteresis is in the shared PID code, so it also acts in the other
  two controllers now, but they are not re-measured.

