# Final report pass (2026-11-19)

Overleaf is the master. Compile: 149 pages, 0 errors, 0 warnings, no overfull boxes, no undefined references.
Main text printed pp. 6-81 (title + contents = 5 pages before it), appendices pp. 82-148.

## New / rewritten chapters (full copies in sections/)
- 09b3-firmware-sensor.tex: "Distance Measurement" (sensor, analogue chain, no averaging, calibration, noise, limits).
- 09b4-firmware-linmot.tex: "LinMot Output" (drive settings, pulses, counter, zero/limits, modes, recorder).
- 09f-pc-apps.tex: "PC Applications" (new; input after 09d in main.tex).
- 14-control.tex: final control chapter (K e^-tau s / s, design tau 66.6 ms, SIMC A, margins, variants,
  design decisions, discrete PID, simulation, closed-loop results A/C/E).
- 13-conclusion.tex: measured results and limitations.
- Figures in figures/: sens-calibration, ctrl-step-sketch, ctrl-loop, ctrl-step-run, ctrl-step-overlay
  (scripts ctrl_sketch.py, ctrl_figs.py, ctrl_rig_figs.py), ctrl-bode, ctrl-sim, ctrl-rig-steps, ctrl-rig-ramps.

## Review edits
- Full copies: 09-oppgave-6.4, 10-oppgave-6.6 (board 1/2 -> control/sensor node's board), 09b (current register map,
  function 16, DMA/register explanations), 09c (188 + OP_ID, valid range 180-1150 mm), 12-ai-workflow.
- In place in Overleaf (no copy): 11-system-tests and A2 (board labels), A1 (title without task number, board labels,
  room number removed, "made our steps more careful" -> fact), 00c (sensor-node functions, functional-test refs),
  01-04 (Canvas/handed-out/task wording), 03-theory-kalman (dates, "rig", unbreakable path, register-clash todo),
  main.tex (09f input).

## Hardware Tests chapter (2026-11-19)
- New sections/11a-hardware-tests.tex (input before 11-system-tests): setup, timer test, communication (firmware
  test, RS-422 loopback, link between the nodes with signal-quality table), supply current, supply ripple (short).
- Moved out of: 09b2 (timer test), 09b (communication test), 10 (supply ripple, loopback), 11 (setup, communication,
  current, ripple; 11 now holds only the error paths).
- In place in Overleaf: A1 gets "Supply Ripple After Assembly" (short C8 story, C8 figure, bench ripple table);
  A2 gets the buck switch-node figure and points to both test chapters.

## Firmware code appendix (2026-11-19)
- A5-firmware-details.tex: new "Communication Code" (UART driver, stream receive/send, Modbus slave, register
  operation) and "Test Firmware" (timer test, communication test), each listing with its explanation above;
  filled from the sources by fill_code.py (@@SRC:path:first:last@@).
- 09a: Result sentence and "three rules" paragraph removed, AI argument rewritten; listing bodies re-read from the
  sources. 09b2, 09c listings likewise. 09b and 11a point to the appendix.
- main.tex (in Overleaf): lstset gets keepspaces=true, because columns=fullflexible collapsed the indentation.
