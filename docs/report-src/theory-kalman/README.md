# Theory chapter: Kalman filter

Draft of the report's theory chapter (spec: one course topic, tied to our system at the end).
Written in the style of `../revamp-2026-11-18/main.tex` (uses `\reportfigure`, `\todo`, siunitx, booktabs).

## Files

- `sections/03-theory-kalman.tex` — the chapter (`\section{Theory: State Estimation with the Kalman Filter}`).
- `sections/references.tex` — IEEE numbered references used by the chapter (`\cite{tengesdal}` etc.).
- `figures/kalman-*.png` — figures, all made by us.
- `kalman_figures.py` — makes the figures and prints the numbers in Table "Stationary Kalman gain".
  It runs `firmware/host-tests/controllers_test.c --csv`, so the simulation figure uses the firmware's own code.

## Into Overleaf

1. Upload `sections/03-theory-kalman.tex` and `sections/references.tex` to `sections/`, and the four
   `figures/kalman-*.png` to `figures/`.
2. In `main.tex`, after the Specifications part:
   ```latex
   \clearpage
   \part{Theory}\label{part:theory}
   \input{sections/03-theory-kalman}
   ```
3. Before the appendices: `\clearpage\input{sections/references}` (or merge into one common list).
4. Fill the `\todo{}`s after the lab: delay samples from the step test, chosen V (register 64), rig results.

Numbers in the text come from `kalman_figures.py` and the host test; rerun both if
`kalman_filter.c` (noise table, delay) or the PI gains change.
