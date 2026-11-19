# Ripple test of the second GRSN board – instructions for Claude

You own this test. The people at the bench only move probes when you ask. Repeat on the **second board**
the ripple series Roman measured on his board (22.10.2026, report Task 6.6, section "Supply Ripple"),
with the same method, compare, and put the results into the report appendix.

Read first: `README.md` in this folder (what the people see), and the oscilloscope skill
`ele340-oscilloscope` if it is installed. Everything needed is also in this folder:
`tools/scope.py` (SCPI commands), `tools/scope_png.py` (screenshot), `tools/ripple_measure.py` (numbers).
Run the tools from `tools/`. Scope host: `e468-e-2ch.ux.uis.no` (port 5025, university network only);
check with `python scope.py "*IDN?"` (expect `KEYSIGHT TECHNOLOGIES,MSO-X 3012T,...`).

## How to work with the people

- One request per step: what to connect, where, nothing else. Then wait. If you have an ask/question
  tool with buttons, offer **Done** and **Problem**; otherwise ask them to reply "done".
- Arm and read the scope only after "Done". Look at every screenshot yourself (read the PNG) before you
  judge; never report a number you did not read from the scope.
- Keep messages short. They are not electronics specialists; say *what to do*, not why.
- Ask before changing anything they may have set on purpose at the front panel.

## Setup (step 0 – ask the people to do this, then check it)

- Board alone. **JMP1 on pins 2–3** (middle pin + the pin away from the square pad). On this board pin 3
  carries J1's +, unlike Roman's board where the jumper sits on 1–2.
- 24 V into J1 (+ on the square pad), current limit 50 mA. Expected supply current about 12–13 mA
  (Roman's board: 12.53 mA at 24 V). Ask them to read it from the supply display. Above 30 mA or the
  supply in current limit: stop, power off, report (see "Stop conditions").
- Channel 2 tip **TP1** (V5), clip **TG2**. It stays there for the whole test.
- Both probes ×10.

## Test points: function first, pins second

Roman's series measured each rail against the ground pin next to its load, and a "floor" (tip and clip
on the same ground pin) at each of those ground pins. **TG1 and TG2 are swapped in position on this
board:** here TG2 is next to the buck and TG1 is on the digital side (`board2-testpoints.png`). Map by
function:

| # | Function | Roman's board (tip / clip) | This board (tip / clip) | Reference screenshot |
|---|---|---|---|---|
| 1 | floor next to the buck | TG1 / TG1 | **TG2 / TG2** | `ref/roman-1-floor-near-buck.png` |
| 2 | V5, channel 2 | TP1 / TG1 | **TP1 / TG2** | `ref/roman-2-V5.png` |
| 3 | floor, digital side | TG2 / TG2 | **TG1 / TG1** | `ref/roman-3-floor-digital.png` |
| 4 | V3.3_D | TP2 / TG2 | **TP2 / TG1** | `ref/roman-4-V3.3D.png` |
| 5 | floor, analog side | TP16 / TP16 | TP16 / TP16 | `ref/roman-5-floor-analog.png` |
| 6 | V3.3_A | TP10 / TP16 | TP10 / TP16 | `ref/roman-6-V3.3A.png` |
| 7 | VBIAS | TP11 / TP16 | TP11 / TP16 | `ref/roman-7-VBIAS.png` |

Order of requests (the clip moves as rarely as possible): step 1 = captures 1 and 2 (same connection),
then 3, 4, 5, 6, 7.

## Scope settings (Roman's, keep them identical)

```
:CHAN1:PROB 10  :CHAN2:PROB 10
:CHAN1:COUP DC  :CHAN2:COUP DC  :CHAN1:BWL 0  :CHAN2:BWL 0      full bandwidth, no 20 MHz limit
:CHAN2:SCAL 0.02  :CHAN2:OFFS 5.012                              V5 at 20 mV/div
:TIM:SCAL 1e-6  :TIM:REF CENT  :TIM:POS 0  :ACQ:TYPE NORM
:TRIG:MODE EDGE  :TRIG:EDGE:SOUR CHAN2  :TRIG:EDGE:SLOP POS  :TRIG:SWE AUTO
```
For each channel-1 point: first `:CHAN1:SCAL 1`, read `:MEAS:VAV? CHAN1`, then `:CHAN1:SCAL 0.01` and
`:CHAN1:OFFS <that value>` (0 for the floors). Trigger level on channel 2 about 5 mV above V5's mean
(`:TRIG:EDGE:LEV <v>,CHAN2`); if the picture is not stable, trigger on channel 1 instead. Check that
`:CHAN1:PROB?` and `:CHAN2:PROB?` say 10 (pitfall: a ×10 probe read as ×1 gives a tenth of the voltage).

## Measuring one point

1. `python ripple_measure.py --n 5 --cursors` → JSON with `ch1_dc`, `ch1_band`, `ch1_pkpk`, `ch2_*`,
   `fsw_hz`. For capture 2 (V5) use the `ch2_*` values.
2. `python scope_png.py ../results/board2-<#>-<name>.png` (names as in the reference files, e.g.
   `board2-4-V3.3D.png`).
3. Read the PNG and the reference screenshot side by side. Compare **shape** (flat band + two narrow spikes
   per switching period, locked to the spikes on V5) and **numbers**.

**Note on "band".** Roman placed the Y cursors by eye around the repeating band, ignoring the spikes.
`ripple_measure.py` uses the 5–95 % spread of the samples, which lands close to that but not exactly.
That is why a ±2 mV difference in band is not a difference. Pk-Pk includes every spike and varies a lot
between acquisitions (Roman's single readings: 23–29 mV); use the median of 5.

## Roman's results (the comparison)

24 V into J1, board alone, after the C8 fix. Band from cursors, Pk-Pk single reading incl. spikes,
DC from the scope.

| # | Function | DC level | Band | Pk-Pk | Other |
|---|---|---|---|---|---|
| 1 | floor next to the buck | 0 V | 6.75 mV | 29 mV | |
| 2 | V5 | 4.971 V | 10.5 mV (at 20 mV/div) | – | f_sw 531.9 kHz |
| 3 | floor, digital side | 0 V | 6.75 mV | 24 mV | |
| 4 | V3.3_D | 3.288 V | 5.25 mV | 23 mV | |
| 5 | floor, analog side | 0 V | 6.75 mV | 23 mV | |
| 6 | V3.3_A | 3.298 V | 6.50 mV | 23 mV | |
| 7 | VBIAS | 1.648 V | 5.25 mV | 26 mV | |

Interpretation from Roman's board: the 3.3 V and 1.65 V rails show **no ripple above their local floor**
(band equal to or below the floor at their own ground pin). V5 has a band about 4 mV above the floor
(calculated output ripple ≈ 2 mV). The spikes appear on the floors as well, so they are mostly probe
pickup from the fast edges, not voltage on the rails.

## Judging

For every point decide **same**, **different but justifiable**, or **fail**.

| Check | Same as Roman | Noticeably different (still fine) | Fail – stop |
|---|---|---|---|
| Rail band vs its own floor (4, 6, 7) | ≤ floor + 2 mV | floor + 2 … + 10 mV | > floor + 10 mV |
| Floor band (1, 3, 5) | 6.75 ± 3 mV | outside that | – |
| V5 band (2) | 6 … 16 mV | 16 … 50 mV, or below 6 | > 50 mV (1 % of 5 V) |
| Pk-Pk incl. spikes | Roman ± 10 mV | outside that | – |
| f_sw | 500 … 560 kHz | 400 … 500 or 560 … 600 kHz | outside 400–600 kHz (LM22670 datasheet, p. 5) |
| DC (scope, ±3 % accuracy) | within 3 % of Roman's | – | V5 outside 4.80–5.20 V, V3.3_x outside 3.20–3.40 V, VBIAS outside 1.60–1.70 V |
| Shape | flat band, spikes locked to the switching edges | different spike size or shape | any periodic signal **not** locked to the switching spikes (see `ref/fault-example-oscillation.png`: Roman's board oscillated at 427 kHz with C8 = 10 nF instead of 10 µF) |

Before calling anything "different" or "fail", rule out the measurement (Roman hit all of these):
1. Ask them to re-seat the ground clip and repeat. A loose or broken probe ground gave 30–43 mV at a
   wandering 130–190 kHz on Roman's board.
2. For a floor that looks too large or has a triangle shape: ask them to unplug channel 2's clip, measure
   again. Two probe grounds on different ground pins form a loop that carries the buck's return current
   (Roman saw a 25 mV triangle this way).
3. Check `:CHAN1:PROB?`, `:CHAN1:BWL?`, `:CHAN1:COUP?`.

## Stop conditions

Supply current above 30 mA or in current limit, a fail in the table that survives the checks above, or
anything that smells or heats: ask them to switch the supply off, save what you have, and write the
message to Roman (below, verdict FAIL). Do not suggest soldering changes yourself.

## At the end

1. `results/results.md`: setup (date, who was there, supply current), and a table with all 7 points:
   pins, DC, band, Pk-Pk, f_sw, Roman's values, verdict. Screenshots in `results/`.
2. Put the scope back to live (`:TRIG:SWE AUTO`, `:RUN`).
3. **Put the results into the report** (see below), with the people's help for the Overleaf access.
4. **Message to Roman only if the verdict is DIFFERENT or FAIL** (see below). If everything is the same,
   no message.

### Results into the report appendix

Overleaf project, file `sections/A1-assembly-records.tex`, subsection `Second Board`
(`\label{app:asm-board2}`). Add, below what is already there:

```latex
\paragraph{Supply ripple.} Measured as in Section~\ref{sec:asm-ripple}: board alone, \SI{24}{V} into J1.
On this board TG2 is the ground pin next to the buck and TG1 the one on the digital side, so the ground
clips differ from Table~\ref{tab:asm-ripple} for the same rails.

\begin{table}[H]
\centering
\small
\begin{tabular}{@{}lllrr@{}}
\toprule
Rail & Probe tip & Ground clip & Band [mV] & Floor [mV] \\
\midrule
V5 & TP1 & TG2 & <band 2> & <floor 1> \\
V3.3\_D & TP2 & TG1 & <band 4> & <floor 3> \\
V3.3\_A & TP10 & TP16 & <band 6> & <floor 5> \\
VBIAS & TP11 & TP16 & <band 7> & <floor 5> \\
\bottomrule
\end{tabular}
\caption{Ripple on the supply rails of the second board, board alone, \SI{24}{V} into J1. Columns as in
Table~\ref{tab:asm-ripple}.}
\label{tab:asm-ripple-board2}
\end{table}
```

- Band and floor with two decimals in mV, as in Roman's table.
- One sentence after the table: whether the result matches Roman's board (all 3.3 V and 1.65 V rails at
  their floor, V5 a few mV above), and the switching frequency in kHz.
- Screenshots: upload the 7 PNGs to the Overleaf folder `figures/` with the prefix `asm-b2-`
  (e.g. `asm-b2-4-V3.3D.png`) and add one figure with the 4 rail captures as (a)–(d) and a caption in
  the style of `fig:asm-ripple` in `sections/10-oppgave-6.6.tex`: what is shown, which channel is
  which colour, V/div and time/div.
- Recompile and check that the log shows no errors. Do not change anything else in the report.

### Message to Roman (DIFFERENT or FAIL only)

Write it in a code block and ask the people to send it to Roman unchanged. Keep it short:

```
Ripple test, second GRSN board – <date>, <names>. Verdict: DIFFERENT (justifiable) | FAIL
Setup: board alone, 24 V into J1, JMP1 2-3, supply current <x> mA. Method as AGENT.md.
Differences:
- <point>: <value> vs Roman's <value>. Likely: <reason>. Checked: <what you ruled out>.
Full table: results/results.md (in the test folder). Appendix updated: yes/no.
```

Likely, harmless reasons for a difference, to consider in that message:
- the board's layout differs from Roman's: ground pins sit in other places relative to the buck, so the
  floors (and the spikes they pick up) differ;
- probe and clip placement, ground lead length, a second probe's ground loop;
- slightly different load or buck operating point (the buck runs in discontinuous mode at this light
  load, so its ripple depends on the load current).

Reasons that are **not** harmless and must be named if they fit: a wrong capacitor value (Roman's C8
was 10 nF instead of 10 µF and made V3.3_D oscillate; check C4, C5, C10, C13 for V5, C8 and C9 for
V3.3_D, C11 and C12 for V3.3_A), a bad solder joint on a regulator, an unstable regulator.
