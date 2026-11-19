# Report revamp 2026-11-18

First draft for the professor, "product documentation" direction. Overleaf is the master; this folder
keeps the sources that changed. Compile after the revamp: 0 errors, 0 warnings, no undefined
references, 156 pages.

## Files here

| File | What |
|---|---|
| `main.tex` | new part structure (full copy) |
| `sections/00-innledning.tex` | Introduction rewritten: product, ELE340_GRSN parts and functions, report structure (full) |
| `sections/07-oppgave-6.1.tex` | "Board Development Process" (full) |
| `sections/08-oppgave-6.2.tex` | "Current Consumption and Supply Capacity", short main chapter (full) |
| `sections/09d-firmware-cubemx.tex` | sampling-time sentence fixed (full) |
| `sections/A0-current-details.tex` | new appendix: all current details + U6/ADC note (full) |
| `sections/A3-platform-tests.tex` | new appendix wrapper around tasks 5.1-5.3 (full) |
| `sections/12-ai-workflow.tex` | new: Use of AI in the Development (full) |
| `sections/13-conclusion.tex` | new: Conclusion with capabilities and limitations (full) |
| `fw_layers.py`, `fw_operations.py`, `fw-layers.png/svg`, `fw-operations.png/svg` | Figures 53 and 55, regenerated (in `docs/report-src/revamp-2026-11-18/` of the main checkout) |

In-place edits in Overleaf without a full copy here (exact text below): `09a`, `00c`, `01`-`04`, `06`.

## New structure

Introduction (product + board) / I Specifications / II Hardware (6.1, 6.2, 6.4, 6.6) / III Firmware /
IV System Tests / V Discussion (AI, Conclusion) / Appendices A Current details, B Assembly records,
C System test records, D Development platform tests (tasks 5.1-5.3).

## In-place edits

- `09a-firmware-architecture.tex`
  - above Listing 20 (`lst:fw-op`): C++ virtual method / derived class comparison replaced by: "The field
    `processor` points to the function that does the work of the operation's type. The scheduler runs every
    operation the same way, by calling `op->processor(op)`, so it needs no knowledge of the types, and the
    processor reads the type's own fields from the union `data`."
  - before Figure `fig:fw-ops`: added that a control-node period is how often the operation runs, frames
    arrive every 10 ms, the receiving operations run every 1 ms, so a frame waits at most 1 ms.
  - caption of `fig:fw-ops`: added the same, plus "the sensor itself updates its output every 28-48 ms".
  - "Fit to This Project": the "At the start we thought ..." paragraph shortened to the product argument with
    a reference to `sec:ai`; "At the end of the project we consider ..." -> "The architecture proved itself
    during development ...".
- `00c-systemdesign.tex`: "(presumably X13, to be confirmed)" -> "X13"; "Functional tests" now says where
  each test is described (refs to 6.6, system tests, timer test; `\todo` for calibration, LinMot output,
  closed loop); "Emergency-stop response time" -> "Emergency-stop response".
- `01`, `02`, `03`, `04`, `06`: headings one level down (`\section` -> `\subsection`, `\subsection` ->
  `\subsubsection`), so they sit under appendix D; `06` title "Conclusion" -> "Summary of the Platform Tests".
- `09d`: "We set the longest sampling time, 181.5 cycles" was wrong (601.5 exists) -> "the second-longest",
  with a reference to the new appendix note; "the course's signal budget" -> "the project's signal budget".
- Figures: `figures/fw-layers.png` ("status check" -> "sensor status check"), `figures/fw-operations.png`
  (Sensor link box "checks for received frames", note box explaining the control-node periods).

## Compression pass (2026-11-18, evening)

Goal: main text well under 100 pages, leaving room for the sensor, LinMot, control and PC-app chapters.
Result: 121 pages in total (was 156); main text printed pages 5-54 (was 6-90), appendices 55-120.
0 errors, 0 warnings, no undefined references.

| Chapter | Before | After | What changed |
|---|---|---|---|
| Contents | 5 pp | 3-4 pp | `\setcounter{tocdepth}{2}` in main.tex |
| Introduction (`00-innledning`) | 6 pp | 1 p | product overview + report structure; board parts moved to the board chapter |
| System Design (`00c`) | | -1 p | "Power architecture" and "Microcontroller selection" cut (board chapter / one sentence) |
| Board (`05-grsn-board`, new; replaces `07` and `08`) | 4 pp + intro part | 4.5 pp | per part: function + typ/max current; current-tree figure first; one table of rail currents and regulator limits; capacitors in one paragraph; KiCad schematic crops instead of the hand-drawn draft crops |
| Board Design and Layout (`09-oppgave-6.4`, no longer inputs `08c`/`09b-...footprints`) | 12 pp | 5 pp | stages in one paragraph; schematic choices; footprint table + the two corrections; rules as short lists; full schematic and own symbols to Appendix A (`A0a-schematic`); dropped figures: stage groups, ground-via path, RS-422 lengths, caliper photo, L1 datasheet crop |
| Assembly (`10-oppgave-6.6`) | 10 pp | 4 pp | stage results as table + 5 bullets; C8 fault kept with its figure; ripple table kept, ripple figure dropped; loopback in one paragraph, wiring figure moved to Appendix C (`A1`) |
| Firmware architecture (`09a`) | 7.5 pp | 5 pp | SOLID list and pros/cons merged; core and GPIO-type listings dropped |
| Communication (`09b-firmware-communication`) | 13 pp | 6 pp | UART/stream/Modbus/test listings replaced by prose; timing table merged with its notes; `\todo` for function 16 and the new registers |
| Timer output (`09b2`) | 6 pp | 3 pp | one listing; start/stop/preload as prose; frequency screenshot dropped |
| Errors (`09c`) | 8 pp | 4 pp | listings except the e-stop interrupt replaced by prose |

Unused in Overleaf now (not deleted): `07-oppgave-6.1.tex`, `08-oppgave-6.2.tex`, `08c-oppgave-6.3schematic_section.tex`,
`09b-oppgave-6.4-footprints.tex`; figures button, rs422-interface-blue, distance-sensor, analog-power-supply,
cur-u1/u2-schematic, grsn-full-schematic, cur-regulator-utilisation, lay-stage-groups, lay-gnd-via, lay-rs422-lengths,
lay-fp-caliper, lay-fp-l1-datasheet, asm-plan-stage8, asm-stages-board, asm-ripple, rs422-loopback-path, fw-timer-test-freq.
In-place edits not copied here: `00c` (two subsections cut, one sentence added), `A1` (loopback wiring figure added).

## Restored after review (same evening)

- `10-oppgave-6.6`: paragraph "Buck converter at light load" (efficiency at 10/24 V, discontinuous-mode boundary
  ΔI_L/2 ≈ 24 mA, switch-node ringing, 5.39 V dropout); why the floor is measured per ground pin; REF2033 ripple
  rejection (~45 dB) for V3.3_A; C4 ripple estimate (≈ 2 mV).
- `09a`: SOLID list, shortened (four principles, one line each).
- `09b-firmware-communication`: one sentence on exception replies, pointing to the new appendix
  `A5-firmware-details.tex` (Appendix E, "Modbus Exception Replies": reply format, codes 01-03, when each is sent,
  no reply to broken requests). `main.tex` inputs it after A2.
Result: 123 pages, 0 errors, 0 warnings.
