# Report revamp brief (2026-11-18) — for the report session

Roman (project leader, ELE340 distance servo, UiS) wants a review-ready first draft of the Overleaf report
tonight; the professor (Kristian Thorsen) takes first drafts tomorrow for feedback. Roman reviews your
result in about 30-60 minutes. Work autonomously; collect open questions instead of stopping.

Read first: skill `ele340-report-writing` and `ele340-working-guide`; memory files in
`C:\Users\roman\.claude\projects\C--personal-ele340-distance-servo\memory\` (report-sentence-style,
report-no-change-history, report-notes); `docs/report-notes.md` (open report items).

## Strategic direction (from the professor, most important)
The report is **product documentation**: it describes the final product (the distance servo), the tests that
show it works, its limitations and capabilities, and justifies the design decisions. It may touch the
development process of the product, but **not our education** (no "as students we learned", no course-task
framing in the main text). Reassess every chapter from this point of view.

## Feedback to apply (Roman's notes, verbatim where possible)
1. Figure 53: rename "status check" to "sensor status check".
2. Text above Listing 20: it explains something by comparing it to a virtual C++ method. Remove that
   comparison — the reader won't know what a virtual C++ method is. Explain in plain terms if needed.
3. Figure 55, the "1 ms" period: make clear what that 1 ms is. The professor was confused because the actual
   sensor reading happens much less often (the sensor updates every 28-48 ms, the sensor node sends a voltage
   frame every 10 ms; 1 ms is how often the control node's operation checks for received frames).
4. Current analysis (task 6.2, `sections/08-oppgave-6.2.tex`, ~49 kB), professor's feedback:
   - Present the overview -> the figure we had -> put all details in the appendix and refer to it. We have too
     much detail to read through in the main text; don't spend many pages on it.
   - For each component, only an overall description of its function in the main text, e.g. for RS-422 that it
     needs supply voltage and termination. Could be even broader: just our figure, then the basis for the
     estimates (section 11.1.12), everything else in the appendix.
   - 11.1.5: the function part can move to the introduction chapter where we present what we made ("function"
     belongs there). The circuit divided by components stays in the main report; the current goes to the
     appendix.
   - Missing: how much current the amplifier (U6, LT1789) can deliver to the ADC. The ADC setup depends on it,
     and how often the sampling capacitor is charged/discharged depends on the sample rate. STM32 datasheets
     don't give the current at different frequencies, but they give the maximum external input resistance
     R_AIN for error-free sampling (STM32F303xB/xC datasheet, Table 67, "max R_AIN"). Add to the appendix that
     this current exists and how our setup relates to it (ADC3 on PB1, 12 bit, sampling time 181.5 cycles at
     72 MHz, one conversion per TIM4 edge at 4 kHz; the report's 09d chapter describes the ADC setup; the 6.2
     chapter already estimates the average current from the 5 pF sampling capacitor at 4 kHz: R_eq = 50 MOhm,
     <= 66 nA). We don't need the fastest rate, but explain it in the appendix.
5. AI: add a few pages on our workflow for this project: how we used AI (Claude Code for firmware, PC app,
   tests and simulator, report writing and figures, driving the lab oscilloscope over SCPI, LinMot setup,
   datasheet analysis), and pros/cons. Write a solid draft; mark places that need the team's own opinions
   with \todo{...}.
6. Tasks 5.1-5.3 (sections 02-oppgave-5-1, 03-oppgave-5-2, 04-oppgave-5-3 and the related conclusion
   06-konklusjon) are not part of the real product: move them to the appendix.
7. General pass for the product-documentation direction (see above), chapter by chapter: reorder, trim
   course-task framing, move detail to appendices, keep each chapter justifying the product's design.

## Do not touch (another session is editing them in parallel)
`sections/10-oppgave-6.6.tex` (assembly/soldering), `sections/A1-assembly-records.tex`,
`sections/09-oppgave-6.4.tex` (layout) and their figures. If a move needs a reference into them, only change
your own files. Before writing any file, re-read its current Overleaf content (the other session or Roman may
have changed it) and apply targeted edits, never a stale full overwrite.

## Report facts
- Overleaf project: https://www.overleaf.com/project/6a9937e157995e7ae3cd8f67 (open in Roman's Chrome via the
  Claude-in-Chrome tools). `main.tex` + `sections/*.tex` + `figures/`. Parts: Specifications (00a-00c),
  Test Report (01-testoppsett, 02-04 tasks 5.1-5.3, 06-konklusjon, 07 task 6.1, 08 task 6.2, 09 task 6.4,
  10 task 6.6, 11-system-tests), Firmware (09a architecture, 09b communication, 09b2 timers, 09b3 sensor
  [placeholder], 09b4 LinMot [placeholder], 09c errors, 09d CubeMX), Appendix (A1 assembly records,
  A2 system test records). Last compile 2026-11-17: 0 errors, 0 warnings, 149 pages.
- 2026-11-17 I added `11-system-tests.tex` and `A2-system-test-records.tex` (sources in
  `docs/report-src/system-tests/`) and fixed the comm/timing values (10 ms voltage frames, 40 Hz filter /
  4 kHz clock, 29 % line load).

## Working with Overleaf (tested 2026-11-17)
- Reading: `mcp__claude-in-chrome__javascript_tool` returns only ~1.5 kB. To read whole files, open the file
  (click its tree item `[role="treeitem"]` by aria-label), get the text from
  `document.querySelector('.cm-content').cmView.view.state.doc.toString()`, put it into a fixed full-screen
  `<article>` element and read it with `mcp__claude-in-chrome__get_page_text` (returns the article's text).
  Loops over many files take >45 s: start them as an async function storing results in `window`, then poll.
- Do NOT use fetch() to localhost from the Overleaf page: Chrome's Local Network Access prompt blocks it; that
  is a browser permission the user must grant, so don't.
- Writing: open the file, compute changes against the live doc, `view.dispatch({changes:[{from,to,insert}]})`
  in one transaction; pass long LaTeX as base64 JSON (backslashes!). Match old strings with whitespace-tolerant
  regexes and require exactly one match.
- New files / figures: select a file inside the target folder in the tree, click the Upload button
  (`button` whose aria-label contains "upload"), find the file input with `mcp__claude-in-chrome__find`,
  then `mcp__claude-in-chrome__file_upload` with local paths; existing names ask "Overwrite" (confirm).
- Compile: Recompile button; check the log pane (Errors 0, Warnings 0) and the raw log for undefined
  references. The Chrome window is small; ask Roman to check the PDF layout visually.
- Keep local copies of every file you change in `docs/report-src/revamp-2026-11-18/` (repo), so nothing lives
  only in the scratchpad.

## Deliverable
A compiled report with all items above applied, then a short list for Roman: what changed per chapter, what
moved where, and open questions (team opinions for the AI section, anything you were unsure about). Do not
commit to git; report files are in Overleaf.
