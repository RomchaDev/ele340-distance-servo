import os
p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sections", "12-ai-workflow.tex")
t = open(p, encoding="utf-8").read()
E = [
(r"""The main tool was Claude Code (Anthropic), an AI coding agent that runs on the developer's PC,
reads and edits the files of the project repository, runs programs and scripts, and can operate a web
browser.""", r"""The main tool was Claude Code (Opus 5.5) from Anthropic."""),
(r"""\paragraph{Firmware.} We designed""", r"""\paragraph{Firmware and software.} We designed"""),
(r"""coding time grew only a little (Section~\ref{sec:fw-eval}).""",
 r"""coding time grew only a little (Section~\ref{sec:fw-eval}). The PC applications for tuning,
calibration and the final product were written in the same way."""),
(r"""\paragraph{PC application, simulator and tests.} The Python programs on the PC were written the same
way: the Modbus link to the control node, the calibration application, the step-response and controller test applications
(Section~\ref{sec:pc-apps}), and a test tool for the first moves of the LinMot. Together with the calibration application, the AI wrote a simulator of the
control node, the LinMot and the Sharp sensor, which models the sensor curve and noise, the clipping
of the amplifier, the \SI{10}{ms} voltage frames and the PC timeout, and an automatic test that runs a
whole calibration against the simulator. This let us test the calibration before the system was
assembled.

""", ""),
(r""" \todo{Confirm how the LinMot setup was done and who did it.}""", ""),
(r"""reviewed every section, rewrote what was unclear, and checked every number against its source.""",
 r"""reviewed every section, rewrote what was unclear, and checked every number against its source. In most
cases the AI could not provide wording that was clear enough and suited the nature of the project, so
many manual adjustments were made, and the sections drafted by the AI usually went through at least three
rounds of human feedback."""),
(r"""such as a module with its test build, a
simulator or a series of oscilloscope measurements,""",
 r"""such as a module with its test build or a
series of oscilloscope measurements,"""),
(r"""or used
labels that are ambiguous on their own, such as ``status check'' in a figure.""",
 r"""or used
labels that are ambiguous on their own."""),
(r"""\subsection{Disadvantages and Risks}""", r"""\subsection{Disadvantages and Limitations}"""),
]
for a, b in E:
    assert t.count(a) == 1, a[:60]
    t = t.replace(a, b)
open(p, "w", encoding="utf-8").write(t)
print("ok")
