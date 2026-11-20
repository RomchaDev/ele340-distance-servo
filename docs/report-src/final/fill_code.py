"""Fill @@SRC:path:first:last@@ from the repository and rebuild listing bodies with real indentation."""
import os, re

REPO = r"C:/personal/ele340-distance-servo"
HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sections")


def src(path, a, b):
    lines = open(os.path.join(REPO, path), encoding="utf-8").read().split("\n")
    return "\n".join(lines[a - 1:b])


def fill_placeholders(fname):
    p = os.path.join(HERE, fname)
    t = open(p, encoding="utf-8").read()
    t = re.sub(r"@@SRC:([^:]+):(\d+):(\d+)@@", lambda m: src(m.group(1), int(m.group(2)), int(m.group(3))), t)
    open(p, "w", encoding="utf-8").write(t)


def set_body(fname, label, path, a, b, firstnumber=None):
    """Replace the body of the lstlisting with this label by source lines a..b."""
    p = os.path.join(HERE, fname)
    t = open(p, encoding="utf-8").read()
    i = t.index("label={%s}" % label)
    start = t.rindex(r"\begin{lstlisting}", 0, i)
    head_end = t.index("\n", i) + 1
    end = t.index(r"\end{lstlisting}", head_end)
    head = t[start:head_end]
    if firstnumber is not None:
        head = re.sub(r"firstnumber=\d+", "firstnumber=%d" % firstnumber, head)
    t = t[:start] + head + src(path, a, b) + "\n" + t[end:]
    open(p, "w", encoding="utf-8").write(t)


def replace(fname, old, new):
    p = os.path.join(HERE, fname)
    t = open(p, encoding="utf-8").read()
    assert t.count(old) == 1, (fname, old[:60])
    open(p, "w", encoding="utf-8").write(t.replace(old, new))


fill_placeholders("A5-firmware-details.tex")

# indentation of the existing listings
set_body("09a-firmware-architecture.tex", "lst:fw-op", "firmware/common/periodic/periodic_operation.h", 93, 103)
set_body("09a-firmware-architecture.tex", "lst:fw-sched", "firmware/common/periodic/scheduler.c", 7, 19)
set_body("09a-firmware-architecture.tex", "lst:fw-run", "firmware/common/periodic/scheduler.c", 21, 39)
set_body("09a-firmware-architecture.tex", "lst:fw-gpio-use", "firmware/control-node/periodic/operations_config.c", 59, 59)
set_body("09b2-firmware-timers.tex", "lst:fw-pwm-freq", "firmware/common/timer/pwm_out.c", 28, 38, 28)
set_body("09c-firmware-errors.tex", "lst:fw-estop", "firmware/control-node/estop.c", 12, 18, 12)

# architecture chapter text
replace("09a-firmware-architecture.tex",
        r""" Every public function returns a \texttt{Result} that tells how the call
went (Section~\ref{sec:fw-err-kinds}), so a function that cannot fail yet can report a failure later
without changing its callers.""", "")
p = os.path.join(HERE, "09a-firmware-architecture.tex")
t = open(p, encoding="utf-8").read()
i = t.index("Three rules keep the operations independent of each other:")
j = t.index(r"\end{itemize}", i) + len(r"\end{itemize}") + 1
t = t[:i] + t[j:].lstrip("\n")
open(p, "w", encoding="utf-8").write(t)
replace("09a-firmware-architecture.tex",
        r"""Writing the framework took little extra time, because an AI coding agent wrote most of the code
from our design (Section~\ref{sec:ai}).""",
        r"""For a project of this size, such a framework would once have cost more time than it saved. With an
AI coding agent writing the code from our design (Section~\ref{sec:ai}), the structured firmware took
hardly longer to write than a main loop with a few \texttt{if} statements, so its advantages came at
almost no extra time.""")
replace("09a-firmware-architecture.tex",
        r"""(\texttt{operations\_config.c}; \texttt{OP(id)} stands for \texttt{\&operations[id], id}).}""",
        r"""(\texttt{operations\_config.c}, line 59; \texttt{OP(id)} stands for \texttt{\&operations[id], id}).}""")

# references to the code appendix
replace("09b-firmware-communication.tex",
        r"""The interrupts only set flags; the protocols take them in the main loop.""",
        r"""The interrupts only set flags; the protocols take them in the main loop. The code is explained in
Appendix~\ref{app:fw-uart}.""")
replace("09b-firmware-communication.tex",
        r"""The operation of
each message type then takes the newest frame from its slot once.""",
        r"""The operation of
each message type then takes the newest frame from its slot once (code in Appendix~\ref{app:fw-stream}).""")
replace("09b-firmware-communication.tex",
        r"""so the PC reads a block of registers with one request""",
        r"""so the PC reads a block of registers with one request (code in Appendix~\ref{app:fw-modbus})""")
replace("11a-hardware-tests.tex",
        r"""\caption{Expected output of the timer test.""",
        r"""\caption{Expected output of the timer test (code in Appendix~\ref{app:fw-test-code}).""")
replace("11a-hardware-tests.tex",
        r"""node's USER button was pressed from the test value register (test 4). All four tests passed.""",
        r"""node's USER button was pressed from the test value register (test 4). All four tests passed; the test
code is in Appendix~\ref{app:fw-test-code}.""")
print("ok")
