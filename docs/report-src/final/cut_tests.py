import os
HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sections")


def cut(fname, start, end, insert):
    p = os.path.join(HERE, fname)
    t = open(p, encoding="utf-8").read()
    assert t.count(start) == 1, (fname, start)
    i = t.index(start)
    j = t.index(end, i) if end else len(t)
    t = t[:i] + insert + t[j:]
    open(p, "w", encoding="utf-8").write(t)


cut("10-oppgave-6.6.tex", r"\subsection{Supply Ripple}\label{sec:asm-ripple}", r"\subsection{The Assembled Boards}",
    "The supply ripple and the RS-422 interface of the assembled boards are tested in "
    "Section~\\ref{sec:hw-tests}.\n\n")
cut("09b-firmware-communication.tex", r"\subsection{Communication Test}\label{sec:fw-commtest}", None,
    "Both links are tested in Section~\\ref{sec:hw-comm}.\n")
cut("09b2-firmware-timers.tex", r"\subsection{Test}\label{sec:fw-timer-test}", None,
    "The output is tested in Section~\\ref{sec:fw-timer-test}.\n")
print("ok")
