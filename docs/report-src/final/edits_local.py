"""Review edits for the local chapter copies. Each edit: (file, old, new); old must occur exactly once."""
import os, sys

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sections")

EDITS = [
# ---- layout chapter
("09-oppgave-6.4.tex", r"""A second board was made to the same rules; it differs
in the position of the sensor connector (Section~\ref{sec:layout}).""",
 r"""Two boards were made to the same design, one for each node; they
differ only in the position of the sensor connector J3 (Section~\ref{sec:layout})."""),
("09-oppgave-6.4.tex", r"""\caption{Footprint of L1, first version (left) and corrected version (right), to scale. Dashed grey:
outline of the inductor.}""",
 r"""\caption{Footprint of L1 with the datasheet's \SI{13.5}{mm} taken as the pad centre distance (left,
wrong) and with the correct \SI{17.5}{mm} (right), to scale. Dashed grey: outline of the inductor.}"""),
("09-oppgave-6.4.tex", r"""\caption{Our board after placement, front edge at the top.""",
 r"""\caption{The control node's board after placement, front edge at the top."""),
("09-oppgave-6.4.tex", r"""\paragraph{Sensor connector.} The sensor cable reaches the board at its front edge, but on our board the
buck takes that edge and J3 sits \SI{48}{mm} from it (Figure~\ref{fig:lay-j3}a). On the second board J3
was moved to \SI{14}{mm} from the front (Figure~\ref{fig:lay-j3}b), so the second board is used on the
sensor node and ours on the control node, which does not use J3.""",
 r"""\paragraph{Sensor connector.} The sensor cable reaches the board at its front edge. On the control
node's board the buck converter takes that edge, and J3 sits \SI{48}{mm} from it
(Figure~\ref{fig:lay-j3}a); the control node does not use J3. On the sensor node's board J3 sits
\SI{14}{mm} from the front edge (Figure~\ref{fig:lay-j3}b)."""),
("09-oppgave-6.4.tex", r"""converter. (a) Our board. (b) The second board, with J3 at the front.}""",
 r"""converter. (a) Board of the control node. (b) Board of the sensor node, with J3 at the front.}"""),
# ---- assembly chapter
("10-oppgave-6.6.tex", r"""describes our board; the second board was built and tested the same way and passed all tests
(Appendix~\ref{app:asm-board2}).""",
 r"""gives the readings of the control node's board; the sensor node's board was built and tested the same
way and passed all tests (Appendix~\ref{app:asm-board2})."""),
("10-oppgave-6.6.tex", r"""The test passed on our board; on the
second board an open joint in the receive path was found later in the system test""",
 r"""The test passed on the control node's board; on
the sensor node's board an open solder joint in the receive path was found later in the system test"""),
# ---- communication chapter
("09b-firmware-communication.tex", r"""measured on the rig with the LinMot""",
 r"""measured on the assembled servo with the LinMot"""),
("09b-firmware-communication.tex", r"""\item \textbf{Receive}: the DMA writes every received byte""",
 r"""\item \textbf{Receive}: the DMA (direct memory access, a hardware unit that copies data without the
CPU) writes every received byte"""),
("09b-firmware-communication.tex", r"""Modbus is a master-slave protocol built on registers: the master""",
 r"""Modbus is a master-slave protocol built on registers, numbered 16-bit values: the master"""),
("09b-firmware-communication.tex", r"""\item \textbf{Functions}: 03 reads 1--125 consecutive registers, 06 writes one.""",
 r"""\item \textbf{Functions}: 03 reads 1--125 consecutive registers, 06 writes one, 16 writes several at
once (used for the calibration curve, all or nothing)."""),
("09b-firmware-communication.tex", r""" \todo{Function 16 (write several registers), added for the
calibration curve.}""", r""""""),
# ---- errors chapter
("09c-firmware-errors.tex", r"""distance outside 20--\SI{150}{cm}: not used, counted once per event""",
 r"""distance outside 180--\SI{1150}{mm}: not used, counted once per event"""),
("09c-firmware-errors.tex", r"""52 + \texttt{OP\_ID}""", r"""188 + \texttt{OP\_ID}"""),
("09c-firmware-errors.tex", r"""does not use a distance outside 20--\SI{150}{cm}, because""",
 r"""does not use a distance outside the valid range of the curve, 180--\SI{1150}{mm}, because"""),
# ---- AI chapter
("12-ai-workflow.tex", r"""the calibration application, and a bring-up tool for the
first moves of the LinMot.""",
 r"""the calibration application, the step-response and controller test applications
(Section~\ref{sec:pc-apps}), and a test tool for the first moves of the LinMot."""),
]


def main():
    bad = 0
    for f, old, new in EDITS:
        p = os.path.join(HERE, f)
        t = open(p, encoding="utf-8").read()
        n = t.count(old)
        if n != 1:
            print("FAIL", f, n, old[:60].replace("\n", " "))
            bad += 1
            continue
        open(p, "w", encoding="utf-8").write(t.replace(old, new))
    print("done, failures:", bad)


if __name__ == "__main__":
    main()
