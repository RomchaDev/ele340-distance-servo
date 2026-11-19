import os
p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sections", "09b-firmware-communication.tex")
t = open(p, encoding="utf-8").read()
start = t.index(r"\begin{table}[H]" + "\n" + r"\centering" + "\n" + r"\caption{Modbus register map")
end_marker = r"curve registers, missed deadlines from 52.}"
end = t.index(end_marker) + len(end_marker)
new = r"""\begin{table}[H]
\centering
\caption{Modbus register map of the control node. R = read only, R/W = read and write. 16-bit values,
signed values in two's complement; a float takes two registers, high word first.}
\label{tab:fw-regs}
\begin{tabularx}{\linewidth}{l l l >{\raggedright\arraybackslash}X}
\toprule
Address & Register & Access & Values \\ \midrule
0 & setpoint [mm] & R/W & 300--1000 \\
1 & command & R/W & 0 stop, 1 run, 3 calibrate, 4 open-loop test (Section~\ref{sec:fw-linmot-modes}) \\
3, 4 & distance, deviation [mm] & R & deviation = distance $-$ setpoint \\
5 & servo state & R & 0 stopped, 1 running, 2 e-stop, 3 calibrating, 4 open loop \\
6--8 & acceleration $x$, $y$, $z$ [mg] & R & newest value \\
9--16 & diagnostics & R & sensor state and error counters (Section~\ref{sec:fw-errors}) \\
17, 18 & test command, test value & R/W, R & communication test \\
19--21 & voltage [\SI{0.1}{mV}], frame counter, LinMot position [\SI{0.1}{mm}] & R & \\
22, 23 & calibration target [\SI{0.1}{mm}], stroke [mm] & R/W & Sections~\ref{sec:fw-sensor-cal}, \ref{sec:fw-linmot-zero} \\
24--51 & calibration curve & R/W & number of coefficients, input, offset, scale, 11 coefficients (floats) \\
52--59 & controller gains & R/W & $K_p$, $T_i$, $T_d$, $T_f$ (floats, Section~\ref{sec:ctrl-impl}) \\
62, 63 & test speed, speed command [mm/s] & R/W, R & Section~\ref{sec:fw-linmot-modes} \\
64--187 & recorder & R/W, R & control, count, event time, index, window of 24 samples (Section~\ref{sec:fw-linmot-rec}) \\
188 + & missed deadlines & R & one counter per operation \\
\bottomrule
\end{tabularx}
\end{table}"""
t = t[:start] + new + t[end:]
open(p, "w", encoding="utf-8").write(t)
print("ok")
