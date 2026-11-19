"""Overfull-box fixes; prints the edits as JSON for the Overleaf editor too."""
import json, os
HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sections")
EDITS = [
("09b-firmware-communication.tex", r"""\begin{tabularx}{\linewidth}{l l l >{\raggedright\arraybackslash}X}
\toprule
Address & Register & Access & Values \\ \midrule
0 & setpoint [mm]""",
 r"""\begin{tabularx}{\linewidth}{l >{\raggedright\arraybackslash}p{0.33\linewidth} l >{\raggedright\arraybackslash}X}
\toprule
Address & Register & Access & Values \\ \midrule
0 & setpoint [mm]"""),
("14-control.tex", r"""The model is not linear in $\tau$, so $Q$ is minimised iteratively (trust-region method of
\texttt{scipy.optimize.curve\_fit}): from a starting point, each iteration replaces the model by its
linear approximation around the current parameters,
$y(t;\boldsymbol\beta + \boldsymbol\Delta) \approx y(t;\boldsymbol\beta) + \mathbf{J}\boldsymbol\Delta$,
where $\mathbf{J}$ holds""",
 r"""The model is not linear in $\tau$, so $Q$ is minimised iteratively, with the trust-region method of
the SciPy function \texttt{curve\_fit}. From a starting point, each iteration replaces the model by its
linear approximation around the current parameters,
\[
y(t;\boldsymbol\beta + \boldsymbol\Delta) \approx y(t;\boldsymbol\beta) + \mathbf{J}\boldsymbol\Delta,
\]
where $\mathbf{J}$ holds"""),
("14-control.tex", r"""\label{tab:ctrl-variants}
\begin{tabular}{l l r r r r r r r r}
\toprule
& Setting & $K_p$ [s$^{-1}$] & $T_i$ [s] & $T_d$ [ms] & $\omega_c$ [rad/s] & PM & GM & DM [ms] & PM 72/103 ms \\ \midrule""",
 r"""\label{tab:ctrl-variants}
\footnotesize
\setlength{\tabcolsep}{3.5pt}
\begin{tabular}{l l r r r r r r r r}
\toprule
& Setting & $K_p$ [s$^{-1}$] & $T_i$ [s] & $T_d$ [ms] & $\omega_c$ [rad/s] & PM & GM & DM [ms] & PM at 72/103 ms \\ \midrule"""),
("14-control.tex", r"""\label{tab:ctrl-results}
\begin{tabular}{l l l l}
\toprule""",
 r"""\label{tab:ctrl-results}
\begin{tabular}{l >{\raggedright}p{0.33\linewidth} >{\raggedright}p{0.27\linewidth} >{\raggedright\arraybackslash}p{0.22\linewidth}}
\toprule"""),
]
for f, a, b in EDITS:
    p = os.path.join(HERE, f); t = open(p, encoding="utf-8").read()
    assert t.count(a) == 1, (f, a[:50]); open(p, "w", encoding="utf-8").write(t.replace(a, b))
json.dump(EDITS, open(os.path.join(os.path.dirname(HERE), "edits_fix1.json"), "w", encoding="utf-8"))
print("ok")
