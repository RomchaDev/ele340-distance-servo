"""Build the replacements for the error-handling chapter in Overleaf (base64 JSON on stdout)."""
import base64
import json

F = "C:/personal/ele340-distance-servo/firmware/"


def src(path, a, z):
    lines = open(F + path, encoding="utf-8").read().replace("\r", "").split("\n")
    return "\n".join(lines[a - 1:z])


LISTINGS = [  # (unique begin line now, new begin line, file, first, last)
    (r"\begin{lstlisting}[caption={Distance timeout, counted once per timeout (\texttt{app\_handlers.c}).},label={lst:fw-timeout},firstnumber=103]",
     r"\begin{lstlisting}[caption={Distance timeout, counted once per timeout (\texttt{app\_handlers.c}).},label={lst:fw-timeout},firstnumber=113]",
     "control-node/app_handlers.c", 113, 121),
    (r"\begin{lstlisting}[caption={Range check and accelerometer status on the sensor node (\texttt{sensor\_operations.c}).},label={lst:fw-sensor-status},firstnumber=38]",
     None, "sensor-node/periodic/sensor_operations.c", 38, 49),
    (r"\begin{lstlisting}[firstnumber=51]", None, "sensor-node/periodic/sensor_operations.c", 51, 67),
    (r"\begin{lstlisting}[caption={Health check of the control node (\texttt{health.c}).},label={lst:fw-health},firstnumber=30]",
     None, "control-node/health.c", 30, 55),
    (r"\begin{lstlisting}[caption={E-stop state (\texttt{app\_handlers.c}).},label={lst:fw-estop-state},firstnumber=89]",
     r"\begin{lstlisting}[caption={E-stop state (\texttt{app\_handlers.c}).},label={lst:fw-estop-state},firstnumber=93]",
     "control-node/app_handlers.c", 93, 98),
]
listings = [[old, new or old, src(f, a, z)] for old, new, f, a, z in LISTINGS]

LINK_BLOCK = ("\\noindent\\begin{minipage}{\\linewidth}\n"
              "The sensor link counts as lost when no status frame has arrived for \\SI{150}{\\milli\\second}, "
              "three status periods. The sensor node keeps sending its status while the distance is out of range, "
              "so an out-of-range target does not look like a lost link.\n\n"
              "\\begin{lstlisting}[caption={Sensor link check (\\texttt{app\\_handlers.c}).},label={lst:fw-link},firstnumber=107]\n"
              + src("control-node/app_handlers.c", 107, 111) +
              "\n\\end{lstlisting}\n\\end{minipage}\n\n")

TEXT = [
    # intro: which two places, and that the health check is on the control node
    (r"""A single error is not yet a fault. Two places decide what is one (Figure~\ref{fig:fw-errors}): the controller stops the LinMot as soon as the distance is too old, and the health check writes all counters and states to the diagnostic registers and the two status LEDs every \SI{100}{\milli\second}. Only the emergency stop acts on its own, in an interrupt.""",
     r"""A single error is not yet a fault. Two places on the control node decide when errors become a fault (Figure~\ref{fig:fw-errors}). The controller decides on the distance: if it is too old, it stops the LinMot. The health check, which runs on the control node only, decides on everything else: every \SI{100}{\milli\second}, it reads all counters and states and shows them in the diagnostic registers and on the two status LEDs. Only the emergency stop acts on its own, in an interrupt."""),
    (r"""Grey arrows: counters and states that the health check reads every \SI{100}{\milli\second}. Orange arrows""",
     r"""Grey arrows: counters and states that the health check reads every \SI{100}{\milli\second}. Blue dashed arrow: the status frame that the sensor node sends over RS-422 every \SI{50}{\milli\second}. Orange arrows"""),
    # registers
    (r"""The counters have 16 bits and wrap, so the PC takes differences modulo 65536.""",
     r"""The counters have 16 bits and start again at 0 after 65535."""),
    (r"""PC link: receive error, wrong length or bad CRC; no reply \tabularnewline""",
     r"""PC link: receive error, wrong length or bad CRC; the request is dropped without a reply, and the PC times out \tabularnewline"""),
    (r"""distance outside 20--\SI{150}{\centi\metre}, counted once per event \tabularnewline""",
     r"""distance outside 20--\SI{150}{\centi\metre}: not sent, counted once per event \tabularnewline"""),
    (r"""distance older than \SI{100}{\milli\second}: speed 0, counted once per timeout \tabularnewline""",
     r"""no distance for \SI{100}{\milli\second} (link failure or out of range): speed 0, counted once per timeout \tabularnewline"""),
    # distance timeout: why, and the new cause
    (r"""\texttt{HandleDistance} stores the time of every valid distance frame, and the controller checks the age of this distance on every run.""",
     r"""The controller computes the speed from the distance. With an old distance, it would keep driving the LinMot towards a position that may no longer be right, so a missing distance stops the LinMot. \texttt{HandleDistance} stores the time of every valid distance frame, and the controller checks the age of this distance on every run."""),
    (r"""the controller commands speed 0, which the LinMot output ramps down like any other speed change. Since""",
     r"""the controller commands speed 0, which the LinMot output ramps down like any other speed change. The distance goes missing when the link to the sensor node fails, and also when the target is out of range, because the sensor node then sends no distance (Section~\ref{sec:fw-err-sensor}). Since"""),
    # sensor node status
    (r"""The bits show the current state, and the counters show how often something happened.""",
     r"""The bits show the current state, and the counters show how often something happened. Bit 15 is not part of the status byte: the control node sets it itself when no status frame has arrived for \SI{150}{\milli\second} (Section~\ref{sec:fw-err-health})."""),
    (r"""0 & \raggedright distance out of range (outside 20--\SI{150}{\centi\metre}) or sensor disconnected \tabularnewline""",
     r"""0 & \raggedright distance out of range (outside 20--\SI{150}{\centi\metre}) or sensor disconnected; the distance is then not sent \tabularnewline"""),
    (r"""15 & \raggedright sensor link lost: no distance for \SI{100}{\milli\second}; set by the health check, bits 0--7 are then cleared, because they would be stale \tabularnewline""",
     r"""15 & \raggedright sensor link lost: no status frame for \SI{150}{\milli\second}; set by the health check of the control node, not sent by the sensor node; bits 0--7 are then cleared, because they would be stale \tabularnewline"""),
    (r"""Each dropout counts once, so a bad contact gives many events and a target leaving the range only one.""",
     r"""Each dropout counts once, so a bad contact gives many events and a target leaving the range only one. An out-of-range distance is not sent, because a clamped value would drive the controller with a wrong position. The operation returns \texttt{RES\_NO\_DATA} instead, which is not an error, and the control node stops on its distance timeout (Section~\ref{sec:fw-err-timeout})."""),
]

INSERT_BEFORE = "\\noindent\\begin{minipage}{\\linewidth}\nThe PC counts as connected"
payload = {"listings": listings, "text": TEXT, "insertBefore": INSERT_BEFORE, "insert": LINK_BLOCK}
print(base64.b64encode(json.dumps(payload).encode()).decode())
