"""Send SCPI commands to the lab oscilloscope (Keysight InfiniiVision) over its socket port 5025.

    python scope.py "*IDN?" ":CHAN1:SCAL 1" ":MEAS:FREQ? CHAN1"

Commands run in order. A command whose first word ends in "?" is a query and its reply is printed.
At the end the scope's error queue is read, so a mistyped command shows up as an error.
Host: --host NAME, or the environment variable SCOPE_HOST, or the default below.
"""
import os
import socket
import sys

DEFAULT_HOST = "e468-e-2ch.ux.uis.no"     # group e's scope; see SKILL.md for how to find yours
TIMEOUT_S = 5


def main(argv):
    host = os.environ.get("SCOPE_HOST", DEFAULT_HOST)
    if len(argv) >= 2 and argv[0] == "--host":
        host, argv = argv[1], argv[2:]
    try:
        s = socket.create_connection((host, 5025), timeout=TIMEOUT_S)
    except OSError as e:
        sys.exit(f"cannot reach {host}:5025 ({e}). On the university network? Right host name?")
    f = s.makefile("rb")
    for cmd in argv:
        s.sendall((cmd + "\n").encode())
        if cmd.split()[0].endswith("?"):
            try:
                print(cmd, "->", f.readline().decode().strip())
            except socket.timeout:
                # Typical cause: a measurement in Normal trigger mode with no trigger, so the scope
                # waits for an acquisition. The query stays queued on the scope; later commands on a
                # new connection still work.
                print(cmd, "-> no reply within", TIMEOUT_S, "s (waiting for a trigger?)")
                s.close()
                return 1
    s.sendall(b":SYST:ERR?\n")
    print("error queue ->", f.readline().decode().strip())
    s.close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
