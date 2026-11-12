"""Send SCPI commands to the InfiniiVision scope over its socket port 5025.
    python scope.py "*IDN?" ":CHAN1:SCAL 1" ...   (a command ending in ? prints the reply)"""
import socket
import sys

HOST = "e468-e-2ch.ux.uis.no"
s = socket.create_connection((HOST, 5025), timeout=5)
f = s.makefile("rb")
for cmd in sys.argv[1:]:
    s.sendall((cmd + "\n").encode())
    if cmd.split()[0].endswith("?"):
        print(cmd, "->", f.readline().decode().strip())
s.sendall(b":SYST:ERR?\n")
print("error queue ->", f.readline().decode().strip())
s.close()
