"""Save the scope screen as PNG:  python scope_png.py out.png"""
import socket
import sys

s = socket.create_connection(("e468-e-2ch.ux.uis.no", 5025), timeout=10)
s.sendall(b":HARD:INKS OFF\n:DISP:DATA? PNG,COL\n")
buf = b""
while len(buf) < 2 or buf[:1] != b"#":
    buf += s.recv(4096)
n = int(buf[1:2])
while len(buf) < 2 + n:
    buf += s.recv(4096)
size = int(buf[2:2 + n])
data = buf[2 + n:]
while len(data) < size:
    data += s.recv(65536)
open(sys.argv[1], "wb").write(data[:size])
s.close()
print("wrote", sys.argv[1], size, "bytes")
