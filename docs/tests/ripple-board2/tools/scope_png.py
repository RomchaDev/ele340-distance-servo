"""Save the oscilloscope screen as a PNG:  python scope_png.py out.png [--host NAME]

The scope sends its 800 x 480 screen as an IEEE 488.2 block (#<n><length><data>).
Host: --host NAME, or SCOPE_HOST, or the default in scope.py.
"""
import os
import socket
import sys

from scope import DEFAULT_HOST


def main(argv):
    host = os.environ.get("SCOPE_HOST", DEFAULT_HOST)
    if "--host" in argv:
        i = argv.index("--host")
        host = argv[i + 1]
        argv = argv[:i] + argv[i + 2:]
    out = argv[0] if argv else "scope.png"
    s = socket.create_connection((host, 5025), timeout=15)
    s.sendall(b":HARD:INKS OFF\n:DISP:DATA? PNG,COL\n")   # INKS OFF: black background as on screen
    buf = b""
    while len(buf) < 2:
        buf += s.recv(4096)
    if buf[:1] != b"#":
        sys.exit("unexpected reply: " + buf[:40].decode(errors="replace"))
    n = int(buf[1:2])
    while len(buf) < 2 + n:
        buf += s.recv(4096)
    size = int(buf[2:2 + n])
    data = buf[2 + n:]
    while len(data) < size:
        data += s.recv(65536)
    s.close()
    open(out, "wb").write(data[:size])
    print("wrote", out, size, "bytes")


if __name__ == "__main__":
    main(sys.argv[1:])
