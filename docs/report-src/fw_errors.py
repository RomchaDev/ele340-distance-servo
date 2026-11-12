"""Error sources, the health check and the outputs.
Grey = read by the health check every 100 ms, blue = RS-422 frame from the sensor node, orange = acts at once."""
import os
import sys

sys.path.insert(0, r"C:\Users\roman\.claude\skills\ele340-report-writing\scripts")
from blockstyle import new, box, solid, legend, INK, RD, GR, G, OR, BL  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
s = new(1500, 1090)
BODY = "#222222"


def act(x1, y1, x2, y2):
    s.arrow(x1, y1, x2, y2, 3.4, OR, None, 16)


legend(s, 20, 34, [("box", GR, "sensor node"), ("box", RD, "control node"), ("box", INK, "output")])
solid(s, 20, 72, 72, 72, G)
s.txt(82, 79, "read every 100 ms", 22, "start", BODY)
s.arrow(330, 72, 382, 72, 3.0, BL, "9,6", 14)
s.txt(392, 79, "RS-422 frame", 22, "start", BODY)
act(590, 72, 642, 72)
s.txt(652, 79, "acts at once", 22, "start", BODY)

# sources
box(s, 20, 120, 560, 180, "Sensor node", [
    "accelerometer read fails: counter",
    "10 fails in a row: bit 1",
    "init failed: bit 2"], GR, lh=36)
srcs = [("Distance conversion", "out of range: bit 0, counter"),
        ("RS-422 stream", "receive errors, lost frames"),
        ("Modbus slave", "corrupt requests from the PC"),
        ("Scheduler", "failed runs, missed deadlines")]
for i, (t, l) in enumerate(srcs):
    box(s, 20, 330 + i * 120, 560, 100, t, [l], RD, ty=36, lh=34)
box(s, 20, 820, 560, 100, "Controller", ["no distance for 100 ms"], RD, ty=36)
box(s, 20, 950, 560, 100, "E-stop interrupt", ["SW1 pressed"], RD, ty=36)

# health check
box(s, 720, 120, 320, 670, "Health check", [
    "control node only,", "every 100 ms, last",
    "operation of a pass", "", "sensor link lost:", "no status frame",
    "for 150 ms", "", "PC connected: request", "within the last 1 s"], RD, bullets=False, lh=36)

# outputs
X = 1110
box(s, X, 120, 370, 290, "Registers, to the PC", [], INK)
for i, (n, t) in enumerate([("5", "servo state"), ("9", "sensor state"), ("10-16", "error counters"),
                            ("52 +", "missed deadlines,"), ("", "one per operation")]):
    yy = 120 + 40 + 42 + i * 38
    s.txt(X + 22, yy, n, 24, "start", BODY)
    s.txt(X + 110, yy, t, 24, "start", BODY)
box(s, X, 440, 370, 160, "LEDs", ["LD6 green: sensor", "LD4 blue: PC"], INK, bullets=False, lh=38)
box(s, X, 820, 370, 230, "LinMot", ["controller: speed 0,", "ramped down", "", "e-stop: pulses off"], INK,
    bullets=False, lh=36)

# into the health check: the status frame over RS-422, the rest read in place
s.arrow(580, 210, 718, 210, 3.0, BL, "9,6", 14)
s.txt(650, 197, "status", 22, "middle", BL)
s.txt(650, 239, "every 50 ms", 22, "middle", BL)
for i in range(4):
    solid(s, 580, 380 + i * 120, 718, 380 + i * 120, G)
s.line(580, 845, 780, 845, 2.6, G)
solid(s, 780, 845, 780, 792, G)
s.txt(800, 835, "distance timeouts", 22, "start", G)
# out of the health check
solid(s, 1040, 265, 1108, 265, G)
solid(s, 1040, 520, 1108, 520, G)
# immediate actions
act(580, 895, 1108, 895)
act(580, 1000, 1108, 1000)

s.save(os.path.join(HERE, "fw-errors.svg"))
