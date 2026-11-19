"""Periodic operations of both nodes and the data flow between them.
Red arrow = the operation writes the state or drives an output, navy = reads or exchanges."""
import os
import sys

sys.path.insert(0, r"C:\Users\roman\.claude\skills\ele340-report-writing\scripts")
from blockstyle import new, box, solid, legend, INK, RD, GR, G, BODY  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
s = new(1500, 1160)

legend(s, 20, 34, [("box", GR, "sensor node"), ("box", RD, "control node"), ("box", INK, "application state"),
                   ("box", G, "external device"), ("dashbox", RD, "not periodic")])

# sensor node
box(s, 20, 80, 360, 460, "Sensor node", [], GR, ty=38)
for i, (t, l) in enumerate([("Distance, 10 ms", "ADC sample, voltage"), ("Acceleration, 5 ms", "I2C read"),
                            ("Sensor status, 50 ms", "flags, counters")]):
    box(s, 42, 145 + i * 120, 320, 105, t, [l], GR, center=True, ty=38, lh=33)
s.txt(200, 522, "each sends its own message", 21, "middle", G)


# what the control node periods mean
s.rect(20, 600, 360, 310, 2.0, G, "8,6", "#ffffff")
for i, t in enumerate(["Control node periods:", "how often the control", "node runs an operation.", "Sensor link and Sensor",
                       "frames run every 1 ms to", "check for a new frame;", "a voltage frame arrives", "every 10 ms."]):
    s.txt(200, 645 + i * 34, t, 22, "middle", G, "bold" if i == 0 else "normal")

# control node: operations in run order
X, W = 720, 400
box(s, 440, 80, 700, 1055, "Control node", [], RD, ty=38)


def op(y, h, title, lines, count=None, dash=None):
    box(s, X, y, W, h, title, lines, RD, dash, center=True, ty=36, lh=33)
    if count:
        s.txt(X + W - 14, y + 28, count, 20, "end", G)


op(120, 95, "Sensor link, 1 ms", ["checks for received frames"])
op(255, 125, "Sensor frames", ["voltage, acceleration: 1 ms", "status: 50 ms"], "3 ops")
op(396, 95, "PC link, 1 ms", ["Modbus slave"])
op(507, 125, "PC writes", ["setpoint: 5 ms", "command, controller: 10 ms"], "3 ops")
op(648, 95, "Controllers, 5 ms", ["set the LinMot speed"])
op(759, 95, "Buttons, 10 ms", ["start/stop, e-stop state"], "2 ops")
op(870, 95, "Health check, 100 ms", ["diagnostics, LEDs"])
op(1010, 105, "E-stop interrupt", ["stops the LinMot at once"], dash="10,7")

# frames from the sensor node into the link, then into the slots
s.txt(460, 150, "RS-422 frames", 21, "start", G)
solid(s, 380, 167, 718, 167, GR)
solid(s, X + W / 2, 215, X + W / 2, 253, INK)
s.txt(X + W / 2 - 16, 241, "newest frame per type", 20, "end", G)

# application state
box(s, 460, 255, 200, 710, "State", ["distance", "and its age", "sensor status", "setpoint", "running", "registers"],
    INK, center=True, lh=35)


def both(x1, x2, y):
    solid(s, x1, y, x2, y, INK)
    solid(s, x2, y, x1, y, INK)


solid(s, 718, 318, 662, 318, RD)       # sensor frames write the state
both(662, 718, 443)                    # PC link reads and writes the registers
solid(s, 718, 570, 662, 570, RD)       # PC writes
solid(s, 662, 695, 718, 695, INK)      # controllers read
solid(s, 718, 806, 662, 806, RD)       # buttons write
solid(s, 662, 917, 718, 917, INK)      # health check reads

# external devices
E = 1185


def ext(y, lines):
    s.rect(E, y, 280, 95, 2.4, G, None, "#f5f5f5")
    for i, t in enumerate(lines):
        s.txt(E + 140, y + 56 + (i - (len(lines) - 1) / 2) * 32, t, 24, "middle", BODY)


ext(396, ["PC (Python)", "Modbus over USB"])
ext(648, ["LinMot drive", "step pulses"])
ext(870, ["LEDs LD4, LD6"])
both(1120, 1183, 443)
solid(s, 1120, 695, 1183, 695, RD)
solid(s, 1120, 917, 1183, 917, RD)

s.save(os.path.join(HERE, "fw-operations.svg"))
