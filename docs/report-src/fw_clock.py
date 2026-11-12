"""Clock tree of both nodes: sources, PLL, AHB and APB prescalers, and the peripherals we use."""
import os
import sys

sys.path.insert(0, r"C:\Users\roman\.claude\skills\ele340-report-writing\scripts")
from blockstyle import new, box, solid, legend, INK, RD, GR, G  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
s = new(1500, 860)
T = 80                                       # top of the drawing, below the legend

legend(s, 20, 36, [("box", RD, "control node only"), ("box", GR, "sensor node only"),
                   ("box", INK, "both nodes"), ("box", G, "outside the MCU")])

H, YM = 110, T + 200                         # main chain: box height and centre line
box(s, 20, YM - 55, 200, H, "ST-LINK", ["MCO, 8 MHz"], G, bullets=False)
box(s, 260, YM - 55, 190, H, "HSE", ["bypass, 8 MHz"], bullets=False)
box(s, 490, YM - 55, 190, H, "PLL", ["\u00d7 9: 72 MHz"], bullets=False)
box(s, 720, YM - 55, 200, H, "AHB", ["\u00f7 1: 72 MHz"], bullets=False)
solid(s, 220, YM, 258, YM, G)
solid(s, 450, YM, 488, YM)
solid(s, 680, YM, 718, YM)

# AHB clock (HCLK) to the core and the two APB prescalers
XF, X5, W5, X6, W6 = 945, 970, 220, 1230, 250
s.line(920, YM, XF, YM, 2.6, INK)
s.line(XF, T + 55, XF, T + 355, 2.6, INK)
box(s, X6, T + 10, W6, 90, "Core, SysTick, DMA", [], INK, bullets=False, ty=54, tsize=24)
solid(s, XF, T + 55, X6 - 2, T + 55)
box(s, X5, T + 120, W5, 140, "APB1", ["\u00f7 2: 36 MHz", "timers: 72 MHz"], bullets=False)
solid(s, XF, T + 190, X5 - 2, T + 190)
box(s, X5, T + 300, W5, 110, "APB2", ["\u00f7 1: 72 MHz"], bullets=False)
solid(s, XF, T + 355, X5 - 2, T + 355)

# APB1 peripherals
WH = (W6 - 10) / 2
for i, (name, col, line) in enumerate([("USART2", RD, "36 MHz"), ("USART3", INK, "36 MHz")]):
    box(s, X6 + i * (WH + 10), T + 120, WH, 80, name, [line], col, bullets=False, ty=34, tsize=22, size=22)
for i, (name, col, line) in enumerate([("TIM3", RD, "72 MHz"), ("TIM4", GR, "72 MHz")]):
    box(s, X6 + i * (WH + 10), T + 210, WH, 80, name, [line], col, bullets=False, ty=34, tsize=24, size=22)
s.line(X5 + W5, T + 190, 1210, T + 190, 2.6, INK)
s.line(1210, T + 160, 1210, T + 250, 2.6, INK)
solid(s, 1210, T + 160, X6 - 2, T + 160)
solid(s, 1210, T + 250, X6 - 2, T + 250)
# APB2: EXTI for the e-stop
box(s, X6, T + 310, W6, 90, "EXTI, SYSCFG", ["e-stop interrupt"], RD, bullets=False, ty=34, tsize=24, size=22)
solid(s, X5 + W5, T + 355, X6 - 2, T + 355)

# ADC clock straight from the PLL
box(s, 720, T + 470, 200, H, "ADC34", ["\u00f7 1: 72 MHz"], bullets=False)
s.poly([(585, YM + 55), (585, T + 525), (718, T + 525)], 2.6, INK)
box(s, X6, T + 480, W6, 90, "ADC3", ["72 MHz"], GR, bullets=False, ty=34, tsize=24, size=22)
solid(s, 920, T + 525, X6 - 2, T + 525)

# HSI to I2C1
box(s, 260, T + 630, 190, H, "HSI", ["RC, 8 MHz"], bullets=False)
box(s, X6, T + 640, W6, 90, "I2C1", ["8 MHz"], GR, bullets=False, ty=34, tsize=24, size=22)
solid(s, 450, T + 685, X6 - 2, T + 685)

s.save(os.path.join(HERE, "fw-clock.svg"))
