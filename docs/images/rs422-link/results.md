# RS-422 link timing, assembled system (2026-11-16)

Setup: control node = board 1 (Roman's), sensor node = board 2, DA15 cable, 24 V into the control node's J1 (sensor node fed over DA15). Both nodes run the TestComm firmware; a USER button press sends one test frame to the other node. Scope MSO-X 3012T (e468-e-2ch), 10:1 probes, DC, full bandwidth. Single trigger on the frame's first falling edge. Measurements read from the scope on the stored samples (2.5 GSa/s for the delay captures).

## Control node -> sensor node

| Quantity | Where | Measured | Expected (ADM3488 Table 4, p. 5) |
|---|---|---|---|
| Differential swing | sensor TP3 - TP4 | +2.30 V / -2.27 V (Vpp 4.74 V on the edge zoom) | about +-2 V into 60 ohm |
| Single-ended levels | TP3 (RX+), TP4 (RX-) | 0.23-2.48 V and 0.19-2.48 V, complementary | 0-3.3 V |
| Bit time | differential | 8.67 us | 8.68 us (115200 baud) |
| Fall time 10-90 % | differential | 734 ns | 400-1200 ns, typ 700 ns |
| Rise time 10-90 % | differential | 746 ns | 400-1200 ns, typ 700 ns |
| Overshoot / ringing | edge zooms | none visible | none |
| Delay DI (control TP8) -> RO (sensor TP5), falling | across the link | 1.30 us | driver 1.0 us typ / 1.5 us max + receiver |
| Delay DI -> RO, rising | across the link | 1.25 us | same |

Captures: c2s-frame.png (100 us/div), c2s-edge-fall.png, c2s-edge-rise.png (500 ns/div; magenta = RX+ - RX-), c2s-delay.png (2.5 us/div; yellow DI control, green RO sensor). The orange cursors on the captures are left over and carry no meaning.

Found on the way: board 2 had an open between TP5 (RO) and MB1 pin 14 (R2 path); fixed before these measurements. Before the fix the control -> sensor direction did not work (RO switched, PD9 stayed at 0.2 V).

## Sensor node -> control node

| Quantity | Where | Measured | Expected (ADM3488 Table 4, p. 5) |
|---|---|---|---|
| Differential swing | control TP3 - TP4 | +2.30 V / -2.30 V (Vpp 4.74 V on the edge zoom) | about +-2 V into 60 ohm |
| Single-ended levels | TP3 (RX+), TP4 (RX-) | 0.19-2.48 V each, complementary | 0-3.3 V |
| Bit time | differential | 8.67 us | 8.68 us |
| Fall time 10-90 % | differential | 742 ns | 400-1200 ns, typ 700 ns |
| Rise time 10-90 % | differential | 746 ns | 400-1200 ns, typ 700 ns |
| Overshoot / ringing | edge zooms | none visible | none |
| Delay DI (sensor TP8) -> RO (control TP5), falling | across the link | 1.31 us | driver 1.0 us typ / 1.5 us max + receiver |
| Delay DI -> RO, rising | across the link | 1.25 us | same |

Captures: s2c-frame.png, s2c-edge-fall.png, s2c-edge-rise.png, s2c-delay.png (same settings as above).

## Summary

Both directions are the same within a few ns: swing +-2.3 V, edges 734-746 ns, end-to-end delay 1.25-1.31 us, no ringing. A 2-bit low pulse (17.39 us at DI) arrives as 17.33 us at RO, so the link adds about 60 ns of pulse-width distortion, under 1 % of a bit.
