# Ripple test – second GRSN board (for the people at the bench)

Claude runs this test: it drives the oscilloscope, measures and judges. You only connect the probes when
it asks. Below is what will happen, so nothing surprises you.

## Before you start

- Lab PC on the **university network** (campus or VPN), scope **e468-e-2ch** switched on.
- Unzip `ripple-board2.zip`, open Claude Code in the folder `ripple-board2` and type:
  `Read AGENT.md and run the ripple test with me.`
- Board **alone** (not on the shield, no sensor, nothing on J2/J3).
- **JMP1 on pins 2–3** (the middle pin and the pin away from the square pad). This is the opposite of
  Roman's board.
- Lab supply **24 V, current limit 50 mA, output off**. **+ to the square pad of J1**, − to the other pin.
- Two probes, both switched to **×10**. Channel 1 = yellow, channel 2 = green.

Test points on this board:

![Test points](board2-testpoints.png)

## Steps

Claude asks for each step and waits for **Done**. Power stays on during the whole test; you only move probes.
The pictures show what Roman's board looked like; yours should look similar.

| Step | Connect | Claude measures | Expected picture (Roman's board) |
|---|---|---|---|
| 0 | Supply on. **Channel 2:** tip TP1, clip TG2. It stays there for the whole test. | V5 (green trace) | ![](ref/roman-2-V5.png) |
| 1 | **Channel 1:** tip and clip both on **TG2** | noise floor next to the buck | ![](ref/roman-1-floor-near-buck.png) |
| 2 | Channel 1: tip and clip both on **TG1** | noise floor, digital side | ![](ref/roman-3-floor-digital.png) |
| 3 | Channel 1: tip **TP2**, clip **TG1** | V3.3_D ripple | ![](ref/roman-4-V3.3D.png) |
| 4 | Channel 1: tip and clip both on **TP16** | noise floor, analog side | ![](ref/roman-5-floor-analog.png) |
| 5 | Channel 1: tip **TP10**, clip **TP16** | V3.3_A ripple | ![](ref/roman-6-V3.3A.png) |
| 6 | Channel 1: tip **TP11**, clip **TP16** | VBIAS ripple | ![](ref/roman-7-VBIAS.png) |

What the pictures show: a flat band of noise a few mV wide, with narrow spikes at every switching edge of
the buck (two per period). That is normal. A smooth wave or a regular pattern that does **not** line up
with the spikes on the green trace is not normal, and Claude will stop and explain.

## At the end

Claude saves the screenshots and a results table in `results/` and helps you put the results into the
report appendix (Overleaf). Only if something
differs from Roman's board, Claude writes a short **message for Roman**: send it to him as it is.

Tips: touch only test pins, never chip legs. Clips must bite firmly – a loose ground clip is the most
common cause of strange readings.
