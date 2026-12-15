# Distance sensor calibration

Firmware (both nodes) and the Calibrate screen of the PC app (`pc-app/pid_app.py`, `pc-app/calibrate_screen.py`). Tested against the simulator (`pc-app/test_calibration.py`) and on the rig (2026-11-17).

The curve of the Sharp GP2Y0A02YK0F (voltage over distance) is measured on the rig, with the LinMot as the ruler, instead of a one-off fit in MATLAB. Every sensor unit can then be recalibrated in place.

**Decisions**

- **The PC app runs the calibration.** The firmware only moves the LinMot to the positions the PC writes, shows the voltage and stores and applies the curve. Reasons: less firmware code, and the PC gives a better user interface (progress, instructions for each round, the measured curve and the fit at the end); the PC also holds the measured points, so memory on the microcontroller is no concern. A calibration without the PC (button only, table in flash) stays a possible future feature.
- **The sensor node sends the voltage, the control node converts it** (`MSG_VOLTAGE`, every reading): the curve depends on the target, the mounting and our board and is measured with the LinMot; telling a near target from a far one needs the LinMot's motion. The sensor node owns measurement (filter clock, ADC, accelerometer, its own health); the control node interpretation.
- **No default curve:** the servo refuses to run until a curve is stored.
- **PC link lost during calibration:** the control node stops the calibration (1 s without a request). A smarter recovery is possible but not worth the conditions.
- **The PC drives the sweep step by step**, so nothing is buffered on the control node.

## Procedure (PC app)

1. Connect, open Calibrate. The stroke is the one in the top bar; enter the nearest and farthest distance and the step; the app shows the rounds and the estimated time.
2. Start. The app asks to home the drive (Home button; the slider stops at the drive's 0 mm, 10 mm from the end stop) and place the target exactly on the first round's scale line (the nearest: on the rig the sensor moves towards the target, so the first round runs from this line down to 205 mm closer). Continue writes the stroke and command 3: the control node takes this position as the zero.
3. Each round: the LinMot steps out (default 1 mm), waits the settle time (150 ms), and the app reads 6 new 10 ms readings (40 in the overlaps; the sensor gives a new value only every 28-48 ms); every 20 steps it stands for 2.5 s (noise dwell). Progress bar with the remaining time.
4. After a round the LinMot returns to the zero. The app asks to move the target exactly onto the next round's scale line.
5. After the last round the app stops the control node, aligns the rounds, fits the curve (input V, degree 6, from the end of the clipped plateau to 1150 mm) and shows the points with the curve and the curve error over the distance. Only the degree can be changed; the noise table stays in the saved file.
6. "Write to control node" stores the curve in flash (only while stopped) and reads it back. The data are saved to `pc-app/calibrations/` after the sweep and again with the curve after writing; "Open file…" and "Write" restore a curve after the flash was erased.

The distance at each step is the round's start distance plus the LinMot travel (minus, if the direction setting says the sensor moves towards the target).

**Rounds on the scale lines.** Every round starts with the target placed exactly on a drawn line of the paper scale (lines every 100 mm, zero at the sensor face with the LinMot at 0 mm), and takes its distance from that placement, so a placement error stays inside its round. The spacing between rounds is a whole number of lines that leaves at least 5 mm of overlap (205 mm stroke: rounds ending on 30, 50, 70, ... 150 cm). The overlap only checks that neighbours agree: the app fits a straight line V(d) through the previous round's points there, reads the new round's voltages on it and warns if the rounds lie more than 10 mm apart. Chaining every round onto the previous one (the method until 2026-12-14) let the errors add up: -30 to -35 mm at 900-1050 mm against the scale.

**Noise.** At standstill the readings vary only by noise. The dwells give the standard deviation of the readings in mV, and with the curve's slope in mm. This is the noise the controller sees: the 40 Hz filter removes mains hum and high-frequency noise, the filter clock ripple is a constant offset, so what is left is the sensor's own noise, which changes with each sensor update. Uses: the amplitude of a wobble for the fold-back detection, comparing boards (same sensor, target and positions, only the board changed).

## Facts the plan rests on

- **The LinMot moves the sensor:** the sensor node sits on the movable platform (specs M4), the target stands still.
- **Position accuracy:** the drive runs closed-loop on its own position sensor and moves 1 µm per pulse (`LINMOT_UM_PER_PULSE`, Step/Dir in LinMot Talk). The firmware counts the pulses in hardware (TIM2 clocked by TIM3's update event). A pulse is not lost unless the signal is broken; if the drive cannot follow, it reports a following error instead of drifting. The error over the stroke should stay far below 1 mm, while the sensor noise is millimetres close up and centimetres far away.
- **Stroke:** 290 mm to 720 mm for the PS01-23x80F-HP-R20 stator, depending on the slider length (specs Q30, "Motor Spezifikation", p. 192). The slider label has not been read yet, and the frame may limit the travel further, so the user enters the usable stroke in the PC app.
- **Rounds:** the sensor range is 20-150 cm (130 cm): 5 rounds at 290 mm stroke, 2 rounds at 720 mm. About 15 min at 290 mm with the defaults.
- **Sensor timing:** the sensor updates every 38.3 ± 9.6 ms (datasheet Fig. 1, p. 4); the sensor node sends one ADC sample every 10 ms. Step and settle instead of moving continuously.
- **RP1 at its minimum** (about 0.33 V at TP15) before calibrating, and not turned afterwards: the offset is part of the curve, and the LT1789 output cannot go below about 0.1 V, so a higher wiper clips the far end.

## What the firmware does

Registers in [communication.md](communication.md); details in the firmware README, "Calibration curve and calibration mode".

- **Voltage:** register 19 (0.1 mV at PB1), register 20 counts the frames, so the PC takes each 10 ms value once.
- **Calibration mode:** command 3 (register 1) needs the stroke (register 23); it takes the LinMot's position as the zero and sets the limits 0 .. stroke - 5 mm. The LinMot moves to the target in register 22 (0.1 mm) at most 20 mm/s; register 21 shows its position. The PC waits until register 21 equals the target.
- **Curve:** registers 24-51: count, input, offset and scale (floats), 11 coefficients (floats, high word first). The PC writes 25-51 with function 16 and then the count; the control node checks the curve and stores it in the last flash page, only while stopped. Read back to confirm.
- **Conversion:** every voltage frame, with the stored curve; outside 200-1500 mm (for now a constant) the distance is not used and error bit 5 or 6 (too close, too far) is set (error-handling.md).

## Open decisions

- **Fit form:** degree and input (1/V or V) are chosen in the PC app from the measured data; the firmware takes any degree 2-10. In the simulator (datasheet curve, 4 mV noise) degree 4-6 in 1/V gives about 6 mm rms over 25-145 cm, dominated by the far end; even degree 10 evaluated in float32 like `curve.c` stays accurate.
- **Valid range:** the voltage range in which the curve is valid (end of the clipping plateau, far end), stored with the curve, instead of the fixed 200-1500 mm. Decided once real curves are seen.
- **Near side:** extend round 1 below 20 cm (to about 3 cm), which also measures the fold-back peak (`docs/distance-fold-back.md`, "Measure first", item 2).
- **Settle time:** 150 ms per step is a guess; the first sweeps show whether readings right after a stop still move (sensor update 38 ms, the elliptic filter rings).
- **VDD:** the sensor node assumes VDDA = 3.0 V; if the voltage drifts between calibrations, measure VDD at run time through VREFINT.

## End of stroke and start position

The drive gives the firmware no feedback: the LinMot card only carries step and direction to the drive, nothing back.

From the LinMot manual "Motion Control SW" for A1100/C1100/C1200/E1200/E1400 (2014, `Usermanual_MotionCtrlSW_SG5_e_recent.pdf` on linmot.com):

- **Position indexing (our Step/Dir mode):** "the actual encoder count is the target position" (section 4.3.69): the drive moves to the counted position with velocity- and acceleration-limited interpolation. The count is not tied to what the slider can reach, so pulses beyond the end stop are most likely kept in the count: later pulses in the other direction first cancel them. Not stated explicitly; to test.
- **Running into the end stop:** the position lag grows; the warn word has "Position Lag Always" and "Position Lag Standing". Most errors during a motion cause a quick stop, "after the quick stop is finished the motor is no longer position controlled" (section 3.14).
- **Acknowledging an error:** a rising edge of control word bit 7 "Error Acknowledge"; fatal errors cannot be acknowledged and need a reset or power cycle (section 3.5). Without a fieldbus, the control word is set from LinMot Talk or by a drive input configured for it.
- **Homing:** the homing state "is used to define the position of the system according a mechanical reference, a home switch or an index", optionally followed by a move to an initial position, which should be "a little apart from this mechanical stop to avoid overheating of the motor" (sections 3.9 and 3.11). LinMot Talk 6 calls "Mechanical Stop Negative Search" the most frequently used homing mode. The status word has a "Homed" bit and the warn word "Motor Not Homed".
- **Limits:** jogging moves "to the maximal position" / "to the minimal position" (sections 3.16, 3.17), so the drive has a position range; the manual does not say whether the range clamps the indexing target or raises an error. The drive also has limit switch inputs (X4.8, X4.9, section 7.2.3).

**Decision: the drive's homing once, then the pulse count.** Before round 1, the user homes the drive (Home button: mechanical stop negative search, then to the drive's 0 mm, 10 mm from the stop; settings in `firmware/README.md`) and confirms in the PC app; the firmware sets its position to 0. In every later round, the firmware returns to 0 by sending as many pulses back as it sent out (it knows the travel of each round), so the user only moves the target. Only the homing touches the stop.

Conditions (to check on the rig):

- The drive stays enabled from the confirmation to the end of the calibration; if it is disabled or goes into an error state, the reference is lost and the flow restarts with homing.
- After homing, indexing starts at the drive's 0 mm (Zero Position Offset 0), so the slider does not jump.

Alternatives considered: the drive's own homing against the mechanical stop (needs the homing set up in LinMot Talk for the Step/Dir run mode), and a timed run into the stop from the firmware (only usable if the drive clamps at its limit without an error and without keeping the excess counts).

The sensor reading is not a good trigger for "stopped" (updates every ~38 ms, noisy, small slope far away, fold-back below 20 cm), but it is a useful cross-check.

In every case the firmware clamps the commanded position to 0 .. stroke.

## To check on the hardware

- The slider label (stroke) and the free travel of the platform in the frame.
- Whether the slider moves freely by hand with the drive disabled, and that enabling the drive afterwards does not move it.
- Which direction level moves the platform away from the target.
- That the drive follows a slow step sequence without a following error.
- In LinMot Talk: the run mode (Step/Dir position indexing) and whether homing runs in it; the homing mode and initial position; the position range (min/max) and the following-error (position lag) limits; how an error is acknowledged; a free digital output for "error" or "homed".
- Test at the limit: with the drive's range set, send more retract pulses than the range allows, then step out 1 mm. Does the drive raise an error? Does the slider move at once (excess counts discarded) or only after the excess is cancelled (excess counts kept)?
