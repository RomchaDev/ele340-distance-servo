# Distance sensor fold-back below 15 cm

Discussion notes (2026-10-30). Nothing here is implemented yet except where marked.

**Paused until the real sensor is measured** (see "Measure first" at the end). Most of the options depend on the real shape of the curve around and below the peak, which the datasheet does not give.

## The problem

GP2Y0A02YK0F output voltage over distance (datasheet Fig. 2, p. 5, white paper; grey paper nearly the same).
The curve is saved as `docs/images/sharp-curve.png`.

| Distance [cm] | 0 | 10 | **15** | 20 | 30 | 40 | 50 | 60 | 70 | 80 | 90 | 100 | 110 | 120 | 130 | 140 | 150 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Voltage [V] | 0 | 2.3 | **2.75** | 2.53 | 2.0 | 1.55 | 1.25 | 1.05 | 0.9 | 0.82 | 0.73 | 0.66 | 0.6 | 0.55 | 0.5 | 0.47 | 0.44 |

- Peak about 2.75 V at 15 cm. Below 15 cm the voltage falls again ("fold-back").
- The datasheet has measured points only at 0, 10 and 15 cm below 20 cm. The straight line from 10 cm (2.3 V) down to 0 cm (0 V) only connects two markers; the real shape between 0 and 10 cm is unknown (straight, curved or not even monotonic).
- Flat regions are at the top, not near 0: the peak itself (slope zero around 15 cm), and possibly our own front end: the firmware README notes that about 2.5 V at 20 cm is above the LT1789's input range (supply - 1 V), so everything above about 2.3 V (roughly 10-22 cm) may be clipped by the board.
- Every voltage up to about 2.53 V occurs twice. Read with the far-side curve (our fit, valid 20-150 cm):

| Real distance | Voltage | Read as |
|---|---|---|
| about 12.5 cm | 2.53 V | 20 cm |
| 10 cm | 2.3 V | about 24 cm |
| about 9 cm (if the line is right) | 2.0 V | about 30 cm |
| about 4 cm (if the line is right) | 1.0 V | about 65 cm |

- On the near side, the target's motion appears mirrored (coming closer reads as going away) and stretched about 1.5-2 x (slope about 0.09 V/cm at 10-15 cm against 0.05 V/cm at 20-30 cm).
- Consequence: a target that comes closer than about 15 cm can look comfortably far away, and the controller would move towards it.

Related: out-of-range handling (implemented 2026-10-29: out-of-range distance not sent, `RES_NO_DATA`; link loss judged from status frames) and the proposal to send every distance with a state `VALID` / `TOO_NEAR` / `TOO_FAR` / `UNKNOWN` instead, so the sensor node judges and the control node decides.

## Solutions discussed

| # | Solution | Status |
|---|---|---|
| 0 | **Spacer**: mount the sensor so the target physically cannot come closer than 20 cm. Standard practice; Sharp's application notes assume the minimum distance is kept. | Chosen as the real solution |
| 1 | **Band tracker** on the sensor node: calibrate the peak voltage (and its noise). A voltage within a band around the peak counts as near (the top is flat, so the band and hysteresis are needed). Crossing the band and the voltage falling again means "near side"; the target is back on the far side only after the band is crossed a second time. Unknown at start-up and after any gap. | Candidate safety net |
| 2 | **Reversal without deceleration**: on crossing the peak, the reading flips from "approaching at v" to "receding at about 1.8 v" within one sensor update. A real reversal slows down through zero speed first. A flip that would need several g of target acceleration means the peak was crossed. Catches fast crossings that the band tracker misses. | Favourite, candidate |
| 3 | **Probe with own motion**: the LinMot motion is known exactly (1 um per pulse). Moving away makes the reading rise on the far side and fall on the near side. Uses: start-up check (move a few mm, look at the sign); retreat rule ("reading falls while we retreat: keep retreating"); optional small known wobble (a few mm at 2-4 Hz) with lock-in detection as a continuous branch indicator. | Favourite, candidate |
| 4 | **Limit the closing speed** so the band tracker always sees the band. | Rejected: it limits the target, which is moved by hand |
| 5 | **Magnet on the target** and the LSM303DLHC magnetometer: field falls about 1/r^3, coarse but monotonic, tells 10 cm from 25 cm. | Report only, or if time allows; needs a modified target |
| 6 | **Multiple-model estimator**: two estimators in parallel, one per branch, fed with our motion and a bound on target acceleration; the one that keeps mispredicting is wrong. Formal version of 2 and 3, could grow out of the planned estimator (TODO in `HandleAcceleration`). | Report discussion |
| 7 | **Accelerometer fusion**: only useful if the accelerometer is on the target (double integration over short times, about 2.5 cm drift after 0.5 s at 20 mg bias). If it moves with our side, it adds nothing we do not know from the pulses. | Depends on mounting; open |
| 8 | **Second, short-range sensor** (e.g. a 4-30 cm Sharp). | Real-world option, not our hardware |
| 9 | **Use the near side for measuring** (extend the range below 20 cm): once the side is known (1 plus 3), invert a near-side curve. The near side is steeper (about 0.09 V/cm at 10-15 cm against 0.05 V/cm at 20-30 cm), so resolution is good there. Needs our own calibration (the datasheet does not specify it). A dead zone of about 12-18 cm around the peak remains, to be bridged with an estimate from the last reading and our known motion. Below about 5 cm unknown. Outside the specified range, so a measured extension in the report. Realistic result if the LT1789 does not clip: 20-150 cm (spec) plus about 5-12 cm, gap at 12-18 cm. | Idea, depends on the measurements below |

## Weak spots of 2 and 3

See the discussion in chat (2026-10-30); summary:

**2, reversal without deceleration**
- Slow crossings: the flip is from v to about -1.8 v. At 5 cm/s that is about 0.4 g, as small as a real gentle reversal. Only fast crossings stand out, so 2 complements 1 (slow crossings are where 1 sees the band) rather than replacing it.
- The flip happens at 15 cm, inside the region our distance fit does not cover (valid from 20 cm) and where the reading is clamped or not sent. Detection must work on the raw voltage, or the fit must be extended to the peak.
- Noise is amplified near the peak: the curve is flat there, so a small voltage noise is a large distance noise, and speed from differences of 26 Hz readings is noisy.
- Sampling staircase: the sensor updates every 38 +- 10 ms, we read every 10 ms. Most differences are 0 and every third to fifth is a whole step, which looks like large accelerations. Speed must be estimated per sensor update (detect when the value changes), not per read.
- False alarms from targets leaving the beam sideways, edges, tilted or changing surfaces (voltage jumps). These are safe (needless retreat) but cost availability.
- Hand motion is not limited to 1 g: quick hand movements reach several g over short distances, so the threshold sits closer to real motion than for vehicles.

**3, probe with own motion**
- The target outruns us: our retreat is limited to 200 mm/s and 2 m/s^2 (LinMot limits in `linmot.h`); a hand easily moves faster. On the near side, with the target closing faster than we retreat, the reading rises and looks like "far side, moving away", which is the dangerous case. So 3 must not release the near state by itself; only 1 may release it.
- Weakest exactly at the peak: the slope is zero there, so the response to our motion (and to a wobble) vanishes where the decision matters most.
- Open loop: the step count is only the real position if the LinMot follows. At its limits, or stalled, our "known motion" is wrong.
- End of stroke: the retreat stops there, whatever the reading says.
- Wobble: must be well above the sensor noise, below half the sensor update rate, and away from hand motion (voluntary 1-5 Hz, tremor 8-12 Hz). Detection then takes several hundred ms, and the wobble shows in the controlled distance.
- Start-up probe: needs a target that stands still during the probe and free stroke to move into.

## Measure first

Before any of 1, 2, 3 or 9 is designed further:

1. **LT1789 clipping:** sweep the distance from about 30 cm down to 5 cm and compare the sensor output with the LT1789
   output (TP14, TP15, TP17 on the GRSN). If the top above about 2.3 V is clipped, the peak and the near side are distorted
   by the board, not by the sensor.
2. **Calibration sweep with the LinMot:** step the distance from about 3 cm to 30 cm in 1 mm steps (the LinMot moves exactly
   1 um per pulse), record the voltage at each step (several readings). Gives the real near side, the peak voltage and position, and
   whether the curve below 10 cm is monotonic. Planned as part of the self-calibration (`docs/sensor-calibration.md`).
3. **Noise:** at a few fixed distances (10, 15, 20, 30 cm), record the spread of the readings. Sets the band width and
   hysteresis of the band tracker and the dead zone around the peak.
4. **Sensor update timing:** the datasheet gives 38.3 +- 9.6 ms; check how often the reading actually changes,
   for the speed estimate in option 2.
5. **Surfaces:** repeat 2 with the real target surface and one other (e.g. grey or tilted), to see how much the near side
   depends on them.
