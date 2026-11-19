# Control design plan: step response, Skogestad tuning, PID fine-tuning, report

**Audience: an AI coding agent (Claude) working for an ELE340 team member.** Follow this plan step by step.
Do not skip steps, do not improvise designs that differ from this plan, and stop at every **STOP** to get
the human's confirmation. When something does not match this plan (a file, a register, a value), stop and
tell the human instead of guessing.

Written 2026-11-19 by Roman's Claude session, which built and tested the firmware, the PC app and the rig.

---

## 0. What you are working on (read all of this first)

**The product:** a distance servo. A Sharp GP2Y0A02YK0F infrared distance sensor sits on a plate that a
LinMot linear motor moves. The servo keeps the distance between the sensor and a target (a white board,
moved by hand) at a setpoint.

**Hardware chain:**
- **Sensor node** (STM32F3 Discovery + MikroElektronika shield + our interface board "ELE340_GRSN", called
  board 2): reads the sensor voltage with the ADC and sends **one voltage frame every 10 ms** over RS-422.
- **Control node** (same hardware, board 1): converts each voltage to a distance with the stored calibration
  curve, runs the controller, outputs **step pulses** (1 µm per pulse) and a direction pin to the LinMot drive.
  So **the controller's output is a speed** in mm/s; the drive turns the pulse frequency into motion.
- **PC**: talks Modbus RTU over USB (FT232R, 115200 baud) to the control node. Python code in `pc-app/`.

**Repository:** `https://github.com/RomchaDev/ele340-distance-servo`, branch given by Roman (see section 1).
Important files:

| Path | What |
|---|---|
| `firmware/control-node/` | control node firmware (STM32CubeIDE project) |
| `firmware/control-node/controllers/pid_controller.c/.h` | the PID (currently a placeholder, you replace it) |
| `firmware/control-node/app_handlers.c/.h` | modes (stopped/running/calibrating), setpoint, distance, LinMot speed command |
| `firmware/control-node/linmot.c/.h` | step pulse output, speed ramp, soft limits, pulse counter |
| `firmware/control-node/calibration.c/.h` | calibration mode (moves the LinMot to targets set by the PC) |
| `firmware/control-node/comm/modbus_registers.c/.h` | Modbus register map and validators |
| `firmware/control-node/periodic/operations_config.c/.h` | list of periodic operations (what runs how often) |
| `firmware/README.md` | firmware documentation, build command, pin table |
| `docs/communication.md` | register map documentation (keep in step with `modbus_registers.h`) |
| `docs/error-handling.md` | error paths |
| `pc-app/servo_link.py` | Python Modbus link to the control node, register constants |
| `pc-app/calibration_app.py` | calibration GUI; also serves a local tool API on `http://127.0.0.1:8770` |
| `pc-app/bringup.py` | interactive console for single LinMot moves |
| `docs/tests/system/results-2026-11-16.md` | system test results (style example for test write-ups) |

**What already works (tested on the rig 2026-11-16/17):** RS-422 link both ways, PC link, LinMot direction and
scale (DIR low = positive), homing, calibration mode, error paths (sensor link loss, PC watchdog, e-stop SW1),
and a **stored sensor calibration curve** (valid 176–1150 mm). **What does not exist yet:** a usable PID,
gains settable from the PC, an open-loop step test, and test/analysis scripts. That is your job.

**Sign convention (memorise this, most mistakes come from here):**
- `y` = measured distance sensor → target [mm]. `r` = setpoint [mm]. `u` = speed command [mm/s].
- **Positive `u` moves the sensor towards the target, so it makes `y` smaller.** `dy/dt = −u` (target still).
- The firmware defines the error as **`e = y − r`** ("distance − setpoint"). With `u = +Kp·e`, a too-large
  distance gives a positive speed (move closer). This makes the loop stable with **positive** gains.
- Therefore the plant seen with this error convention is `P(s) = K·e^(−τs)/s` with **K positive (≈ 1)**.

**Units in the firmware:** distances in mm (int16), speed in mm/s (float), time in s inside the PID.

---

## 1. Before you start (prerequisites)

1. Ask the human for **the branch to start from** and **the task ID** for commits. Roman must first commit
   and push his work from 2026-11-16/17 (UART fix, direction fix, PC-app API, calibration data). If
   `pc-app/api_server.py` and `pc-app/calibrations/calibration-20261117-combined.json` are not in the repo,
   **STOP** and tell the human that Roman's work is not pushed yet.
2. Create your own branch from it: `git checkout -b firmware/<task-id>-pid-tuning`. Never commit to `main`.
3. Commit message format used in this repo: `#<task-id> <past tense summary>`, title only, e.g.
   `#123abc Added open-loop step test mode`. One logical change per commit. **Do not push without asking the
   human.** Never force-push.
4. Tools on the PC (ask the human to confirm or install):
   - **STM32CubeIDE 2.2.0** (default path `C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\stm32cubeidec.exe`).
   - **STM32CubeProgrammer CLI**: inside CubeIDE at
     `C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_*\tools\bin\STM32_Programmer_CLI.exe`.
   - Python 3.10+ with `pip install minimalmodbus pyserial numpy matplotlib`.
5. Read the lectures the human has (Canvas, ELE340): `10-28 Control system overview and discrete PID`,
   `11-04 Skogestad PID tuning and exam review`, `11-04 Skogestad tuning example`. This plan follows them.

### Build and flash

Build all configurations headless (from `firmware/README.md`; use backslashes in `-import` paths and a
workspace folder outside the repo):

```
"C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\stm32cubeidec.exe" --launcher.suppressErrors -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild -data C:\temp\ws -import <repo>\firmware\control-node -import <repo>\firmware\sensor-node -cleanBuild control-node/Debug -cleanBuild control-node/Release -cleanBuild control-node/TestComm -cleanBuild control-node/TestTimers
```

**Every build must end with `0 errors, 0 warnings`** for every configuration you touch. The normal firmware
is the **Debug** configuration (`control-node/Debug/control-node.elf`).

Flash the control node (its ST-LINK USB plugged in; Roman's rig: control node ST-LINK serial
`57FF71066775545555430667`, sensor node `57FF73066775545537310467` — check with `STM32_Programmer_CLI -l st-link`):

```
STM32_Programmer_CLI -c port=SWD sn=<serial> mode=UR -d <repo>\firmware\control-node\Debug\control-node.elf -v -rst
```

It must print `Download verified successfully`. This erases only the program area; the calibration curve in
the last flash page survives. **Never do a full-chip erase** (it deletes the stored curve; if it happens, the
curve file `pc-app/calibrations/calibration-20261117-combined.json` can be written back with the calibration
app's "Write to control node"). The sensor node firmware does not change in this plan.

---

## 2. Rig setup and safety (every lab session)

Do these in this order, and ask the human to confirm each one:

1. System assembled: board 1 on the control node shield, board 2 on the sensor node shield, DA15 cable
   between the two GRSN boards, Sharp sensor on J3 of the sensor node (JMP2, JMP3 closed), LinMot card in
   mikroBUS 3 of the control node with its DB9 to the drive's X13.
2. **24 V lab supply into J1 of the control node only, current limit 0.3 A** (100 mA is too low: the nodes
   fail to start and a coil overheats). Supply current with everything running: about 100 mA.
3. USB UART of the control node (mini-USB at the top edge of the shield, next to mikroBUS 1) to the PC.
   Find its COM port (Device Manager, "USB Serial Port (COMx)").
4. **Set the FT232R latency timer to 1 ms**: Device Manager → Ports → USB Serial Port (COMx) → Properties →
   Port Settings → Advanced → Latency Timer = 1 ms. This makes each Modbus poll take ~3–5 ms instead of ~16 ms,
   which you need for the timing measurements.
5. LinMot drive on, **press Home** on the rig. The slider runs to its end stop, backs off and stops at the
   drive's 0 mm, 10 mm from the stop. **Positive firmware travel moves the sensor away from the stator,
   towards the target.** Usable stroke: **210 mm** (firmware travel 0 … 205 mm).
6. **The emergency stop is SW1**, the small black push-button on the control node's GRSN board. It stops the
   LinMot at once. Tell the human where it is before every motion.
7. Target: a flat matte white board, upright, square to the beam, **clamped so it cannot move** for the
   open-loop and setpoint tests. Nothing else within ±15 cm of the beam over 1.5 m.
8. **Never let the target get closer than 30 cm to the sensor during tests.** Below 17 cm the sensor
   output clips, below 9 cm it folds back (reads as if far away). Setpoints in this plan stay 600–750 mm.

Check the link before every session (with the calibration app closed, so the port is free):

```python
from servo_link import ServoLink
import time
l = ServoLink("COM7")              # your port
s0 = l.read_status(); time.sleep(2); s1 = l.read_status()
print((s1.sample_count - s0.sample_count) & 0xFFFF, "frames in 2 s (expect ~200)")
print(s1.state_name, hex(s1.sensor_state), s1.distance_mm, "mm", s1.curve_count, "coefficients (expect 7)")
l.close()
```

Expected: ~200 frames in 2 s, state `stopped`, sensor_state `0x0`, curve 7 coefficients, a plausible distance.
If the curve count is 0, **STOP**: the curve is not stored.

---

## 3. Firmware changes (do these first, then test them, then measure)

Make each change as its own commit. Read every file completely before editing it. Keep the existing code
style: short comments, `Result` return values (see other handlers), no `printf`.

### 3.1 Registers

In `comm/modbus_registers.h`, insert these **before** `REG_MISSED_DEADLINES` (which therefore moves up):

| Address | Name | Access | Meaning |
|---|---|---|---|
| 52, 53 | `REG_PID_KP` | R/W float | Kp [1/s] = (mm/s) per mm |
| 54, 55 | `REG_PID_TI` | R/W float | Ti [s]; 0 = no integral action |
| 56, 57 | `REG_PID_TD` | R/W float | Td [s]; 0 = no derivative action |
| 58, 59 | `REG_PID_TF` | R/W float | Tf [s], time constant of the measurement filter for the D term |
| 60 | `REG_TEST_SPEED` | R/W int16 (two's complement) | open-loop test speed [mm/s], −200 … +200 |
| 61 | `REG_SPEED_COMMAND` | R only, int16 | the speed the firmware currently commands to the LinMot [mm/s] |
| 62 + OP_ID | `REG_MISSED_DEADLINES` | R | unchanged meaning, new start address |

Floats are stored like the curve: **high word first** (see `REG_CURVE_OFFSET` and `float_to_regs` in
`pc-app/servo_link.py`). Mark the float halves writable without a validator (like the curve coefficients);
the PID sanitises the values (3.4). Defaults in the register table: Kp = 1.0, Ti = 0, Td = 0, Tf = 0.05.
Encode the float defaults as their two 16-bit halves.

Also in `modbus_registers.c`:
- `validate_setpoint`: allow **300–1000 mm** only (was 200–1500). Reason (write it in the comment): the
  calibration curve is valid 176–1150 mm, and every fold-back reading (target closer than 9 cm) converts to
  180–280 mm, so with a setpoint ≥ 300 mm the controller backs away from a too-close target.
- `validate_command`: allow 0, 1, 3 **and 4** (4 = open-loop test, 3.3).
- New `validate_test_speed`: −200 … +200 as int16.

In `app_handlers.h` change `DISTANCE_MIN_MM` to **180** and `DISTANCE_MAX_MM` to **1150** (the curve's valid
range; outside it the degree-6 polynomial extrapolates and must not be used).

Update the register tables in `docs/communication.md` and `firmware/README.md`, and the constants in
`pc-app/servo_link.py` (add `REG_PID_KP = 52`, `REG_PID_TI = 54`, `REG_PID_TD = 56`, `REG_PID_TF = 58`,
`REG_TEST_SPEED = 60`, `REG_SPEED_COMMAND = 61`, `COMMAND_OPEN_LOOP = 4`, and `4: "open loop"` in
`STATE_NAMES`). Add methods:

```python
    def set_pid(self, kp, ti, td, tf):
        with self._lock:
            self._dev.write_registers(REG_PID_KP, float_to_regs(kp) + float_to_regs(ti) +
                                      float_to_regs(td) + float_to_regs(tf))

    def read_pid(self):
        r = self._read(REG_PID_KP, 8)
        return tuple(regs_to_float(r[i], r[i + 1]) for i in range(0, 8, 2))

    def set_setpoint(self, mm):
        self._write(REG_SETPOINT, int(round(mm)))

    def set_test_speed(self, mm_s):
        self._write(REG_TEST_SPEED, int(round(mm_s)) & 0xFFFF)

    def read_fast(self):
        """Registers 3..21 and 61 in two reads: distance, voltage, sample counter, LinMot position, speed."""
        a = self._read(3, 19)        # 3..21
        b = self._read(REG_SPEED_COMMAND, 1)
        return {"distance_mm": signed16(a[0]), "state": a[2], "voltage_v": a[16] / 10000.0,
                "sample_count": a[17], "linmot_mm": signed16(a[18]) / 10.0, "speed_cmd": signed16(b[0])}
```

(`a[k]` is register `3 + k`.) If one read of 3..61 is simpler and fast enough (59 registers ≈ 11 ms at
115200), that is fine too; measure the time per poll and report it.

### 3.2 Running mode: zero and soft limits on start

In `app_handlers.c`, `set_mode`: today only calibration mode takes the zero and sets the limits. Make
**running** do the same on entry from stopped: refuse running when `strokeMm == 0`, then `LinMot_SetZero()`
and `LinMot_SetLimits(0, strokeMm − CAL_END_MARGIN_MM)`. Update the comment above `set_mode`: running and
calibrating both start from the homed position (drive's 0 mm), which becomes the zero.
This means: **press Home on the rig, then start running.** Write that into `docs/error-handling.md` /
`firmware/README.md` where the modes are described.

### 3.3 Open-loop test mode (command 4)

Purpose: the professor's step-response method. The LinMot runs at a constant commanded speed and the PC
records how the measured distance responds.

- Add `MODE_OPEN_LOOP = 4` to the `Mode` enum in `app_handlers.c`. Entry rules like calibration: only from
  stopped, needs the stroke, takes the zero, sets the limits 0 … stroke − 5 mm, refused during e-stop.
- New file `controllers/open_loop.c/.h` with `Result HandleOpenLoop(void)`, registered in
  `periodic/operations_config.c` as a task operation with period **1 ms**, directly after the calibration
  operation (add `OP_ID_OPEN_LOOP` to the enum in `operations_config.h` in the same position).
- `HandleOpenLoop`: always report the LinMot position (like `HandleCalibration` does). If the mode is not
  open loop, return. If the PC is not connected (`Health_IsPcConnected`), stop the mode and return
  `RES_ERR_LINK` (copy the pattern from `HandleCalibration`). Otherwise call
  `LinMot_SetSpeed((float)testSpeed)` with the signed value of `REG_TEST_SPEED`. `LinMot_SetSpeed` already
  ramps at `LINMOT_MAX_ACCEL_MM_S2` and brakes before the soft limits, so the run ends by itself at the end
  of the stroke.
- `App_SetSpeedCommand` must not let the PID touch the LinMot in this mode (like calibration).

### 3.4 The PID

Replace `controllers/pid_controller.c` with a discrete PID that runs **once per new distance** (every 10 ms):

- Operation period **1 ms** (`PID_PERIOD_MS 1`); each run checks whether a new distance arrived since the last
  run (add a getter for the sample counter of valid distances in `app_handlers.c`, e.g. a counter incremented
  where `distanceTick` is set). Only then compute, with the fixed sample time **Ts = 0.010 s**.
- Read Kp, Ti, Td, Tf from the registers on every computation (so the PC can change them live). Sanitise: a
  NaN or negative value counts as 0; Ti = 0 means no integral, Td = 0 means no derivative.
- Not running, e-stop, or distance timeout: reset `ui`, `e_1` and the filter state (so every start is
  bumpless), command speed 0, return.
- The algorithm (lecture 10-28, adapted to **e = y − r** — the sign of the D term differs from the lecture,
  whose error is r − y):

```c
// e = y - r: a distance above the setpoint gives a positive speed (towards the target)
float e  = y - r;
float up = kp * e;
if (ti > 0.0f) ui = ui_1 + kp * TS / ti * (e + e_1) / 2.0f;     // trapezoid
else           ui = 0.0f;
if (ui >  U_MAX) ui =  U_MAX;                                    // anti-windup: clamp the integral
if (ui < -U_MAX) ui = -U_MAX;
float a   = tf / (tf + TS);                                       // first-order filter on the measurement
float ymf = a * ymf_1 + (1.0f - a) * y;
float ud  = (td > 0.0f) ? kp * td / TS * (ymf - ymf_1) : 0.0f;    // D on the filtered measurement, + because e = y - r
float u   = up + ui + ud;
if (u >  U_MAX) u =  U_MAX;
if (u < -U_MAX) u = -U_MAX;
ui_1 = ui; e_1 = e; ymf_1 = ymf;
App_SetSpeedCommand(u);
```

  with `U_MAX = LINMOT_MAX_SPEED_MM_S` (200 mm/s) and `TS = 0.010f`. On the first computation after a reset,
  set `ymf_1 = y` and `e_1 = e` before using them (no derivative kick).
- `App_SetSpeedCommand` writes the commanded speed (after limiting) to `REG_SPEED_COMMAND` (int16, rounded).
- Note in the code and in `firmware/README.md`: `LinMot_SetSpeed` limits the acceleration to
  `LINMOT_MAX_ACCEL_MM_S2` (2000 mm/s²). This ramp is part of the plant the step test measures.

### 3.5 Check the changes before any measurement

1. Build all control-node configurations: 0 errors, 0 warnings.
2. Flash, then with the rig set up (section 2):
   - `read_pid()` returns the defaults (1.0, 0, 0, 0.05); `set_pid(2, 0.5, 0, 0.05)` then `read_pid()` returns
     what was written.
   - Setpoint 250 is rejected (Modbus exception 3), 600 is accepted.
   - Command 4 without a stroke is refused (state stays stopped); `set_stroke(210)` then command 4 gives
     state 4; with test speed 0 nothing moves; `set_command(0)` stops.
   - **STOP**: ask the human to watch the slider. Test speed +20 mm/s in mode 4: the slider moves towards the
     target for ~10 s and stops by itself before 205 mm; `speed_cmd` reads 20 while moving. Command 0, Home.
3. Commit (one commit per subsection 3.1–3.4 is fine).

---

## 4. Measure the plant: open-loop step response

**Goal:** find K and τ of `P(s) = K·e^(−τs)/s` (lecture 11-04).
- **τ (dead time)**: the time from the step in the speed command until the measured distance starts to
  follow. It is a pure delay, not a time constant. Expected roughly 50–80 ms (sensor update 28–48 ms + 5 ms,
  MAX7407 filter, ADC every 10 ms, RS-422, controller period, LinMot ramp and drive).
- **K (gain)**: slope of the distance ramp divided by the speed step. Expected ≈ 1.0 (1 mm/s of command moves
  the distance by 1 mm/s), because the controller outputs mm/s and the LinMot moves exactly 1 µm per pulse.

### 4.1 Setup
- Rig as in section 2, **Home pressed**, stroke 210.
- Clamp the target so that the distance at the homed position is **about 750 mm** (read `distance_mm`).
  The run moves the sensor up to 150 mm closer, so the distance stays 600–750 mm (valid range, low noise).

### 4.2 Script `pc-app/step_test.py`

Write a script that, for each run:
1. Checks state `stopped`, sets stroke 210, sets test speed 0, sets command 4 and checks state 4.
2. Polls `read_fast()` as fast as possible and stores every poll: `t` (seconds, `time.perf_counter()` at the
   start of the read), `sample_count`, `distance_mm`, `voltage_v`, `linmot_mm`, `speed_cmd`.
3. After **1.0 s** of standstill (baseline), writes the test speed `v` and stores the PC time of that write as
   `t_cmd`. Keeps polling until the LinMot has travelled 150 mm (`linmot_mm ≥ 150`) or 4 s have passed, then
   writes test speed 0, waits 0.5 s, writes command 0 (stop).
4. Brings the slider back: set command 3 (calibration), target 0 (`set_cal_target(0)`), poll until
   `linmot_mm ≤ 0.1`, command 0. (The PC watchdog stops modes 3 and 4 if the PC stops polling for 1 s — keep
   polling while waiting.)
5. Saves one CSV per run: `pc-app/data/step/<date>_v<speed>_run<n>.csv` with the columns above plus a header
   comment with `t_cmd`, `v`, the poll time statistics, and the distance at the start.

Runs: **v = 50, 100 and 150 mm/s, 5 runs each** (15 runs). Ask the human to keep everyone away from the beam.
**STOP** before the first run and get confirmation that the target is clamped and SW1 is within reach.

### 4.3 Analysis script `pc-app/analyze_step.py` (the professor's graphical method, done numerically)

For each run:
1. Keep only polls where `sample_count` changed (each one is a new 10 ms distance). Times relative to `t_cmd`.
2. `y0` = mean distance during the baseline (t < 0). Noise `σ` = standard deviation during the baseline.
3. **Ramp fit:** take the part where the LinMot runs at full speed (from the first time
   `speed_cmd == v` plus 0.2 s, until the stop command). Fit a straight line `y = y_a + s·t` (least squares).
4. `K = −s / v` (minus because positive speed makes the distance smaller).
5. **τ = the time where the fitted line crosses the baseline `y0`**: `τ = (y0 − y_a) / s`. This is the
   professor's tangent method: the ramp extrapolated back to the starting level. It includes the LinMot's
   acceleration ramp (about v / 2000 s), which belongs to the plant the controller sees.
6. Plot per run: measured distance (dots), baseline, fitted ramp, the crossing point, `linmot_mm`
   converted to the expected distance `y0 − linmot_mm` (to see the pure LinMot motion), and the step time.
   Save as PNG next to the CSV.
7. Print a table: run, v, K, τ, σ, R² of the ramp fit.

Then: mean and standard deviation of K and τ over all 15 runs, and per speed. Check:
- K between 0.95 and 1.05. If not, **STOP** and report (it would mean the LinMot scale or the calibration
  curve's slope is off; the curve's absolute offset is known to be uncertain by ~5 % because the targets were
  placed with an imprecise folding ruler, which affects K through the curve's slope).
- τ similar for all three speeds (within ~10 ms). If τ grows with v by about v/4000 s, that is the
  acceleration ramp; report it.

Result of this section: **K and τ (mean ± std)**, the table, one representative plot per speed.
Commit the scripts and the data (CSV + PNG).

---

## 5. Skogestad (SIMC) tuning

Lecture 11-04. The desired closed loop is `M(s) = e^(−τs)/(Tc·s + 1)`: after a setpoint step nothing happens
for τ, then the distance moves to the new setpoint like a first-order lag with time constant **Tc**. Tc is our
only tuning knob: smaller = faster and more aggressive; standard choice **Tc = τ**, never below 0.8·τ.

For `P(s) = K·e^(−τs)/s` the SIMC table gives a **PI** controller (no D):

- `Kp = 1 / (K · (Tc + τ))`      [1/s]
- `Ti = k1 · (Tc + τ)`           [s], with `k1 = 4` (good setpoint following, little overshoot) or
  `k1 = 1.44` (faster integral action, better disturbance rejection, more overshoot) — both from the lecture.
- `Td = 0`.

Worked example (replace with your measured values): K = 1.0, τ = 0.060 s, Tc = τ:
`Tc + τ = 0.120 s`, `Kp = 1/0.120 = 8.33 1/s`, `Ti = 4 · 0.120 = 0.48 s`.

The firmware uses the **parallel form** (u = Kp·e + Kp/Ti·∫e + Kp·Td·de/dt). SIMC gives the series form; for a
PI (Td = 0) both are the same. For a PID with Td > 0 convert: `r = Td/Ti`, `Kp_par = Kp(1+r)`,
`Ti_par = Ti(1+r)`, `Td_par = Td/(1+r)` (lecture).

**Noise check before running:** sensor noise σ (from 4.3, a few mm at 600–750 mm) times Kp gives the speed
jitter at standstill: e.g. 3 mm × 8.33 = 25 mm/s. That is acceptable. If σ·Kp exceeds ~60 mm/s, report it
(the motor will buzz); the D term would make it worse.

**D-term filter (only for the PID variant in 6.2):** lecture 10-28: first-order filter on the measurement,
`Tf = 1/(2π·f_f)`, `a = Tf/(Tf + Ts)`, and check **Tf > 5·Ts = 50 ms**. Choose `f_f` from the target's speed:
the filter delays the measurement by about Tf, so a target at 250 mm/s (LinMot maximum) is seen
`250 mm/s · Tf` late; with Tf = 50 ms that is 12.5 mm. So use **Tf = 0.05 s (f_f ≈ 3.2 Hz, a = 0.833)**.

---

## 6. Closed-loop tests and fine-tuning

### 6.1 Test procedure (script `pc-app/closed_loop_test.py`)

Setup: target **clamped** so that the distance at the homed position is **about 800 mm**. Home, stroke 210.
The setpoints below then need LinMot positions 50–150 mm, inside the stroke.

For one controller variant:
1. `set_pid(...)`, setpoint 700, command 1 (running). The LinMot moves about 100 mm to reach 700 mm. Wait 3 s.
2. Record (same polling and columns as 4.2, plus the setpoint) during this **setpoint sequence**, each held
   **3 s**: 700 → 650 → 750 → 700 → 600 → 700.
3. **Ramp (moving-target) test:** setpoint ramp from 700 to 600 mm at 100 mm/s (write the setpoint every
   10 ms), hold 2 s, ramp back. A moving setpoint is equivalent to a target moving at 100 mm/s for the loop.
4. **Standstill noise test:** setpoint 700, record 10 s.
5. Command 0, Home.
Save one CSV per variant, `pc-app/data/closed_loop/<date>_<variant>.csv`.

Metrics (script `pc-app/analyze_closed_loop.py`), per setpoint step, then averaged over the steps:
- **Rise time** 10–90 % of the step.
- **Overshoot** in % of the step size.
- **Settling time** into ±5 mm of the new setpoint (and staying there).
- **Steady-state error**: mean (y − r) over the last 1 s of each hold.
- **IAE**: ∫|e|·dt over the 3 s after each step.
- **Ramp tracking**: mean and max |e| during the ramp.
- **Standstill**: std of distance and of `speed_cmd` over the 10 s.
Plot: all variants' responses to the 700 → 650 step on one figure (time 0 = step), and the ramp test.

### 6.2 Variants to test (same procedure, same day, same target position)

| ID | Controller | Kp | Ti | Td | Tf |
|---|---|---|---|---|---|
| A | SIMC PI, Tc = τ, k1 = 4 (baseline) | 1/(K·2τ) | 8τ | 0 | 0.05 |
| B | SIMC PI, Tc = τ, k1 = 1.44 | 1/(K·2τ) | 2.88τ | 0 | 0.05 |
| C | SIMC PI, Tc = 2τ (calm) | 1/(K·3τ) | 12τ | 0 | 0.05 |
| D | SIMC PI, Tc = 0.8τ (fastest allowed) | 1/(K·1.8τ) | 7.2τ | 0 | 0.05 |
| E | P only, Kp of A | 1/(K·2τ) | 0 | 0 | 0.05 |
| F | PID: A plus D, Td = τ/2 (series), converted to parallel (section 5) | | | | 0.05 |

Run each variant **3 times**. Before each variant: **STOP**, show the human the gains, get a go.
**Abort a run immediately (command 0, or SW1) if the LinMot oscillates with growing amplitude or hits a
limit.** Expected: A has little overshoot, B overshoots more but tracks the ramp better, C is slow, D is fast
with some overshoot, E has a steady ramp error, F is similar to A but noisier.

### 6.3 Fine-tuning

Start from the best of A–D. Change **one thing at a time** and repeat the 6.1 procedure:
- Too much overshoot or oscillation → increase Tc (e.g. 1.2τ, 1.5τ).
- Too slow → decrease Tc, but not below 0.8τ.
- Steady-state or ramp error too large → smaller k1 (towards 1.44).
- Speed command too noisy at standstill → larger Tc (smaller Kp), or D off.
Record every tried setting and its metrics in a table. The final choice must be justified by the numbers.

### 6.4 Make the final gains the default

Put the final Kp, Ti, Td, Tf as the register defaults (3.1), rebuild (0 warnings), flash, check `read_pid()`,
run the 6.1 procedure once more, commit.

### 6.5 Hand-moved target (qualitative, for the report)

Release the target. With the final gains and setpoint 700 mm, a person moves the target slowly back and forth
(within 600–900 mm from the sensor's start, never closer than 30 cm). Record 20 s. Describe: does it follow,
any oscillation, behaviour at the stroke ends (the LinMot stops at the soft limits; the distance then drifts).

---

## 7. Write it up for the report

Write a LaTeX file `docs/report-src/control/control.tex` (English) plus the figures as PNG in
`docs/report-src/control/figures/`, and give it to Roman; he integrates it into Overleaf. Do not edit the
Overleaf project yourself unless Roman asks.

**Style rules (Roman's report conventions):**
- The report documents the **product**, not our learning: no "we learned", no "as students". Present what the
  controller is, why it is designed this way, and the tests that prove it.
- Short, dense paragraphs; related facts in one sentence; explain each term at its first use (dead time,
  Tc, anti-windup…); no unexplained abbreviations.
- Every datasheet or lecture value with its source in parentheses, e.g. "(Skogestad tuning, lecture 11-04)".
- `\SI{}{}` for all values with units, `booktabs` tables with units in the header, `[H]` floats, labels
  `sec:ctrl-…`, `fig:ctrl-…`, `tab:ctrl-…`. Captions say what is shown, colours, conditions.
- No history ("first we tried X, then…") unless it is a test result that justifies a decision.

**Content, in this order:**
1. **Plant model.** Input speed command u [mm/s], output distance y [mm]; error convention e = y − r and why
   the gains are positive; `P(s) = K e^(−τs)/s`; where the dead time comes from (list the chain from section 4
   with typical values).
2. **Step-response measurement.** Setup (target, speeds, runs, polling, 10 ms frames), the method (ramp
   extrapolated to the baseline), one figure with a representative run and the fit, a table with K and τ per
   speed (mean ± std), and the final K and τ.
3. **Skogestad tuning.** Desired closed loop M(s), Tc choice, the formulas, the numbers, the noise check.
4. **Implementation.** The discrete PID as a listing (from `pid_controller.c`, with line numbers), the
   per-sample execution (Ts = 10 ms), anti-windup, D on the filtered measurement with the filter choice
   (Tf, a, Tf > 5Ts), output and acceleration limits, gains as Modbus registers.
5. **Closed-loop tests.** Procedure, the comparison table of variants A–F with all metrics, the overlay figure
   of step responses, the ramp figure, and the fine-tuning table.
6. **Result and limitations.** Final gains, achieved rise/settling time and tracking error; limits: maximum
   speed 200 mm/s and acceleration 2 m/s² (a faster target outruns the servo), valid distance range 176–1150 mm
   of the curve, setpoint 300–1000 mm, below 17 cm the sensor clips and below 9 cm it folds back (with the
   setpoint ≥ 300 mm the controller still backs away; closer than ~6 cm is not handled and relies on the
   mechanical stop), the curve's absolute offset uncertainty (~5 %) until a precise reference measurement is
   made.

Also update `docs/report-notes.md` (the "Open: `PID_PERIOD_MS`" item is done) and `firmware/README.md`
(controller section, registers, modes).

---

## 8. Checklist (tick in your final message to the human)

- [ ] Started from Roman's pushed branch, own branch created, task ID known.
- [ ] 3.1 registers, 3.2 running zero/limits, 3.3 open-loop mode, 3.4 PID — built with 0 warnings, flashed,
      3.5 checks passed.
- [ ] 4: 15 step runs recorded, K and τ with mean ± std, plots, data committed.
- [ ] 5: SIMC gains computed for the measured K and τ, noise check done.
- [ ] 6: variants A–F tested 3× each, metrics table, fine-tuning table, final gains as defaults, re-tested.
- [ ] 6.5 hand-moved target recorded.
- [ ] 7: `docs/report-src/control/control.tex` + figures given to Roman; docs updated.
- [ ] Nothing pushed without the human's OK; no force-push; no full-chip erase.
