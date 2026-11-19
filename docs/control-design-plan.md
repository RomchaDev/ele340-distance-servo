# Control design plan: step response, Skogestad tuning, PID fine-tuning, report

**Audience: an AI coding agent (Claude) working for an ELE340 team member.** Follow this plan step by step.
Do not skip steps, do not improvise designs that differ from this plan, and stop at every **STOP** to get
the human's confirmation. When something does not match this plan (a file, a register, a value), stop and
tell the human instead of guessing.

Written 2026-11-19 by Roman's Claude session, which built and tested the firmware, the PC app and the rig.

**Who does what.** A team member (the human) is at the rig for every lab step: they plug cables, press
Home, clamp and move the target, watch the slider and keep a finger near the emergency stop SW1. You
(the agent) write the code, build, flash, run the scripts, analyse the data and write the report text.
Before every motion, tell the human in one or two plain sentences what will move, how far and how fast,
and wait for "go". Never start motion without that answer.

**Files in this package** (this plan is shared as a zip): `control-design-plan.md` (this file) and
`lectures/` with the course lectures the plan is based on (see 1.5). Copy the lectures somewhere outside
the repository; do not commit them.

---

**Status 2026-11-19 (afternoon): sections 3.1–3.3 and the step-test tooling of section 4 are done.**
The control node has open-loop mode 4, the registers 52–63 as in 3.1, and in addition a **recorder**
(registers 64–187; the missed-deadline counters moved to 188 + OP_ID): the control node stores one sample per
10 ms frame with its own 1 ms tick and the PC uploads it, so the FT232R latency no longer matters for the
measurement (`docs/communication.md`, `firmware/README.md`). Instead of `step_test.py` / `analyze_step.py`
(4.2, 4.3) use the GUI `pc-app/step_app.py` (PySide6 + pyqtgraph, tool API on port 8771) and
`pc-app/step_fit.py`; it runs the test, uploads, fits K, τ, T and compares runs. Simulation showed that with
the sensor noise only K and **θ = τ + T** are determined (the split is not), so the design uses θ (+ Ts/2).
Still to do: 3.4 (PID), the measurements of 4, and sections 5–7.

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
5. Read the lectures in the `lectures/` folder of the zip (ELE340 autumn 2026, Canvas). This plan follows
   them; cite them in the report by date and title, e.g. "(lecture 11-04, Skogestad tuning example)".

   | File | Use it for |
   |---|---|
   | `10-28 - Control system overview and discrete PID.pdf` | loop structure, discrete PID equations, trapezoid integral, D on filtered measurement, filter constant a = Tf/(Tf+Ts), Tf > 5·Ts (handwritten slides: read them as images) |
   | `10-28 - About the linear motor (slides).pdf` | how the LinMot synchronous linear motor works: slider with permanent magnets, stator with windings and position sensors (Norwegian) |
   | `11-04 - Skogestad PID tuning and exam review.pdf` | SIMC method, the model K·e^(−τs)/s, measuring K and τ from the open-loop step, Tc = τ, series → parallel conversion (handwritten slides: read them as images) |
   | `11-04 - Skogestad tuning example.pdf` | worked example (K = 1, τ = 0.5 → Kp = 1, Ti = 4 or 1.44), k1 = 4 vs 1.44 (Norwegian text) |
   | `10-14 - Distance sensor, SCF filtering and TIM4 setup.pdf` | sensor timing and the switched-capacitor filter: parts of the dead time |

   If anything in a lecture contradicts this plan, the lecture wins for the theory: **STOP** and tell the
   human what differs.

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
| 60, 61 | `REG_PID_B` | R/W float | setpoint weight b, 0 … 1 (3.4; 1 = no setpoint filter) |
| 62 | `REG_TEST_SPEED` | R/W int16 (two's complement) | open-loop test speed [mm/s], −200 … +200 |
| 63 | `REG_SPEED_COMMAND` | R only, int16 | the speed the firmware currently commands to the LinMot [mm/s] |
| 64 + OP_ID | `REG_MISSED_DEADLINES` | R | unchanged meaning, new start address |

Floats are stored like the curve: **high word first** (see `REG_CURVE_OFFSET` and `float_to_regs` in
`pc-app/servo_link.py`). Mark the float halves writable without a validator (like the curve coefficients);
the PID sanitises the values (3.4). Defaults in the register table: Kp = 1.0, Ti = 0, Td = 0, Tf = 0.05,
b = 1.0. Encode the float defaults as their two 16-bit halves.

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
`REG_PID_B = 60`, `REG_TEST_SPEED = 62`, `REG_SPEED_COMMAND = 63`, `COMMAND_OPEN_LOOP = 4`, and
`4: "open loop"` in `STATE_NAMES`). Add methods:

```python
    def set_pid(self, kp, ti, td, tf, b=1.0):
        with self._lock:
            self._dev.write_registers(REG_PID_KP, float_to_regs(kp) + float_to_regs(ti) + float_to_regs(td) +
                                      float_to_regs(tf) + float_to_regs(b))

    def read_pid(self):
        """(kp, ti, td, tf, b)"""
        r = self._read(REG_PID_KP, 10)
        return tuple(regs_to_float(r[i], r[i + 1]) for i in range(0, 10, 2))

    def set_setpoint(self, mm):
        self._write(REG_SETPOINT, int(round(mm)))

    def set_test_speed(self, mm_s):
        self._write(REG_TEST_SPEED, int(round(mm_s)) & 0xFFFF)

    def read_fast(self):
        """Registers 3..21 and 63 in two reads: distance, voltage, sample counter, LinMot position, speed."""
        a = self._read(3, 19)        # 3..21
        b = self._read(REG_SPEED_COMMAND, 1)
        return {"distance_mm": signed16(a[0]), "state": a[2], "voltage_v": a[16] / 10000.0,
                "sample_count": a[17], "linmot_mm": signed16(a[18]) / 10.0, "speed_cmd": signed16(b[0])}
```

(`a[k]` is register `3 + k`.) If one read of 3..63 is simpler and fast enough (61 registers ≈ 11 ms at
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
- Read Kp, Ti, Td, Tf, b from the registers on every computation (so the PC can change them live).
  Sanitise: a NaN or negative value counts as 0; Ti = 0 means no integral, Td = 0 means no derivative;
  b is limited to 0 … 1, and a NaN b counts as 1.
- Not running, e-stop, or distance timeout: set the reset flag (so every start is bumpless), command
  speed 0, return.
- The algorithm (lecture 10-28, adapted to **e = y − r** — the sign of the D term differs from the lecture,
  whose error is r − y). Two additions to the lecture's PID, both found necessary by simulating the loop with
  the speed and acceleration limits (5.8):
  - **Anti-windup by conditional integration**: the integral is not updated while the output is saturated
    and the error would push it further into saturation. A plain clamp of the integral at ±200 mm/s lets it
    wind up during every large step: simulated overshoot 50 % on a 50 mm step, with conditional integration
    10 %.
  - **Setpoint weight b by a setpoint prefilter**: the PI has a zero at s = −1/Ti, which gives ~30 %
    overshoot after small setpoint steps even without saturation. Filtering the setpoint with
    `F(s) = (b·Ti·s + 1)/(Ti·s + 1)` cancels part of the zero (b = 1: no filter; b = 0: the full zero is
    cancelled). It is the textbook "setpoint weighting" written as a filter, because the usual form
    `Kp·(y − b·r)` would need the integral to hold `Kp·(1 − b)·r` ≈ thousands of mm/s with our absolute
    distances. **The prefilter changes only the response to setpoint changes; how the loop follows a moving
    target (S(s)) stays the same.** Default b = 1.

```c
// Discrete PID, called once per new distance y [mm]; r = setpoint [mm]; output u = speed [mm/s].
// e = y - r: a distance above the setpoint gives a positive speed (towards the target).
if (reset) {                                    // first sample after start: no jump, no derivative kick
    ui_1 = 0.0f; rx_1 = r; ymf_1 = y; e_1 = y - r; reset = false;
}
float c   = (ti > 0.0f) ? ti / (ti + TS) : 0.0f;                 // setpoint prefilter (b*Ti*s+1)/(Ti*s+1)
float rx  = c * rx_1 + (1.0f - c) * r;                            // lag part, time constant Ti
float rf  = b * r + (1.0f - b) * rx;                              // b = 1: rf = r
float e   = y - rf;
float up  = kp * e;
float a   = tf / (tf + TS);                                       // first-order filter on the measurement
float ymf = a * ymf_1 + (1.0f - a) * y;
float ud  = (td > 0.0f) ? kp * td / TS * (ymf - ymf_1) : 0.0f;    // D on the filtered measurement, + because e = y - r
float ui  = 0.0f;
if (ti > 0.0f) {
    ui = ui_1 + kp * TS / ti * (e + e_1) / 2.0f;                  // trapezoid
    float u_try = up + ui + ud;
    bool  pushing_out = (u_try > U_MAX && e > 0.0f) || (u_try < -U_MAX && e < 0.0f);
    if (pushing_out) ui = ui_1;                                   // anti-windup: conditional integration
    if (ui >  U_MAX) ui =  U_MAX;                                 // and a hard bound
    if (ui < -U_MAX) ui = -U_MAX;
}
float u = up + ui + ud;
if (u >  U_MAX) u =  U_MAX;
if (u < -U_MAX) u = -U_MAX;
ui_1 = ui; e_1 = e; ymf_1 = ymf; rx_1 = rx;
App_SetSpeedCommand(u);
```

  with `U_MAX = LINMOT_MAX_SPEED_MM_S` (200 mm/s) and `TS = 0.010f`. All state variables are `static float`
  in `pid_controller.c`; `reset` is a `static bool`, true at power-up.
- `App_SetSpeedCommand` writes the commanded speed (after limiting) to `REG_SPEED_COMMAND` (int16, rounded).
- Note in the code and in `firmware/README.md`: `LinMot_SetSpeed` limits the acceleration to
  `LINMOT_MAX_ACCEL_MM_S2` (2000 mm/s²). This ramp is part of the plant the step test measures.

### 3.5 Check the changes before any measurement

1. Build all control-node configurations: 0 errors, 0 warnings.
2. Flash, then with the rig set up (section 2):
   - `read_pid()` returns the defaults (1.0, 0, 0, 0.05, 1.0); `set_pid(2, 0.5, 0, 0.05, 0.5)` then
     `read_pid()` returns what was written.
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
5. **τ_total = the time where the fitted line crosses the baseline `y0`**: `τ_total = (y0 − y_a) / s`. This
   is the professor's tangent method: the ramp extrapolated back to the starting level, measured from the
   speed command `t_cmd`. It contains the LinMot's acceleration ramp (the firmware ramps the speed at
   2000 mm/s², which shifts the extrapolated line by `v / (2·2000)` s: 12.5 ms at 50 mm/s, 37.5 ms at 150 mm/s).
6. **τ = the dead time without the acceleration ramp** (this is the value for the model and the tuning):
   fit a second straight line to the commanded LinMot position, `p(t) = linmot_mm`, over the same time
   window, and find where it crosses 0: `t_p`. Then `τ = τ_total − t_p`. Reason: `linmot_mm` is the firmware's
   own pulse count, so `t_p` holds the acceleration ramp and the PC's write delay, and the difference holds
   only what happens after the pulses: drive, slider, sensor, filter, ADC, RS-422 and the curve conversion.
   The acceleration limit is a saturation (it only matters for large speed changes), not a linear delay, so it
   stays out of the linear model; section 5.6 adds it to the simulation instead.
   τ must come out the same for all three speeds (± ~5 ms). If it grows with v, **STOP** and report.
7. Plot per run: measured distance (dots), baseline, fitted ramp, the crossing point, `y0 − linmot_mm`
   (the commanded motion converted to distance) with its fitted line and crossing `t_p`, and the step time.
   Save as PNG next to the CSV.
8. Print a table: run, v, K, τ_total, t_p, τ, σ, R² of the ramp fit.

The PC timestamps the polls, so each time has an uncertainty of about one poll period (3–5 ms). Averaging
15 runs reduces it; report τ as mean ± standard deviation.

Then: mean and standard deviation of K and τ over all 15 runs, and per speed. Check:
- K between 0.95 and 1.05. If not, **STOP** and report (it would mean the LinMot scale or the calibration
  curve's slope is off; the curve's absolute offset is known to be uncertain by ~5 % because the targets were
  placed with an imprecise folding ruler, which affects K through the curve's slope).
- τ similar for all three speeds (see step 6).

**Design dead time.** The PID computes a new speed once per distance sample and holds it for Ts = 10 ms
(a zero-order hold). A hold delays the signal by Ts/2 on average, so the tuning uses
**`τ_d = τ + Ts/2 = τ + 0.005 s`**. Everywhere in sections 5 and 6, "τ" in a formula means τ_d.

Result of this section: **K and τ (mean ± std)**, the table, one representative plot per speed.
Commit the scripts and the data (CSV + PNG).

---

## 5. Model, Skogestad (SIMC) tuning and the closed-loop equations

Lecture 11-04 (SIMC table and example), lecture 10-28 (loop structure, discrete PID, D filter); both are in
the `lectures/` folder next to this plan. Do every derivation below with **your measured K and τ_d**, put the
numbers into a script `pc-app/control_model.py` (5.7) so nothing is calculated by hand, and copy the
equations into the report (section 7). The worked numbers in this section use **K = 1.0 and τ_d = 0.060 s**
only as an example; replace them.

### 5.1 Signals and block diagram

| Symbol | Meaning | Unit |
|---|---|---|
| r | setpoint distance | mm |
| y | measured distance sensor → target | mm |
| e = y − r | control error (firmware convention) | mm |
| u | speed command to the LinMot, positive = towards the target | mm/s |
| p | LinMot position, positive = towards the target | mm |
| d | target position change (the target moved away = positive) | mm |
| K | plant gain (distance change per mm of LinMot travel) | – (≈ 1) |
| τ_d | dead time used for the design (4.3) | s |
| Ts | controller sample time, 0.010 | s |

Block diagram (draw it as a figure for the report, see 7):

```
 r ──►(−)──► e = y − r ──► C(s) ──► u ──► LinMot: p = u/s ──► ×K ──► e^(−τs) ──►(−)──►(+)──► y
       ▲  (+ from y)                                                        ▲      ▲
       │                                                         (minus: K·p)  │ d (target motion)
       └──────────────────────────────────── y ────────────────────────────────┘
```

### 5.2 The plant (open loop, from the physics)

The sensor rides on the LinMot. When the LinMot moves p mm towards the target, the distance drops by K·p,
and the sensor chain reports it τ later. When the target moves d mm away, the distance grows by d:

`y(t) = y_0 + d(t) − K·p(t − τ)`,  with `dp/dt = u`  →  in the Laplace domain (deviation from y_0):

**`Y(s) = D(s) − P(s)·U(s)`,  with  `P(s) = K·e^(−τs) / s`**

`1/s` is the LinMot (speed in, position out: an integrator), K the scale, `e^(−τs)` the dead time.

### 5.3 Why positive gains work with e = y − r (the sign, derived once)

The controller is `U(s) = C(s)·E(s) = C(s)·(Y(s) − R(s))`. Insert it into 5.2:

`Y = D − P·C·(Y − R)`  →  `Y·(1 + P·C) = P·C·R + D`  →

**`Y(s) = T(s)·R(s) + S(s)·D(s)`,  with  `L(s) = C(s)·P(s)`,  `T(s) = L/(1 + L)`,  `S(s) = 1/(1 + L)`**

This is exactly the standard negative-feedback loop of the lecture (e = r − y, plant +P). The two minus
signs (the error convention and "positive speed shortens the distance") cancel. So the textbook formulas
apply unchanged with **K > 0 and positive Kp, Ti, Td**.
- `L(s)` = **open-loop transfer function** (controller times plant, loop cut open).
- `T(s)` = **closed-loop transfer function** from setpoint to distance.
- `S(s)` = **sensitivity**: how a target movement d shows up in the distance (and in the error, since
  e = y − r = S·d when r is constant).

### 5.4 The controller

Parallel PI (what the firmware runs, 3.4) in the Laplace domain:

**`C(s) = Kp·(1 + 1/(Ti·s)) = Kp·(Ti·s + 1)/(Ti·s)`**

With the D term on the filtered measurement (variant F only): for the loop (L, S, stability) it counts like
a D term on the error: `C(s) = Kp·(1 + 1/(Ti·s) + Td·s/(Tf·s + 1))`. For setpoint steps it does not act
(no derivative kick), so in T(s) only the PI part acts on r; say this in the report and use the PI form in T.

Discrete form (the firmware, Ts = 10 ms): P part `Kp·e_k`; I part with the trapezoid rule
`ui_k = ui_(k−1) + Kp·Ts/Ti·(e_k + e_(k−1))/2`; filter `ymf_k = a·ymf_(k−1) + (1 − a)·y_k` with
`a = Tf/(Tf + Ts)` (backward-Euler form of `1/(Tf·s + 1)`); D part `Kp·Td/Ts·(ymf_k − ymf_(k−1))`.

### 5.5 SIMC: where the formulas come from (derive this in the report, it is short)

SIMC (Skogestad) chooses the closed loop it wants and solves for the controller. Desired closed loop:

**`M(s) = e^(−τs) / (Tc·s + 1)`** — after a setpoint step nothing happens for τ (cannot be avoided), then y
moves like a first-order lag with time constant **Tc** (the only tuning knob).

Solve `T = L/(1 + L) = M` for C: `C = M / (P·(1 − M))`. Use `e^(−τs) ≈ 1 − τs` **only in `1 − M`**:

`1 − M = (Tc·s + 1 − e^(−τs))/(Tc·s + 1) ≈ (Tc + τ)·s/(Tc·s + 1)`

`C = [e^(−τs)/(Tc·s + 1)] · [s/(K·e^(−τs))] · [(Tc·s + 1)/((Tc + τ)·s)] = 1/(K·(Tc + τ))`

So the plant needs only a P controller with **`Kp = 1/(K·(Tc + τ))`**. SIMC then adds integral action so a
disturbance is removed (lecture 11-04, table for the integrating process with dead time):

- **`Kp = 1 / (K·(Tc + τ))`**   [1/s]
- **`Ti = k1·(Tc + τ)`**   [s], **k1 = 4** (standard, little overshoot) or **k1 = 1.44** (lecture example:
  faster removal of disturbances, more overshoot after setpoint steps)
- **`Td = 0`**
- **Tc = τ** is the standard choice ("fast and robust"); never below about 0.8·τ.

Worked example: K = 1.0, τ_d = 0.060 s, Tc = τ_d → `Tc + τ = 0.120 s`, **Kp = 8.33 1/s, Ti = 0.48 s**.
(Lecture example check: K = 1, τ = 0.5, Tc = τ gives Kp = 1, Ti = 4 with k1 = 4 and Ti = 1.44 with k1 = 1.44,
the same numbers as in "Skogestad tuning example". Run this check in `control_model.py` as a unit test.)

**Why integral action matters here (moving target):** the target moved by hand is a ramp, `d(t) = v_t·t`,
`D(s) = v_t/s²`. Final-value theorem on `E = S·D` with r constant:
`e_∞ = lim(s→0) s·S(s)·v_t/s² = lim(s→0) v_t / (s·(1 + L(s)))`.
- P only: `s·L(s) → K·Kp`, so **`e_∞ = v_t/(K·Kp)`**. Example: v_t = 100 mm/s, Kp = 8.33 → 12 mm lag.
- PI: `s·L(s) → ∞` (L has 1/s²), so **`e_∞ = 0`** — a constant-speed target is followed without lag.
- A setpoint step: `e_∞ = 0` already with P only (the plant is an integrator).
Variant E (P only) in 6.2 checks this on the rig: its ramp error must be close to v_t/(K·Kp).

### 5.6 The loop with the SIMC PI inserted (the equations for the report)

Insert C (5.4) and P (5.2):

**`L(s) = K·Kp·(Ti·s + 1)·e^(−τs) / (Ti·s²)`**

**`T(s) = K·Kp·(Ti·s + 1)·e^(−τs) / (Ti·s² + K·Kp·(Ti·s + 1)·e^(−τs))`**

**`S(s) = Ti·s² / (Ti·s² + K·Kp·(Ti·s + 1)·e^(−τs))`**

With the SIMC values (θ = Tc + τ, K·Kp = 1/θ, Ti = k1·θ): `L(s) = (k1·θ·s + 1)·e^(−τs) / (k1·θ²·s²)`.

**Closed-loop poles** (characteristic equation `Ti·s² + K·Kp·(Ti·s + 1)·e^(−τs) = 0`): the dead time makes it
infinite-order, so replace it with the first-order Padé approximation `e^(−τs) ≈ (1 − τs/2)/(1 + τs/2)`.
Multiplying out gives the cubic

`(Ti·τ/2)·s³ + Ti·(1 − K·Kp·τ/2)·s² + K·Kp·(Ti − τ/2)·s + K·Kp = 0`

Solve it with `numpy.roots`; all roots must have negative real parts. Report the poles, their damping
ratio `ζ = −Re/|p|` for the complex pair, and the zero of T at `s = −1/Ti`.

**Frequency response and stability margins** (s = jω):

- `|L(jω)| = K·Kp·sqrt(1 + (ω·Ti)²) / (Ti·ω²)`
- `∠L(jω) = −180° + arctan(ω·Ti) − ω·τ` (ω·τ in radians, convert to degrees)
- **Crossover** ω_c: solve `|L(jω_c)| = 1` numerically (`scipy.optimize.brentq`).
- **Phase margin** `PM = 180° + ∠L(jω_c) = arctan(ω_c·Ti) − ω_c·τ` (in degrees).
- **Phase crossover** ω_180: solve `arctan(ω·Ti) = ω·τ` (ω > ω_c). **Gain margin** `GM = 1/|L(jω_180)|`
  (also in dB: 20·log10 GM).
- **Delay margin** `DM = PM [rad] / ω_c`: how much extra dead time the loop tolerates before it becomes
  unstable. Compare it with the uncertainty of τ from 4.3.

Expected values (they depend only on Tc/τ and k1, not on K and τ themselves; ω_c and DM scale with 1/τ and τ;
example numbers for τ_d = 0.060 s):

| Variant (6.2) | Tc | k1 | ω_c·τ | PM | GM | DM/τ | ω_c, DM at τ = 60 ms |
|---|---|---|---|---|---|---|---|
| A | τ | 4 | 0.51 | 47° | 2.96 (9.4 dB) | 1.6 | 8.6 rad/s, 95 ms |
| B | τ | 1.44 | 0.58 | 26° | 2.54 (8.1 dB) | 0.8 | 9.7 rad/s, 46 ms |
| C | 2τ | 4 | 0.34 | 57° | 4.54 (13.1 dB) | 2.9 | 5.7 rad/s, 173 ms |
| D | 0.8τ | 4 | 0.57 | 44° | 2.65 (8.5 dB) | 1.3 | 9.5 rad/s, 80 ms |
| E (P only) | τ | – | 0.50 | 61° | 3.14 (9.9 dB) | 2.1 | 8.3 rad/s, 128 ms |

Your `control_model.py` must reproduce this table with K = 1 and τ = 0.06 (unit test), then print it for
the measured values. **Variant B has only 26° phase margin**: expect clear overshoot and some ringing
after setpoint steps; it is in the test list to show the trade-off, not as a candidate unless it measures well.
Typical targets for a robust loop: PM ≥ 45°, GM ≥ 2 (6 dB).

**Bandwidth.** ω_c is roughly the closed-loop bandwidth: target movements slower than ω_c/(2π) ≈ 1.4 Hz
(variant A) are followed; faster ones are not.

### 5.7 Script `pc-app/control_model.py`

One script, run with the measured values: `python control_model.py --K 1.00 --tau 0.065`. It:
1. Computes Kp, Ti, b for variants A–G (and the series→parallel conversion for F, 5.9), prints them.
2. Computes ω_c, PM, ω_180, GM, DM, the Padé poles and ζ for each variant (5.6), prints a table
   (b does not change L, so G has A's margins).
3. Plots the Bode diagram of L (magnitude in dB and phase) for A–F with the margins marked → `bode.png`.
4. Simulates the closed loop for each variant (5.8): the setpoint step 700 → 650 mm, the 100 mm/s ramp, and
   the step with the linear model only (no saturation) vs with saturation → `sim_steps.png`, `sim_ramp.png`.
   Also plots M(s)'s step response (dead time τ, then first-order with Tc) on the same axes as variant A:
   the comparison shows how close the PI loop is to the SIMC target.
5. Has a `--selftest` that checks the lecture example (K = 1, τ = 0.5 → Kp = 1, Ti = 4) and the margin
   table above (A: PM 46.9°, GM 2.96 within ±0.1).
Save the figures in `pc-app/data/model/`. Commit the script and the figures.

### 5.8 Simulation of the real loop (same code as the firmware)

The linear equations do not contain the speed limit (±200 mm/s), the acceleration limit (2000 mm/s²) and
the 10 ms sampling. A step of 50 mm with Kp = 8.33 asks for 417 mm/s at first, so the speed saturates and
the real response differs from T(s). Simulate both and compare them with the measurement in 6.6:

```python
import numpy as np

def simulate(K, tau, kp, ti, td=0.0, tf=0.05, b=1.0, r=lambda t: 650.0, d=lambda t: 0.0, y0=700.0,
             t_end=3.0, saturate=True, noise_mm=0.0, dt=0.001, ts=0.010, v_max=200.0, a_max=2000.0, seed=0):
    """Closed loop like the firmware (3.4): y = y0 + d - K*p(t - tau); the PID runs every ts on the newest y;
    the LinMot ramps its speed towards u at a_max and moves p. saturate=False removes both limits (linear loop).
    Returns t, y, r, u, p as arrays."""
    rng = np.random.default_rng(seed)
    n, nd, nts = int(t_end / dt), int(round(tau / dt)), int(round(ts / dt))
    big = v_max if saturate else float("inf")
    t = np.arange(n) * dt
    p = np.zeros(n); y = np.zeros(n); u_log = np.zeros(n); r_log = np.zeros(n)
    v = u = ui1 = e1 = ymf1 = rx1 = 0.0
    reset = True
    for i in range(n):
        y[i] = y0 + d(t[i]) - K * (p[i - nd] if i >= nd else 0.0)
        r_log[i] = r(t[i])
        if i % nts == 0:                                   # new distance sample -> PID, same code as the firmware
            ym = y[i] + (rng.normal(0.0, noise_mm) if noise_mm > 0 else 0.0)
            rr = r_log[i]
            if reset:
                ui1, rx1, ymf1, e1, reset = 0.0, rr, ym, ym - rr, False
            c = ti / (ti + ts) if ti > 0 else 0.0
            rx = c * rx1 + (1.0 - c) * rr
            rf = b * rr + (1.0 - b) * rx
            e = ym - rf
            up = kp * e
            a = tf / (tf + ts)
            ymf = a * ymf1 + (1.0 - a) * ym
            ud = kp * td / ts * (ymf - ymf1) if td > 0 else 0.0
            ui = 0.0
            if ti > 0:
                ui = ui1 + kp * ts / ti * (e + e1) / 2.0
                u_try = up + ui + ud
                if (u_try > big and e > 0) or (u_try < -big and e < 0):
                    ui = ui1                               # conditional integration
                ui = max(-big, min(big, ui))
            u = max(-big, min(big, up + ui + ud))
            ui1, e1, ymf1, rx1 = ui, e, ymf, rx
        if saturate:                                       # LinMot_SetSpeed: acceleration limit
            v += max(-a_max * dt, min(a_max * dt, u - v))
        else:
            v = u
        p[i] = (p[i - 1] if i else 0.0) + v * dt
        u_log[i] = u
    return t, y, r_log, u_log, p
```

Check the simulator before trusting it: with `saturate=False`, a tiny step (1 mm) must match the step
response of T(s) computed another way (e.g. `scipy.signal` with a 3rd-order Padé delay); the final value
must be exactly the setpoint; with `ti=0` and `d = lambda t: 100*t` the ramp error must settle at
100/(K·Kp) (5.5).

### 5.9 PID variant, noise and the D filter

The firmware uses the **parallel form** (u = Kp·e + Kp/Ti·∫e + Kp·Td·de/dt). SIMC gives the series form; for a
PI (Td = 0) both are the same. For a PID with Td > 0 convert (lecture 11-04): `ρ = Td/Ti`,
`Kp_par = Kp·(1 + ρ)`, `Ti_par = Ti·(1 + ρ)`, `Td_par = Td/(1 + ρ)`.

**Noise check before running:** sensor noise σ (from 4.3, a few mm at 600–750 mm) times Kp gives the speed
jitter at standstill: e.g. 3 mm × 8.33 = 25 mm/s. That is acceptable. If σ·Kp exceeds ~60 mm/s, report it
(the motor will buzz); the D term makes it worse by about a factor Td/Ts·(1 − a) per sample step.

**D-term filter (only for variant F):** lecture 10-28: first-order filter on the measurement,
`Tf = 1/(2π·f_f)`, `a = Tf/(Tf + Ts)`, and check **Tf > 5·Ts = 50 ms**. Choose `f_f` from the target's speed:
the filter delays the measurement by about Tf, so a target at 200 mm/s (the firmware's speed limit) is seen
`200 mm/s · Tf` late; with Tf = 50 ms that is 10 mm. So use **Tf = 0.05 s (f_f ≈ 3.2 Hz, a = 0.833)**.
The filter adds phase lag inside the loop only through the D term; compute F's margins with the full C(s)
from 5.4 in `control_model.py` and report them.

---

## 6. Closed-loop tests and fine-tuning

### 6.1 Test procedure (script `pc-app/closed_loop_test.py`)

Setup: target **clamped** so that the distance at the homed position is **about 800 mm**. Home, stroke 210.
The setpoints below then need LinMot positions 50–150 mm, inside the stroke.

For one controller variant:
1. `set_pid(...)`, setpoint 700, command 1 (running). The LinMot moves about 100 mm to reach 700 mm. Wait 3 s.
2. Record (same polling and columns as 4.2, plus the setpoint) during this **setpoint sequence**, each held
   **3 s**: 700 → 690 → 700 → 650 → 750 → 700 → 600 → 700 (small steps of 10 mm stay linear; steps of 50 and
   100 mm saturate the speed, see 5.8).
3. **Ramp (moving-target) test:** set b = 1 (`set_pid` with the same gains and b = 1), then a setpoint ramp
   from 700 to 600 mm at 100 mm/s (write the setpoint every 10 ms), hold 2 s, ramp back; afterwards restore the
   variant's b. Why b = 1: with b = 1 the error is `E = −S·R`, the same transfer function S as for a moving
   target (`E = S·D`, 5.3), so a setpoint ramp at 100 mm/s tests exactly how a target moving at 100 mm/s is
   followed. With b < 1 the setpoint would also pass the prefilter, which a moving target does not.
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
Plot: all variants' responses to the 700 → 690 and 700 → 650 steps on one figure each (time 0 = step), and
the ramp test.

### 6.2 Variants to test (same procedure, same day, same target position)

τ means τ_d (4.3). Tf = 0.05 s for all.

| ID | Controller | Kp | Ti | Td | b |
|---|---|---|---|---|---|
| A | SIMC PI, Tc = τ, k1 = 4 (baseline) | 1/(K·2τ) | 8τ | 0 | 1 |
| B | SIMC PI, Tc = τ, k1 = 1.44 | 1/(K·2τ) | 2.88τ | 0 | 1 |
| C | SIMC PI, Tc = 2τ (calm) | 1/(K·3τ) | 12τ | 0 | 1 |
| D | SIMC PI, Tc = 0.8τ (fastest allowed) | 1/(K·1.8τ) | 7.2τ | 0 | 1 |
| E | P only, Kp of A | 1/(K·2τ) | 0 | 0 | 1 |
| F | PID: A plus D, Td = τ/2 (series), converted to parallel (5.9) | | | | 1 |
| G | A with setpoint weight | as A | as A | 0 | 0.5 |

**Expected results** from the simulation (5.8) with K = 1, τ_d = 0.065 s (your `control_model.py` gives the
values for your K and τ_d; put both "simulated" and "measured" in the comparison table):

| ID | Kp [1/s] | Ti [s] | 10 mm step: overshoot, settling (±1 mm) | 50 mm step: overshoot, settling (±5 mm) | 100 mm/s ramp: max \|e\|, final e |
|---|---|---|---|---|---|
| A | 7.69 | 0.52 | 35 %, 0.72 s | 10 %, 0.67 s | 13 mm, 0 |
| B | 7.69 | 0.19 | 80 %, 0.84 s | 19 %, 0.92 s | 13 mm, 0 |
| C | 5.13 | 0.78 | 20 %, 1.13 s | 10 %, 1.24 s | 17 mm, 0 |
| D | 8.55 | 0.47 | 42 %, 0.61 s | 12 %, 0.62 s | 13 mm, 0 |
| E | 7.69 | – | 6 %, 0.22 s | 4 %, 0.36 s | 14 mm, **13 mm** (= v_t/(K·Kp)) |
| G | 7.69 | 0.52 | 0 %, 0.44 s | 0 %, 0.94 s | as A (ramp runs with b = 1) |

What this means: the P controller (E) answers setpoint steps best but follows a moving target with a constant
lag; the PI variants remove the lag (the reason for the I term, 5.5) at the price of overshoot after setpoint
steps; the setpoint weight (G) removes that overshoot without changing the moving-target behaviour. Large
steps are limited by the 200 mm/s speed limit (a 50 mm step cannot be faster than ~0.25 s).

Run each variant **3 times**. Before each variant: **STOP**, show the human the gains, get a go.
**Abort a run immediately (command 0, or SW1) if the LinMot oscillates with growing amplitude or hits a
limit.** If a measured overshoot is much larger than simulated (e.g. A above 60 % on the 10 mm step), the
real dead time is larger than τ_d: **STOP** and report before testing B and D.

### 6.3 Fine-tuning

Start from the best of A–D (judge by the moving-target ramp and the standstill noise first, since following
the target is the product's job; then by the steps). Change **one thing at a time**, simulate it first
with `control_model.py`, then repeat the 6.1 procedure:
- Too much oscillation, or ringing after a step → increase Tc (e.g. 1.2τ, 1.5τ).
- Too slow → decrease Tc, but not below 0.8τ.
- Ramp error recovers too slowly → smaller k1 (towards 1.44), check the phase margin stays ≥ 35°.
- Overshoot after setpoint steps → lower b (0.7, 0.5, 0.3); it does not change the moving-target response.
- Speed command too noisy at standstill → larger Tc (smaller Kp), or D off.
Record every tried setting with its simulated and measured metrics in a table. The final choice must be
justified by the numbers.

### 6.4 Make the final gains the default

Put the final Kp, Ti, Td, Tf, b as the register defaults (3.1), rebuild (0 warnings), flash, check
`read_pid()`, run the 6.1 procedure once more, commit.

### 6.5 Hand-moved target (qualitative, for the report)

Release the target. With the final gains and setpoint 700 mm, a person moves the target slowly back and forth
(within 600–900 mm from the sensor's start, never closer than 30 cm). Record 20 s. Describe: does it follow,
any oscillation, behaviour at the stroke ends (the LinMot stops at the soft limits; the distance then drifts).

### 6.6 Model versus measurement (validates the model of section 5)

For the final variant and for A and E, overlay on one figure each:
1. the measured response (mean of the 3 runs, time 0 = setpoint change),
2. the simulation of 5.8 with the measured K, τ_d and the same gains and setpoints (with the limits),
3. the linear T(s) response (simulation with `saturate=False`), and
4. for A: the SIMC target M(s) (τ_d dead time, then first-order with Tc).
Do it for the 10 mm step (linear region), the 50 mm step (saturated) and the ramp. Compute the metrics of
6.1 for "measured" and "simulated" in one table. Agreement within ~20 % in overshoot and settling time means
the model `K·e^(−τs)/s` plus the limits describes the servo. If it does not agree, find the reason before
writing the report (most likely: τ_d too small, the drive lags at high acceleration, or the target is not
fixed), tell the human, and fit τ_d to the measured closed-loop responses as a cross-check.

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
1. **Plant model.** Block diagram figure (5.1) and signal table; derivation of `P(s) = K e^(−τs)/s` from
   the physics (5.2); error convention e = y − r and the short derivation that it gives the standard loop with
   positive gains (5.3); where the dead time comes from (list the chain from section 4 with typical values).
2. **Step-response measurement.** Setup (target, speeds, runs, polling, 10 ms frames), the method (ramp
   extrapolated to the baseline, minus the commanded-position crossing, plus Ts/2), one figure with a
   representative run and the fits, a table with K, τ_total, τ per speed (mean ± std), and the final K and τ_d.
3. **Controller design.** C(s) (5.4); the SIMC derivation from M(s) (5.5, the five-line derivation with the
   approximation of the dead time); the formulas and the numbers for the measured K and τ_d; the
   final-value-theorem result for a moving target (P: lag v_t/(K·Kp), PI: none), which is why the controller
   has an I term.
4. **Closed-loop equations and stability.** L(s), T(s), S(s) with the numbers inserted (5.6); the Padé poles
   and damping; the Bode figure of L with crossover, phase and gain margins and the delay margin; the margin
   table for the variants; bandwidth.
5. **Implementation.** The discrete PID as a listing (from `pid_controller.c`, with line numbers), the
   per-sample execution (Ts = 10 ms), conditional-integration anti-windup and why a plain clamp is not enough,
   the setpoint prefilter b and why it does not change target following, D on the filtered measurement with
   the filter choice (Tf, a, Tf > 5Ts), output and acceleration limits, gains as Modbus registers.
6. **Closed-loop tests.** Procedure, the comparison table of variants A–G with simulated and measured
   metrics, the overlay figures of step responses (10 mm and 50 mm), the ramp figure, the fine-tuning table,
   and the model-versus-measurement figure and table (6.6).
7. **Result and limitations.** Final gains, achieved rise/settling time and tracking error; limits: maximum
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
- [ ] 5: `control_model.py` self-test passes; SIMC gains, L/T/S, poles, margins, Bode and simulations for the
      measured K and τ_d; noise check done.
- [ ] 6: variants A–G tested 3× each, simulated vs measured metrics table, fine-tuning table, final gains as
      defaults, re-tested.
- [ ] 6.5 hand-moved target recorded; 6.6 model vs measurement figures and table.
- [ ] 7: `docs/report-src/control/control.tex` + figures given to Roman; docs updated.
- [ ] Nothing pushed without the human's OK; no force-push; no full-chip erase.
