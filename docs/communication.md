# Communication

The two links of the distance servo, their frame formats, rates and line load, and the register map the PC uses. Error counting and the meaning of the diagnostic registers are in [error-handling.md](error-handling.md).

| Link | Between | Physical | Protocol |
|---|---|---|---|
| RS-422 | sensor node (M1) → control node (M2) | USART3 (PD8 TX, PD9 RX), ADM3488 on the ELE340_GRSN, full duplex | own stream protocol, one direction |
| PC link | control node ↔ PC | USART2 (PA2 TX, PA3 RX), FT232R (UM232R) on the shield, USB to the PC | Modbus RTU, control node is slave 1 |

## RS-422 stream (sensor node → control node)

**Frame:**

| START `0xAA` | TYPE | SEQ | LEN | PAYLOAD (LEN bytes) | CRC16 (low, high) |
|---|---|---|---|---|---|

- CRC-16/MODBUS over START to the end of PAYLOAD. LEN and CRC make a false start (a data byte `0xAA`) detectable.
- SEQ counts all frames on the link, of every type, and wraps at 255. The receiver counts gaps as lost frames.
- 6 framing bytes per frame; payload at most 16 bytes; multi-byte values little-endian.
- The control node sends its panel state back on the second pair (the ADM3488 is full duplex), so the sensor node can show the selected controller and send button requests.

**Messages:**

| Type | Payload | Bytes | Sent every |
|---|---|---|---|
| `MSG_VOLTAGE` (0x01) | distance sensor voltage at PB1 [0.1 mV], uint16 (one ADC sample, not averaged) | 2 | 10 ms |
| `MSG_SENSOR_STATUS` (0x02) | status byte (bit 1 accelerometer not responding, bit 2 start-up error, bit 3 no panel state from the control node; error-handling.md); accelerometer errors, uint16 | 3 | 50 ms |
| `MSG_ACCELERATION` (0x03) | x, y, z [mg], int16 each | 6 | 5 ms |
| `MSG_PANEL_REQUEST` (0x05) | action (1 next controller, 2 take the zero), number (+1 per USER button gesture; the control node acts once per number), uint8 each | 2 | 3 times per gesture, 10 ms apart |
| `MSG_TEST_BUTTON` (0x10) | none; only in the communication test, both directions | 0 | on each USER button press |

- The sensor node sends the voltage, every reading, and does not judge it. The control node turns it into the distance with the calibration curve the PC measured ([sensor-calibration.md](sensor-calibration.md)) and checks the range. Reasons: the curve depends on the target, the mounting and our board, so it is measured with the LinMot on the control node's side; telling a near target from a far one (fold-back) needs the LinMot's motion, which only the control node knows.
- The voltage is PB1's: sensor voltage minus the RP1 wiper (LT1789, gain 1). The calibration includes the offset, so RP1 must not be turned after calibrating.
- Voltage and acceleration are separate messages because they change at different rates: the GP2Y0A02YK0F updates only every 38.3 ms ± 9.6 ms (datasheet, Fig. 1, p. 4); the accelerometer runs at 200 Hz.
- Status is sent periodically, not as a one-off event, so a lost frame is replaced by the next one.
- Each value's sample time is only known as its arrival time. If the estimator needs exact sample times, a timestamp (the sensor node's ms tick) can be added to the payloads.

**Baud rate and line load.** 115200 baud, 8N1: 10 bits per byte, so the line carries 11,520 bytes/s. The ADM3488 is specified for up to 250 kbps (datasheet, p. 1).

| Message | Frame [bytes] | Frames/s | Bytes/s |
|---|---|---|---|
| `MSG_VOLTAGE` | 6 + 2 = 8 | 100 | 800 |
| `MSG_SENSOR_STATUS` | 6 + 3 = 9 | 20 | 180 |
| `MSG_ACCELERATION` | 6 + 6 = 12 | 200 | 2,400 |
| **Total** | | 320 | **3,380** |

3,380 / 11,520 = 29 % of the line (panel requests add 3 × 8 bytes per button gesture).

**Control → sensor node** (second pair, same framing and baud rate):

| Type | Payload | Bytes | Sent every |
|---|---|---|---|
| `MSG_PANEL_STATE` (0x04) | selected controller id (1-5), list mask (bit id − 1: in the list), uint8 each | 2 | 50 ms |

8 bytes × 20 = 160 bytes/s. The sensor node takes 150 ms without it as "control node lost": its controller LEDs go off, and it sets status bit 3, which the control node shows as `ERR_RETURN_LINK`.

## PC link (control node ↔ PC)

Modbus RTU at 115200 baud, 8N1; the control node is slave 1. A request is complete when the line goes silent: the HAL reports an idle line after 1 silent character (the Modbus specification says 3.5), which works because the PC sends each request in one go and waits for the reply.

| Function | Request | Reply |
|---|---|---|
| 03 Read registers | start address + number of registers (1–125, consecutive) | byte count + values |
| 06 Write one register | address + value (writable registers only) | echo of the request |
| 16 Write several registers | start address + number of registers (1-123, consecutive) + byte count + values | start address + number |
| anything else | – | exception 01 (illegal function) |

- Unknown or read-only register: exception 02. Rejected value: exception 03. Function 16 checks every register and value before it stores any: all or nothing.
- A corrupt request (receive error, wrong length, bad CRC) gets no reply.
- Functions and exception codes follow the Modbus Application Protocol Specification V1.1b3, sections 6.3, 6.6, 6.12 and 7.
- The PC must send a request at least once per second (`PC_LINK_TIMEOUT_MS`), otherwise the control node shows the PC as disconnected. Reading the registers counts.

## Register map

Values are 16 bit, big-endian on the wire. Signed values are two's complement. Counters wrap; the PC computes differences modulo 65536. All diagnostic registers (9 onwards) can be read with one function 03 request.

| Address | Register | Access | Values |
|---|---|---|---|
| 0 | setpoint [mm] | read/write | 300–1000: the curve is valid 180–1150 mm, and a target closer than about 9 cm (sensor fold-back) reads as 180–280 mm, so the controller backs away from it |
| 1 | command | read/write | 0 = stop, 1 = run (needs a stored curve), 3 = calibrate, 4 = open-loop test. Every mode except stop needs a zero (register 21 written, or the sensor node's USER button held 3 s) since power-up and the sensor link; also changed by the control node's USER button, the e-stop and a blocking error |
| 2 | controller | read/write | the selected controller of the list, id 1-5; only one in the list (registers 50-104). Selectable also while running; also changed by the sensor node's USER button |
| 3 | distance [mm] | read | from the voltage and the stored curve; not updated outside 180–1150 mm or without a curve |
| 4 | deviation [mm] | read | distance − setpoint, signed |
| 5 | servo state | read | 0 = stopped, 1 = running, 2 = stop button SW1, 3 = calibrating, 4 = open loop |
| 6 | acceleration x [mg] | read | signed; newest value from the sensor node (every 5 ms) |
| 7 | acceleration y [mg] | read | signed |
| 8 | acceleration z [mg] | read | signed |
| 9 | active errors and warnings | read | one bit per id, see error-handling.md |
| 10 | sensor link: lost frames | read | counter |
| 11 | sensor link: receive errors | read | counter |
| 12 | PC link: corrupt requests | read | counter |
| 13 | accelerometer errors | read | counter |
| 14 | distance out-of-range events | read | counter, control node |
| 15 | distance timeouts | read | counter |
| 16 | failed operation runs | read | counter |
| 17 | sensor voltage [0.1 mV] | read | at PB1, every frame |
| 18 | voltage samples | read | counter: +1 per voltage frame, so the PC takes each 10 ms value once |
| 19 | LinMot position [0.1 mm] | read | signed, from the zero (power-on position until a zero is taken); every 5 ms, every 1 ms in open-loop mode |
| 20 | calibration target [0.1 mm] | read/write | 0 to 10 x (register 21 - 5); the LinMot moves there in calibration mode; reset to 0 when calibration starts |
| 21 | stroke [mm] | read/write | 50-1000, only while stopped; usable LinMot stroke. Write it after homing the drive: the write takes the LinMot's position as the zero, and the LinMot stays inside 0 .. stroke − 5 mm in every mode. The sensor node's USER button (held 3 s) does the same with the last stroke, 210 mm by default |
| 22 | curve coefficients | read/write | 3-11; 0 = not calibrated. Writing it stores the curve in registers 23-49 in flash (only while stopped); afterwards the registers show the stored curve |
| 23 | curve input | read/write | 0: u = voltage [V], 1: u = 1 / voltage [1/V] |
| 24, 25 | curve offset | read/write | float, high word first; x = (u - offset) / scale |
| 26, 27 | curve scale | read/write | float |
| 28-49 | curve coefficients c0-c10 | read/write | floats; distance [mm] = c0 + c1 x + c2 x² + ... |
| 50-104 | controller list | read/write | 5 controllers × 11 registers, id n at 50 + 11 (n − 1): flags (bit 0 in the list, 0 = deleted; bit 1 Kalman filter, else the low-passed reading; bit 2 Smith part), then floats, high word first: Kp [(mm/s)/mm], Ti [s] (0 = no I), Td [s] (0 = no D), Tf [s] (low-pass of the reading), σA [mm/s²] (Kalman: the target's acceleration). Writable only while stopped (state 0); the selected controller cannot be deleted. The firmware saves the list to flash within 100 ms of a change; a new chip starts with ids 1 flagship (Kalman + Smith, Kp 8), 2 without Kalman (low-pass, Kp 4, Tf 0.02 s), 3 without Smith (Kalman, Kp 3) |
| 105 | open-loop test speed [mm/s] | read/write | signed, −500 to 500; the LinMot runs at it in open-loop mode (ramped at 5000 mm/s², braked before the limits); reset to 0 when a mode starts |
| 106 | speed command [mm/s] | read | signed; the speed the firmware commands to the LinMot (controller output or test speed); 0 when stopped |
| 107 | recorder control | read/write | 1 = start (clears, time 0 = now), 0 = stop; reads 1 while recording. Records until stopped into a ring of the last 800 samples (8 s): the PC reads while it runs |
| 108 | recorder count | read | samples since the start, wraps at 65536 |
| 109 | recorder event [ms] | read | time from the start of the recording to the last PC write of the test speed (105) or the setpoint (0): the time of a step; 0xFFFF = none |
| 110 | recorder index | read/write | sample number (as counted in register 108) of the first sample of the readout window; the window is refilled in the same pass as the write |
| 111-230 | recorder window | read | 24 samples × 5 values: time since the start [ms, wraps after 65.5 s], distance [0.1 mm] (0x8000 = no valid distance), voltage [0.1 mV], LinMot position [0.1 mm], speed command [mm/s]; a sample not recorded yet or already overwritten has the time 0xFFFF |
| 231 | latched errors | read/write | every bit active since the PC last cleared it (not bits 0, 1); writing a mask clears those bits, the ones still active stay set |
| 232 + `OP_ID` | missed deadlines, one per control-node operation | read | counter |

The missed deadlines are last, because their number grows with the operation list. The `OP_ID` enum is also the run order, so a new operation can move the missed-deadline addresses of the ones after it; the PC reads them by `OP_ID`.

## Rates on the control node

| What | Period |
|---|---|
| Receive RS-422 frames (stream core operation) | 1 ms |
| Take RS-422 frames (voltage, acceleration) | 1 ms |
| Take RS-422 status frame | 50 ms |
| Modbus slave (PC requests) | 1 ms |
| React to PC writes: setpoint, calibration target | 5 ms |
| React to PC writes: controller, stroke, open-loop test speed, recorder | 1 ms |
| React to PC writes: command, curve | 10 ms |
| Controller (computes once per new distance, every 10 ms) | 1 ms |
| Calibration (LinMot to the target; position register) | 5 ms |
| Open-loop test (LinMot at the test speed; position and speed registers) | 1 ms |
| Recorder (one sample per voltage frame, stamped with the 1 ms tick) | 10 ms |
| USER button, stop button state, panel requests from the sensor node | 10 ms |
| Panel state to the sensor node | 50 ms |
| Health check (error bits, registers 10-16, stop on a blocking error, LEDs) | 100 ms |

## Communication test

Two steps, before the control loop depends on the links. The PC side is `pc-app/comm_test.py` (`pip install -r pc-app/requirements.txt`).

**1. Real firmware.** Both nodes connected, PC on the control node's USB (FT232R).

- `python comm_test.py` (set `PORT` in the script first): with the real firmware it only polls register 18 (the voltage sample counter), which is enough to keep the PC link alive.
- Expected on the control node: LD6 (green) on, or blinking with the distance out of range; LD4 (blue) on while the script runs. On the sensor node: LD6 (green) on, the selected controller's LED on. The script does not show the counters; lost frames and receive errors (registers 10, 11) need a register read with another Modbus tool for now.

**2. Test firmware.** Build and flash both nodes in the **TestComm** build configuration (the Debug settings plus `COMM_TEST`; output `<node>/TestComm/<node>.elf`). Each node then runs only its test operations (`operations_config_comm_test.c`).

Launch configurations (`*.launch`) are not in git, because they hold the ST-LINK serial number and local paths. CubeIDE creates "<node> Debug" on the first Debug As → STM32 C/C++ Application. For each test, duplicate it as "<node> TestComm" (or "<node> TestTimers") and set C/C++ Application to `TestComm/<node>.elf` and Build Configuration to TestComm (or the same with TestTimers); set Build Configuration in "<node> Debug" to Debug, so each launch builds what it flashes.

| Action | Expected |
|---|---|
| Press the control node's USER button | sensor node's LD3 (red) toggles: control → sensor works |
| Press the sensor node's USER button | control node's LD3 (red) toggles: sensor → control works |
| `python comm_test.py`, type `k` + Enter | control node's LD5 (orange) toggles: PC write (function 06) works |
| Hold and release the control node's USER button | the script prints the press duration (10 ms resolution), then sends `r`: PC read (function 03) and the reset work |

In the TestComm build registers 17 and 18 are the test command and test value (the registers from 17 on move up by two). The PC writes letters to register 17: `k` (0x6B) toggles LD5, `r` (0x72) clears register 18. The control node writes the press duration in ms to register 18 when the button is released.

CubeMX for the test, in addition to the table in the firmware README: PE9 output on both nodes (LD3), PE10 output on the control node (LD5), PA0 input on the sensor node (USER button).
