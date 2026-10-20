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
- The control node sends nothing on this link.

**Messages:**

| Type | Payload | Bytes | Sent every |
|---|---|---|---|
| `MSG_DISTANCE` (0x01) | distance [mm], int16 | 2 | 20 ms |
| `MSG_SENSOR_STATUS` (0x02) | status byte (bits, see error-handling.md, register 9); accelerometer errors, uint16; distance out-of-range events, uint16 | 5 | 50 ms |
| `MSG_ACCELERATION` (0x03) | x, y, z [mg], int16 each | 6 | 5 ms |
| `MSG_TEST_BUTTON` (0x10) | none; only in the communication test, both directions | 0 | on each USER button press |

- Distance and acceleration are separate messages because they change at different rates: the GP2Y0A02YK0F updates only every 38.3 ms ± 9.6 ms (datasheet, Fig. 1, p. 4); the accelerometer runs at 200 Hz.
- Status is sent periodically, not as a one-off event, so a lost frame is replaced by the next one.
- Each value's sample time is only known as its arrival time. If the estimator needs exact sample times, a timestamp (the sensor node's ms tick) can be added to the payloads.

**Baud rate and line load.** 115200 baud, 8N1: 10 bits per byte, so the line carries 11,520 bytes/s. The ADM3488 is specified for up to 250 kbps (datasheet, p. 1).

| Message | Frame [bytes] | Frames/s | Bytes/s |
|---|---|---|---|
| `MSG_DISTANCE` | 6 + 2 = 8 | 50 | 400 |
| `MSG_SENSOR_STATUS` | 6 + 5 = 11 | 20 | 220 |
| `MSG_ACCELERATION` | 6 + 6 = 12 | 200 | 2,400 |
| **Total** | | 270 | **3,020** |

3,020 / 11,520 = 26 % of the line.

## PC link (control node ↔ PC)

Modbus RTU at 115200 baud, 8N1; the control node is slave 1. A request is complete when the line goes silent: the HAL reports an idle line after 1 silent character (the Modbus specification says 3.5), which works because the PC sends each request in one go and waits for the reply.

| Function | Request | Reply |
|---|---|---|
| 03 Read registers | start address + number of registers (1–125, consecutive) | byte count + values |
| 06 Write one register | address + value (writable registers only) | echo of the request |
| anything else | – | exception 01 (illegal function) |

- Unknown or read-only register: exception 02. Rejected value: exception 03.
- A corrupt request (receive error, wrong length, bad CRC) gets no reply.
- Functions and exception codes follow the Modbus Application Protocol Specification V1.1b3, sections 6.3, 6.6 and 7.
- The PC must send a request at least once per second (`PC_LINK_TIMEOUT_MS`), otherwise the control node shows the PC as disconnected. Reading the registers counts.

## Register map

Values are 16 bit, big-endian on the wire. Signed values are two's complement. Counters wrap; the PC computes differences modulo 65536. All diagnostic registers (9 onwards) can be read with one function 03 request.

| Address | Register | Access | Values |
|---|---|---|---|
| 0 | setpoint [mm] | read/write | 200–1500 |
| 1 | command | read/write | 0 = stop, 1 = start; also changed by the USER button |
| 2 | controller choice | read/write | 0 = linear, 1 = linearised, 2 = Kalman-filter based |
| 3 | distance [mm] | read | |
| 4 | deviation [mm] | read | distance − setpoint, signed |
| 5 | servo state | read | 0 = stopped, 1 = running, 2 = e-stop |
| 6 | acceleration x [mg] | read | signed; newest value from the sensor node (every 5 ms) |
| 7 | acceleration y [mg] | read | signed |
| 8 | acceleration z [mg] | read | signed |
| 9 | sensor state | read | bits, see error-handling.md |
| 10 | sensor link: lost frames | read | counter |
| 11 | sensor link: receive errors | read | counter |
| 12 | PC link: corrupt requests | read | counter |
| 13 | accelerometer errors | read | counter |
| 14 | distance out-of-range events | read | counter |
| 15 | distance timeouts | read | counter |
| 16 | software faults | read | counter |
| 17 | test command | read/write | for tests, every value accepted; meaning set by the test configuration |
| 18 | test value | read | for tests, e.g. USER button press duration [ms] |
| 19 + `OP_ID` | missed deadlines, one per control-node operation | read | counter |

New operations are added at the end of the `OP_ID` enum, so the missed-deadline addresses of the existing ones do not move.

## Rates on the control node

| What | Period |
|---|---|
| Take RS-422 frames (distance, acceleration) | 1 ms |
| Take RS-422 status frame | 50 ms |
| Modbus slave (PC requests) | 1 ms |
| React to PC writes: setpoint | 5 ms |
| React to PC writes: command, controller | 10 ms |
| PID controller | 5 ms |
| USER button, e-stop state | 10 ms |
| Health check (registers 9 onwards, LEDs) | 100 ms |

## Communication test

Two steps, before the control loop depends on the links. The PC side is `pc-app/comm_test.py` (`pip install -r pc-app/requirements.txt`).

**1. Real firmware.** Both nodes connected, PC on the control node's USB (FT232R).

- `python comm_test.py` (set `PORT` in the script first): with the real firmware it only polls register 18 (always 0), which is enough to keep the PC link alive.
- Expected: LD6 (green) on, or blinking with the sensor out of range; LD4 (blue) on while the script runs. The script does not show the counters; lost frames and receive errors (registers 10, 11) need a register read with another Modbus tool for now.

**2. Test firmware.** Build and flash both nodes in the **Test** build configuration (the Debug settings plus `COMM_TEST`; output `<node>/Test/<node>.elf`). Without the IDE, uncommenting `#define COMM_TEST` in `firmware/common/core/build_config.h` does the same. Each node then runs only its test operations (`operations_config_test.c`).

Launch configurations (`*.launch`) are not in git, because they hold the ST-LINK serial number and local paths. CubeIDE creates "<node> Debug" on the first Debug As → STM32 C/C++ Application. For the test, duplicate it as "<node> Test" and set C/C++ Application to `Test/<node>.elf` and Build Configuration to Test; set Build Configuration in "<node> Debug" to Debug, so each launch builds what it flashes.

| Action | Expected |
|---|---|
| Press the control node's USER button | sensor node's LD3 (red) toggles: control → sensor works |
| Press the sensor node's USER button | control node's LD3 (red) toggles: sensor → control works |
| `python comm_test.py`, type `k` + Enter | control node's LD5 (orange) toggles: PC write (function 06) works |
| Hold and release the control node's USER button | the script prints the press duration (10 ms resolution), then sends `r`: PC read (function 03) and the reset work |

The PC writes letters to register 17: `k` (0x6B) toggles LD5, `r` (0x72) clears register 18. The control node writes the press duration in ms to register 18 when the button is released. Registers 17 and 18 stay in the real firmware, unused, for later tests.

CubeMX for the test, in addition to the table in the firmware README: PE9 output on both nodes (LD3), PE10 output on the control node (LD5), PA0 input on the sensor node (USER button).
