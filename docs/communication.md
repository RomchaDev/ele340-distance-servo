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
| `MSG_SENSOR_STATUS` (0x02) | status byte (bits, see error-handling.md, register 6); accelerometer errors, uint16; distance out-of-range events, uint16 | 5 (1 today: status byte only) | 50 ms |
| `MSG_ACCELERATION` (0x03) | x, y, z [mg], int16 each | 6 | 5 ms |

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

3,020 / 11,520 = 26 % of the line. With today's 1-byte status payload: 2,940 bytes/s, also about 26 %.

## PC link (control node ↔ PC)

Modbus RTU, the control node is slave 1. A request is complete when the line goes silent: the HAL reports an idle line after 1 silent character (the Modbus specification says 3.5), which works because the PC sends each request in one go and waits for the reply.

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

Values are 16 bit, big-endian on the wire. Signed values are two's complement. Counters wrap; the PC computes differences modulo 65536. All diagnostic registers (6 onwards) can be read with one function 03 request.

| Address | Register | Access | Values |
|---|---|---|---|
| 0 | setpoint [mm] | read/write | 200–1500 |
| 1 | command | read/write | 0 = stop, 1 = start; also changed by the USER button |
| 2 | controller choice | read/write | 0 = linear, 1 = linearised, 2 = Kalman-filter based |
| 3 | distance [mm] | read | |
| 4 | deviation [mm] | read | distance − setpoint, signed |
| 5 | servo state | read | 0 = stopped, 1 = running, 2 = e-stop |
| 6 | sensor state | read | bits, see error-handling.md |
| 7 | sensor link: lost frames | read | counter |
| 8 | sensor link: receive errors | read | counter |
| 9 | PC link: corrupt requests | read | counter |
| 10 | accelerometer errors | read | counter |
| 11 | distance out-of-range events | read | counter |
| 12 | distance timeouts | read | counter |
| 13 | software faults | read | counter |
| 14 + `OP_ID` | missed deadlines, one per control-node operation | read | counter |

Registers 6–14 + `OP_ID` are agreed but not implemented yet. New operations are added at the end of the `OP_ID` enum, so the missed-deadline addresses of the existing ones do not move.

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
| Health check (registers 6 onwards, LEDs) | 100 ms (planned) |
