# Error handling and indication

How the firmware detects errors, what it does about them, and how they reach the PC and the LEDs on the control node.

Status: implemented in the firmware (control node: `app_handlers.c`, `controllers/pid_controller.c`, `health.c`; sensor node: `sensor_operations.c`). Compiled, not tested on hardware yet.

## Results and statistics

Every public module function returns a `Result` (`common/core/result.h`): how the call went. Values go through output arguments. The caller decides what a code means for it; it may handle it, pass it on or ignore it.

- **Codes:** `RES_OK`; not errors: `RES_NO_DATA` (nothing new), `RES_DISABLED` (not active); errors: `RES_ERR_KIND` (wrong operation type, invalid ID or argument), `RES_ERR_FULL` (no free slot), `RES_ERR_SEND` (not queued), `RES_ERR_HW` (hardware access failed), `RES_ERR_LINK` (received data broken; `err` = number of errors).
- **Periodic operations:** the processor's result goes to the scheduler, which counts every error result per operation (`errorCount`, via `HandleErr`): the failed runs, register 16.
- **Each UART has one receiver** (the stream core operation, the Modbus core operation), so errors in received data are the result of that operation, like any other error. Before the split, one receive call per message type assembled frames of every type, so an error would have landed on whichever operation drained the buffer.
- **Statistics** are kept in addition, by the module that sees the details: `Stream_Stats` (receive errors, lost frames, unknown types), the Modbus slave's `stats` (corrupt requests, requests), the sensor node's accelerometer error counter, the control node's range events and distance timeouts. They feed the diagnostic registers and are not tied to Results: a lost frame (SEQ gap) is a statistic, not an error of a call.
- **Exceptions:** HAL callbacks (UART, EXTI: signatures fixed by the HAL; they only set flags, which the main context takes), `Core_Run` (never returns), Modbus validators (they return the Modbus exception code, which is protocol data).

A single error is an event, not a fault. Whether something is a fault (shown on the LEDs, reported to the PC, stops the servo) is decided in two places that see enough to judge it: the controller (distance timeout) and the health check (states and counters over time).

## Error sources

| Source | Detected by | Handling | Reported in |
|---|---|---|---|
| UART receive error (parity, noise, framing, overrun, DMA), sensor link | USART hardware, `stream.c` | `RES_ERR_LINK` from the stream core operation, frame being assembled is dropped | registers 11, 16 |
| Bad CRC or impossible length, sensor link | `stream.c` | `RES_ERR_LINK` from the stream core operation, frame dropped | registers 11, 16 |
| Missing frames (SEQ gap), sensor link | `stream.c` | statistic | register 10 |
| Corrupt request (receive error, wrong length, bad CRC), PC link | `modbus.c` | `RES_ERR_LINK` from the Modbus core operation, no reply | registers 12, 16 |
| No distance for 100 ms (link failure, distance out of range, or no calibration curve) | controller | speed 0, counted once per timeout | register 15 |
| Distance out of range (outside 200-1500 mm after the calibration curve) or sensor disconnected | control node (`HandleVoltage`) | state bit, counted once per event, distance not updated, so the controller stops on its distance timeout | register 9 bit 0, register 14 |
| No calibration curve stored (or flash record invalid) | control node | running is refused; register 24 = 0 | registers 1, 5, 24 |
| PC link lost during calibration | calibration operation | calibration stopped, LinMot stopped, `RES_ERR_LINK` | registers 5, 16 |
| Curve written while not stopped, or invalid | control node (`HandleCurve`) | not stored; the registers show the stored curve again | registers 24-51 |
| No status frame for 150 ms | health check | sensor link lost | register 9 bit 15, LD6 off |
| Accelerometer read failed | sensor node | `RES_ERR_HW`, statistic | register 13, register 9 bit 1 after 10 failures in a row |
| Sensor node init failed (filter clock, ADC, accelerometer) | sensor node | status bit, set until reset | register 9 bit 2 |
| Message could not be queued, sensor node | sensor node | `RES_ERR_SEND` | – (a frame never queued gets no SEQ, so it is not counted as lost; missing distance frames show as distance timeouts) |
| Processor called with wrong operation type | processors | `RES_ERR_KIND` | register 16 |
| Operation not run before its next period | scheduler (SysTick) | `missedCount` per operation | registers 52 + `OP_ID` |
| E-stop pressed | EXTI interrupt | LinMot stopped at once, servo set to stopped | register 5 |

Not reported, on purpose: LinMot status and errors (the drive gives no feedback), failed sends to the sensor node (the control node sends nothing to it), failed sends to the PC (the PC waits for each reply, so the transmit queue is empty when we reply), unknown message types (statistic only), errors during start-up (`Operations_Init` returns the first one to `Core_Start`, which `main()` does not act on; on the sensor node a sensor start failure is also sent as status bit 2).

## Distance timeout (controller)

`HandleVoltage` stores the time of every valid distance (converted, inside the range). On every run the controller checks the age of its distance. If there is no distance yet, or it is older than `DISTANCE_TIMEOUT_MS` (100 ms), it commands speed 0, which ramps down at `LINMOT_MAX_ACCEL_MM_S2` like any speed change. The servo stays running, so control continues as soon as a new distance arrives. The distance-timeout counter is incremented once when the distance becomes stale, not on every run while it stays stale.

The stop does not wait for the health check: it happens within one controller period (5 ms) after the timeout. At the maximum speed of 200 mm/s, a 1 s delay would mean up to 200 mm of travel on old data.

**Time.** All timeouts use `HAL_GetTick()` (ms, `uint32_t`). It wraps to 0 after 2^32 ms ≈ 49.7 days. Ages are always computed as `now - last` in `uint32_t`, which stays correct across the wrap. Never compare `now > last + timeout`.

## Health check (control node)

A periodic operation every 100 ms, last in `operations[]`, so it sees the state after everything else has run in that pass. It reads the counters where they already are (`Stream_Stats`, the Modbus slave's `stats`, `errorCount` and `missedCount` of each operation, the distance-timeout counter) and does not own them. It writes the diagnostic registers and drives the LEDs.

- **Sensor link lost:** no valid status frame for `SENSOR_LINK_TIMEOUT_MS` (150 ms, three status periods). The voltage frames would also do, since the sensor node sends every reading; the status frame keeps the link check independent of the distance. There is no warning level; link errors are only counters.
- **PC link:** connected if a valid request arrived within `PC_LINK_TIMEOUT_MS` (1000 ms, one constant). The PC must poll at least that often. Losing the PC does not stop the servo: the PC is diagnostics, not a required part.

## Diagnostic registers

The part of the register map that reports errors; the test registers 17 and 18 are left out; the complete map is in [communication.md](communication.md). All are read-only and lie in one block, so the PC reads them with one function 03 request; nothing is packed. Counters are 16 bit and start again at 0 after 65535.

| Address | Register | Source |
|---|---|---|
| 5 | servo state: 0 = stopped, 1 = running, 2 = e-stop | application |
| 9 | sensor state (bits, see below) | control node's range bit + sensor node status byte + link lost |
| 10 | sensor link: lost frames | `StreamStats.lost` |
| 11 | sensor link: receive errors | `StreamStats.errors`: UART receive error, bad CRC or impossible length |
| 12 | PC link: corrupt requests | Modbus slave `stats.errors` |
| 13 | accelerometer errors | counted on the sensor node, sent to the control node |
| 14 | distance out-of-range events | counted on the control node when converting the voltage |
| 15 | distance timeouts | controller: times no distance arrived for 100 ms (link failure, out of range, no curve) |
| 16 | failed operation runs | sum of `errorCount` over the control node's operations: every error result, including link errors of the core operations |
| 52 + `OP_ID` | missed deadlines, one per control-node operation | `missedCount` |

## Sensor state (register 9)

0 = everything OK. Bit 0 is the control node's range check; bits 1–7 are the sensor node's status byte, copied unchanged (the sensor node leaves bit 0 at 0); bit 15 is set by the health check. Statuses are bits here; how often something happened is in the counters (registers 13 and 14).

| Bit | Meaning |
|---|---|
| 0 | distance out of range (outside 200–1500 mm after the calibration curve) or sensor disconnected; the two cannot be told apart yet; set by the control node |
| 1 | accelerometer not responding: 10 consecutive failed reads (50 ms), cleared by the next good read. Single failures only count in register 13. |
| 2 | init error: filter clock, ADC or accelerometer did not start (stays set until reset) |
| 15 | sensor link lost: no status frame for 150 ms; set by the control node's health check, not sent by the sensor node; bits 0–7 are then cleared, because they would be stale (value `0x8000`) |

The sensor node sends its status byte and the accelerometer counter every 50 ms, and a voltage sample every 10 ms (message layout in [communication.md](communication.md)). The control node converts each voltage with the calibration curve and checks the range on every frame, so no dropout of 10 ms or longer is missed; a shorter one is seen only if a sample falls into it. A bad contact gives many short events, a target leaving the range a few long ones. An out-of-range distance is not used: the distance is not updated, so the controller stops on its distance timeout instead of driving on a clamped value. The range 200–1500 mm is a constant for now (`DISTANCE_MIN_MM`, `DISTANCE_MAX_MM`); it is to come from the calibration (the curve's valid voltage range).

## LEDs (control node)

Two of the Discovery board's user LEDs show statuses only; the counters are for the PC. Different colours, so the two cannot be confused.

| LED | Colour | Pin | On | Blinking | Off |
|---|---|---|---|---|---|
| LD6 – sensor | green | PE15 | sensor link OK and register 9 = 0 | link OK, but a state bit is set (register 9 bits 0–7: out of range or disconnected, accelerometer not responding, init error) | sensor link lost (register 9 bit 15) |
| LD4 – PC | blue | PE8 | PC connected (valid request within 1 s) | – | PC not connected |

- Colours and pins: UM1570 Rev 7 (STM32F3DISCOVERY user manual), section 6.4 "LEDs", p. 19. The other user LEDs are LD3 red PE9, LD5 orange PE10, LD7 green PE11, LD8 orange PE14, LD9 blue PE12, LD10 red PE13.
- CubeMX: PE8 and PE15 as GPIO outputs (push-pull, no pull, low speed, initially low).
- On the MikroElektronika shield, PE8–PE15 only go to the pass-through headers HD1 and HD3, not to a mikroBUS socket, so they do not collide with the ELE340_GRSN or the LinMot card (STM32F3 Discovery Shield user manual, schematic, pp. 6–7).

## Open points

- **Disconnected sensor vs target beyond 150 cm.** The datasheet only specifies the output up to 150 cm: 0.25 V min, 0.4 V typ, 0.55 V max at 150 cm (GP2Y0A02YK0F, Electro-optical Characteristics, p. 3). What a disconnected input gives depends on the board, and the RP1 wiper subtraction in the LT1789 may bring both to 0 V. Measure the voltage (register 19) with the sensor unplugged and pointed at empty space; add a separate "sensor disconnected" bit only if the two are clearly apart.
- **Too close.** Below about 15 cm the output falls again (about 2.75 V at 15 cm, about 2.3 V at 10 cm, datasheet Fig. 2, p. 5, typical curve) and cannot be told from about 22 cm by the voltage.
