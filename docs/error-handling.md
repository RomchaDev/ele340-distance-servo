# Error handling and indication

How the firmware detects errors, what it does about them, and how they reach the PC and the LEDs.

Status (2026-12-11): implemented on both nodes and in the PC app (control node: `errors.c`, `health.c`, `app_handlers.c`, `controllers/controller.c`, `panel.c`; sensor node: `panel.c`, `sensor_operations.c`; PC: `servo_link.py` `ERRORS`, `errors_window.py`). Control node flashed and checked on the rig without motion; sensor node built, not flashed yet.

## Results and statistics

Every public module function returns a `Result` (`common/core/result.h`): how the call went. Values go through output arguments. The caller decides what a code means for it; it may handle it, pass it on or ignore it.

- **Codes:** `RES_OK`; not errors: `RES_NO_DATA` (nothing new), `RES_DISABLED` (not active); errors: `RES_ERR_KIND` (wrong operation type, invalid ID or argument), `RES_ERR_FULL` (no free slot), `RES_ERR_SEND` (not queued), `RES_ERR_HW` (hardware access failed), `RES_ERR_LINK` (received data broken; `err` = number of errors).
- **Periodic operations:** the processor's result goes to the scheduler, which counts every error result per operation (`errorCount`, via `HandleErr`): the failed runs, register 16.
- **Each UART has one receiver** (the stream core operation, the Modbus core operation), so errors in received data are the result of that operation, like any other error. Before the split, one receive call per message type assembled frames of every type, so an error would have landed on whichever operation drained the buffer.
- **Statistics** are kept in addition, by the module that sees the details: `Stream_Stats` (receive errors, lost frames, unknown types), the Modbus slave's `stats` (corrupt requests, requests), the sensor node's accelerometer error counter, the control node's range events and distance timeouts. They feed the diagnostic registers and are not tied to Results: a lost frame (SEQ gap) is a statistic, not an error of a call.
- **Exceptions:** HAL callbacks (UART, EXTI: signatures fixed by the HAL; they only set flags, which the main context takes), `Core_Run` (never returns), Modbus validators (they return the Modbus exception code, which is protocol data).

A single error is an event, not a fault. Whether something is a fault (an error bit, an LED, a stop) is decided where there is enough to judge it: the application (e-stop, range, refused modes), the controller (out of reach, drive not following, distance timeout) and the health check (links, counters over time).

## Errors and warnings

Every condition the operator may need to act on has its own id: one bit in register 9 (active) and register 231 (latched), `errors.h` in the firmware, `ERRORS` in `pc-app/servo_link.py` with the name, severity and what to do. The firmware only knows bits; the texts live on the PC, so wording changes need no flash.

| Bit | Id | Severity | Set when | Cleared when |
|---|---|---|---|---|
| 0 | `ERR_NO_CURVE` | blocks running | no valid curve in flash | a curve is stored |
| 1 | `ERR_NO_ZERO` | blocks running | no zero taken since power-up (stroke not written) | the zero is taken (PC stroke write or sensor node USER hold 3 s) |
| 2 | `ERR_ESTOP` | blocks running | SW1 pressed | SW1 released |
| 3 | `ERR_SENSOR_LINK` | blocks running | no status frame from the sensor node for 150 ms | frames arrive again |
| 4 | `ERR_DRIVE` | blocks running | drive not following: see below | the next start |
| 5 | `ERR_TOO_CLOSE` | holds | converted distance below 180 mm (`DISTANCE_MIN_MM`) | the distance is in range |
| 6 | `ERR_TOO_FAR` | holds | converted distance above 1150 mm (`DISTANCE_MAX_MM`): target too far, out of the beam, or a sensor fault | the distance is in range |
| 7 | `ERR_OUT_OF_REACH` | holds | running, the LinMot within 0.5 mm of a soft limit and \|e\| > 20 mm towards it for 0.5 s | at once when not at the limit, or stopped |
| 8 | `ERR_SENSOR_LINK_ERRORS` | warning | lost frames or receive errors on the sensor link (registers 10, 11) grew within the last 1 s | 1 s without new errors |
| 9 | `ERR_PC_LINK_ERRORS` | warning | corrupt PC requests (register 12) grew within 1 s | 1 s without new errors |
| 10 | `ERR_MISSED_DEADLINE` | warning | an operation missed its deadline within 1 s, counted only in a mode other than stopped (flash writes while stopped stall every operation on purpose) | 1 s without new misses |
| 11 | `ERR_SENSOR_NODE` | warning | the sensor node reports its accelerometer not responding or a start-up error | the sensor node clears its bit |
| 12 | `ERR_RETURN_LINK` | warning | the sensor node reports it gets no panel state from the control node (RS-422 return pair) | the sensor node clears its bit |
| 13 | `ERR_LIST_DEFAULTS` | warning (latched only) | the controller list in flash was invalid: the presets were loaded and stored | the PC clears it |

- **Blocks running:** the servo cannot start (`set_mode` refuses), and the health check stops any running, calibrating or open-loop mode when one appears (a missing curve does not stop calibration or the open-loop test, which do not need it). The servo does not restart by itself.
- **Holds:** the servo stays running with speed 0 and the controller state reset (bumpless), and continues by itself once the condition clears. Too close and too far cannot be told from a sensor fault (a broken wire reads as "far", a target below 150 mm folds back), so they are one class; their sub-ids are the firmware's best guess.
- **Warnings:** the servo keeps running.
- **Latched (register 231):** every bit that was active since the PC last cleared it, except the setup states 0 and 1 (always shown live). A short dropout between two PC polls is not lost. The PC writes a mask to register 231 to clear those bits; bits still active stay set.
- When the sensor link is lost, the range, sensor-node and return-link bits are cleared: they would be stale.

**Drive not following** (`controller.c`, `drive_following`): the drive ignores pulses after its reset until it is homed again, and a broken pulse cable looks the same. Judged once per run, on a move that starts within 1 s of the start (DRIVE_START_MS) from an error of at least 40 mm: a target moving away as fast as the slider follows also leaves the error unchanged (a false stop seen 2026-12-14), so the check needs the still target of a fresh start, and a drive that ignores the pulses does so from the first move. Then: once 30 mm of travel were sent towards the setpoint, and 150 ms later (the sensor shows the travel ~70 ms late), the error must have shrunk by at least a quarter of K × that travel; otherwise `ERR_DRIVE` and stop. A check not completed within 2 s is dropped.

## Error sources

| Source | Detected by | Handling | Reported in |
|---|---|---|---|
| UART receive error (parity, noise, framing, overrun, DMA), bad CRC or impossible length, sensor link | USART hardware, `stream.c` | `RES_ERR_LINK` from the stream core operation, frame dropped | registers 11, 16; bit 8 |
| Missing frames (SEQ gap), sensor link | `stream.c` | statistic | register 10; bit 8 |
| Corrupt request (receive error, wrong length, bad CRC), PC link | `modbus.c` | `RES_ERR_LINK` from the Modbus core operation, no reply | registers 12, 16; bit 9 |
| No status frame for 150 ms | health check | sensor link lost: blocks running | bit 3 |
| Distance outside 180–1150 mm after the curve | `HandleVoltage` | distance not updated, counted once per event; the controller holds | register 14; bits 5, 6 |
| No distance for 100 ms (link failure, out of range) | controller | speed 0 (hold), counted once per timeout | register 15 |
| No calibration curve (or invalid flash record) | `Curve_Init` | running refused | register 22 = 0; bit 0 |
| PC link lost during calibration or the open-loop test | those operations | mode stopped, `RES_ERR_LINK` | registers 5, 16 |
| Curve written while not stopped, or invalid | `HandleCurve` | not stored; the registers show the stored curve again | registers 22-49 |
| Controller list record invalid | `Controller_Init` | presets loaded and stored | bit 13 (latched) |
| Accelerometer read failed | sensor node | `RES_ERR_HW`, statistic; status bit after 10 failures in a row | register 13; bit 11 |
| Sensor node init failed (filter clock, ADC, accelerometer) | sensor node | status bit until reset | bit 11 |
| No panel state from the control node for 150 ms | sensor node | its controller LEDs off, status bit | bit 12; sensor node LD6 off |
| Message could not be queued | both nodes | `RES_ERR_SEND` | – (a frame never queued gets no SEQ, so it is not counted as lost) |
| Processor called with wrong operation type | processors | `RES_ERR_KIND` | register 16 |
| Operation not run before its next period | scheduler (SysTick) | `missedCount` per operation | registers 232 + `OP_ID`; bit 10 |
| Stop button SW1 pressed | EXTI interrupt | LinMot stopped at once, servo stopped | register 5; bit 2 |

Not reported, on purpose: LinMot status (the drive gives no feedback; "drive not following" infers it), failed sends to the PC (the PC waits for each reply, so the transmit queue is empty when we reply), unknown message types (statistic only), errors during start-up (`Operations_Init` returns the first one to `Core_Start`, which `main()` does not act on; on the sensor node a sensor start failure is also sent as a status bit).

## Distance timeout (controller)

`HandleVoltage` stores the time of every valid distance (converted, inside the range). On every run the controller checks the age of its distance. If there is no distance yet, or it is older than `DISTANCE_TIMEOUT_MS` (100 ms), it commands speed 0, which ramps down at `LINMOT_MAX_ACCEL_MM_S2` like any speed change. The servo stays running, so control continues as soon as a new distance arrives. The distance-timeout counter is incremented once when the distance becomes stale, not on every run while it stays stale.

**Time.** All timeouts use `HAL_GetTick()` (ms, `uint32_t`). It wraps to 0 after 2^32 ms ≈ 49.7 days. Ages are always computed as `now - last` in `uint32_t`, which stays correct across the wrap. Never compare `now > last + timeout`.

## Health check (control node)

A periodic operation every 100 ms, last in `operations[]`, so it sees the state after everything else has run in that pass. It reads the counters where they already are (`Stream_Stats`, the Modbus slave's `stats`, `errorCount` and `missedCount` of each operation) and does not own them. It writes the diagnostic registers, sets the link, sensor-node and deadline bits, stops the servo on a blocking bit and drives the LEDs.

- **Sensor link lost:** no valid status frame for `SENSOR_LINK_TIMEOUT_MS` (150 ms, three status periods), after a start-up grace of 300 ms.
- **PC link:** connected if a valid request arrived within `PC_LINK_TIMEOUT_MS` (1000 ms). Losing the PC does not stop the servo: the PC is diagnostics, not a required part. It is a status, not an error.
- **Counters as warnings:** a counter that grew keeps its warning bit for 1 s (`WARN_HOLD_MS`). The first value read after start-up is the baseline.

## Diagnostic registers

The part of the register map that reports errors; the complete map is in [communication.md](communication.md). Counters are 16 bit and start again at 0 after 65535.

| Address | Register | Source |
|---|---|---|
| 5 | servo state: 0 = stopped, 1 = running, 2 = stop button SW1, 3 = calibrating, 4 = open loop | application |
| 9 | active errors and warnings (bits above) | `errors.c` |
| 10 | sensor link: lost frames | `StreamStats.lost` |
| 11 | sensor link: receive errors | `StreamStats.errors` |
| 12 | PC link: corrupt requests | Modbus slave `stats.errors` |
| 13 | accelerometer errors | counted on the sensor node |
| 14 | distance out-of-range events | `HandleVoltage` |
| 15 | distance timeouts | controller |
| 16 | failed operation runs | sum of `errorCount` over the control node's operations |
| 231 | latched errors; a write clears the bits written | `errors.c` |
| 232 + `OP_ID` | missed deadlines, one per control-node operation | `missedCount` |

## Indication

The LEDs are a summary for running without the PC; the PC shows every id by name.

**Control node** (states only; Discovery user LEDs, UM1570 Rev 7, section 6.4, p. 19; `health.c`):

| LED | Colour | Pin | On | Blinking | Off |
|---|---|---|---|---|---|
| LD3 – run | red | PE9 | running (any mode) | stop button SW1 | stopped |
| LD6 – sensor | green | PE15 | sensor link OK | holding (too close, too far, out of reach) or sensor node fault | sensor link lost |
| LD4 – PC | blue | PE8 | PC connected | – | no PC |
| LD10 – fault | red | PE13 | drive not following | no zero or no curve | – |
| LD8 – warning | orange | PE14 | missed deadline (wins) | link errors (sensor, PC, return link) | – |

LD5, LD7 and LD9 stay off. The USER button (PA0) only starts and stops (a click, 30 ms to 1 s).

**Sensor node** (`sensor-node/panel.c`): one LED per controller id, the selected one on: 1 LD7 green PE11, 2 LD5 orange PE10, 3 LD3 red PE9, 4 LD9 blue PE12, 5 LD8 orange PE14; all of them on while the USER button has been held 3 s. LD6 green PE15: the control node's panel state arrives (all controller LEDs off without it). USER button: a click selects the next controller in the list, a hold of 3 s takes the zero (only while stopped; the control node refuses it otherwise).

The two nodes talk over the RS-422 return pair: the control node sends `MSG_PANEL_STATE` (selected id and the list) every 50 ms, the sensor node sends `MSG_PANEL_REQUEST` (action and a number that grows per gesture, sent 3 times; the control node acts once per number) ([communication.md](communication.md)).

**PC** (`errors_window.py`): the State badge turns red while any error that blocks running or holds is active or latched, orange for warnings only; a click opens the errors window: active entries first (with the time first seen), then "occurred hh:mm:ss, cleared" until Clear, which also clears register 231. The PC adds its own entries to the same list ("Connection to the control node lost"). The Operate banner shows the most severe active error that is not a setup state; a refused or stopped run names the blocking bits.

- On the MikroElektronika shield, PE8–PE15 only go to the pass-through headers HD1 and HD3, not to a mikroBUS socket, so they do not collide with the ELE340_GRSN or the LinMot card (STM32F3 Discovery Shield user manual, schematic, pp. 6–7).

## Open points

- **Disconnected sensor vs target beyond 150 cm.** The datasheet only specifies the output up to 150 cm: 0.25 V min, 0.4 V typ, 0.55 V max at 150 cm (GP2Y0A02YK0F, Electro-optical Characteristics, p. 3). Both read as "too far" (bit 6).
- **Too close.** Below about 15 cm the output falls again (about 2.75 V at 15 cm, about 2.3 V at 10 cm, datasheet Fig. 2, p. 5, typical curve) and cannot be told from about 22 cm by the voltage.
- **Not tested on the rig yet:** drive not following (needs a run with the drive un-homed), out of reach and the range bits on the rig, the latched bits of short dropouts, and both panels by hand (sensor node not flashed yet).
