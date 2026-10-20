# Error handling and indication

How the firmware detects errors, what it does about them, and how they reach the PC and the LEDs on the control node.

Status: implemented in the firmware (control node: `app_handlers.c`, `controllers/pid_controller.c`, `health.c`; sensor node: `sensor_operations.c`). Compiled, not tested on hardware yet.

## Returned or counted

Every error is either returned or counted, depending on what it is about:

- **Returned** (`RES_ERR_...`): the call's own job failed. The scheduler passes the result to `HandleErr`, which counts it per operation (`errorCount`).
  - `RES_ERR_SEND`: a message could not be queued for sending.
  - `RES_ERR_HW`: a hardware read failed (accelerometer).
  - `RES_ERR_KIND`: a processor was called with an operation of another type (programming error).
- **Counted, never returned:** errors in received data. They belong to the link, not to one operation: one call to `Stream_Receive` assembles frames of every type, so a returned error would land on whichever operation happened to drain the buffer. They are counted per UART (`Stream_Stats`, the Modbus slave's `stats`).
- **Not errors:** `RES_NO_DATA` (nothing new) and `RES_DISABLED`.

A single error is an event, not a fault. Whether something is a fault (shown on the LEDs, reported to the PC, stops the servo) is decided in two places that see enough to judge it: the controller (distance timeout) and the health check (states and counters over time).

## Error sources

| Source | Detected by | Handling | Reported in |
|---|---|---|---|
| UART receive error (parity, noise, framing, overrun, DMA), sensor link | USART hardware, `stream.c` | counted, frame being assembled is dropped | register 11 |
| Bad CRC or impossible length, sensor link | `stream.c` | counted, frame dropped | register 11 |
| Missing frames (SEQ gap), sensor link | `stream.c` | counted | register 10 |
| Corrupt request (receive error, wrong length, bad CRC), PC link | `modbus.c` | counted, no reply | register 12 |
| Distance older than 100 ms | controller | speed 0, counted once per timeout | register 15, register 9 bit 15 |
| Distance out of range or sensor disconnected | sensor node | status bit, counted once per event | register 9 bit 0, register 14 |
| Accelerometer read failed | sensor node | returned (`RES_ERR_HW`), counted | register 13, register 9 bit 1 after 10 failures in a row |
| Sensor node init failed (filter clock, ADC, accelerometer) | sensor node | status bit, set until reset | register 9 bit 2 |
| Message could not be queued, sensor node | sensor node | returned (`RES_ERR_SEND`) | – (frame missing, shows as lost frames) |
| Processor called with wrong operation type | processors | returned (`RES_ERR_KIND`) | register 16 |
| Operation not run before its next period | scheduler (SysTick) | `missedCount` per operation | registers 19 + `OP_ID` |
| E-stop pressed | EXTI interrupt | LinMot stopped at once, servo set to stopped | register 5 |

Not reported, on purpose: LinMot status and errors (the drive gives no feedback), failed sends to the sensor node (the control node sends nothing to it), failed sends to the PC (the PC waits for each reply, so the transmit queue is empty when we reply), unknown message types, `Stream_Accept` failure at startup, HAL start failures (CubeMX setup errors, visible at the first test).

## Distance timeout (controller)

`HandleDistance` stores the time of every valid distance frame. On every run the controller checks the age of its distance. If there is no distance yet, or it is older than `DISTANCE_TIMEOUT_MS` (100 ms), it commands speed 0, which ramps down at `LINMOT_MAX_ACCEL_MM_S2` like any speed change. The servo stays running, so control continues as soon as a new distance arrives. The distance-timeout counter is incremented once when the distance becomes stale, not on every run while it stays stale.

The stop does not wait for the health check: it happens within one controller period (5 ms) after the timeout. At the maximum speed of 200 mm/s, a 1 s delay would mean up to 200 mm of travel on old data.

**Time.** All timeouts use `HAL_GetTick()` (ms, `uint32_t`). It wraps to 0 after 2^32 ms ≈ 49.7 days. Ages are always computed as `now - last` in `uint32_t`, which stays correct across the wrap. Never compare `now > last + timeout`.

## Health check (control node)

A periodic operation every 100 ms, last in `operations[]`, so it sees the state after everything else has run in that pass. It reads the counters where they already are (`Stream_Stats`, the Modbus slave's `stats`, `errorCount` and `missedCount` of each operation, the distance-timeout counter) and does not own them. It writes the diagnostic registers and drives the LEDs.

- **Sensor link lost:** no valid distance frame for 100 ms. There is no warning level; link errors are only counters.
- **PC link:** connected if a valid request arrived within `PC_LINK_TIMEOUT_MS` (1000 ms, one constant). The PC must poll at least that often. Losing the PC does not stop the servo: the PC is diagnostics, not a required part.

## Diagnostic registers

The part of the register map that reports errors; the test registers 17 and 18 are left out; the complete map is in [communication.md](communication.md). All are read-only and lie in one block, so the PC reads them with one function 03 request; nothing is packed. Counters are 16 bit and wrap; the PC computes differences modulo 65536.

| Address | Register | Source |
|---|---|---|
| 5 | servo state: 0 = stopped, 1 = running, 2 = e-stop | application |
| 9 | sensor state (bits, see below) | sensor node status byte + link lost |
| 10 | sensor link: lost frames | `StreamStats.lost` |
| 11 | sensor link: receive errors | `StreamStats.errors`: UART receive error, bad CRC or impossible length |
| 12 | PC link: corrupt requests | Modbus slave `stats.errors` |
| 13 | accelerometer errors | counted on the sensor node, sent to the control node |
| 14 | distance out-of-range events | counted on the sensor node, sent to the control node |
| 15 | distance timeouts | controller: times the distance became older than 100 ms |
| 16 | software faults | sum of `errorCount` over the control node's operations; should stay 0 |
| 19 + `OP_ID` | missed deadlines, one per control-node operation | `missedCount` |

## Sensor state (register 9)

0 = everything OK. Bits 0–7 are the sensor node's status byte, copied unchanged; bit 15 is set by the health check. Statuses are bits here; how often something happened is in the counters (registers 13 and 14).

| Bit | Meaning |
|---|---|
| 0 | distance out of range (outside 20–150 cm) or sensor disconnected; the two cannot be told apart yet |
| 1 | accelerometer not responding: 10 consecutive failed reads (50 ms), cleared by the next good read. Single failures only count in register 13. |
| 2 | init error: filter clock, ADC or accelerometer did not start (stays set until reset) |
| 15 | sensor link lost; bits 0–7 are then cleared, because they would be stale (value `0x8000`) |

The sensor node sends its status byte and both counters every 50 ms (message layout in [communication.md](communication.md)). The out-of-range counter is checked on every distance read (20 ms), on the sensor node, so dropouts shorter than the 50 ms status period are not missed. Dropouts shorter than about 20 ms are averaged away by the 100-sample mean and show as a wrong distance instead. A bad contact gives many short events, a target leaving the range a few long ones.

## LEDs (control node)

Two of the Discovery board's user LEDs show statuses only; the counters are for the PC. Different colours, so the two cannot be confused.

| LED | Colour | Pin | On | Blinking | Off |
|---|---|---|---|---|---|
| LD6 – sensor | green | PE15 | sensor link OK and register 9 = 0 | link OK, but a sensor status bit is set (register 9 bits 0–7: out of range or disconnected, accelerometer not responding, init error) | sensor link lost (register 9 bit 15) |
| LD4 – PC | blue | PE8 | PC connected (valid request within 1 s) | – | PC not connected |

- Colours and pins: UM1570 Rev 7 (STM32F3DISCOVERY user manual), section 6.4 "LEDs", p. 19. The other user LEDs are LD3 red PE9, LD5 orange PE10, LD7 green PE11, LD8 orange PE14, LD9 blue PE12, LD10 red PE13.
- CubeMX: PE8 and PE15 as GPIO outputs (push-pull, no pull, low speed, initially low).
- On the MikroElektronika shield, PE8–PE15 only go to the pass-through headers HD1 and HD3, not to a mikroBUS socket, so they do not collide with the ELE340_GRSN or the LinMot card (STM32F3 Discovery Shield user manual, schematic, pp. 6–7).

## Open points

- **Disconnected sensor vs target beyond 150 cm.** The datasheet only specifies the output up to 150 cm: 0.25 V min, 0.4 V typ, 0.55 V max at 150 cm (GP2Y0A02YK0F, Electro-optical Characteristics, p. 3). What a disconnected input gives depends on the board, and the RP1 wiper subtraction in the LT1789 may bring both to 0 V. Measure the raw ADC value with the sensor unplugged and pointed at empty space; add a separate "sensor disconnected" bit only if the two are clearly apart.
- **Too close.** Below about 15 cm the output falls again (about 2.75 V at 15 cm, about 2.3 V at 10 cm, datasheet Fig. 2, p. 5, typical curve) and cannot be told from about 22 cm by the voltage.
