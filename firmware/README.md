# Firmware

Firmware for the two STM32F3 nodes: the sensor node (M1) and the control node (M2). Code shared by both nodes is in `common/`; each node folder holds only what is specific to that node.

Status: design sketch. The files compile without warnings (`arm-none-eabi-gcc -std=c11 -Wall -Wextra`) against the ST CMSIS and F3 HAL headers, for both nodes, but the STM32CubeIDE projects do not exist yet and nothing has run on hardware.

## Layout

```
firmware/
├── common/
│   ├── core/          glue to the CubeMX project (Core_Start, Core_Run, Core_Tick), Result type
│   ├── periodic/      periodic-operation framework (types, scheduler) and the common operation types:
│   │                  GPIO, UART stream, Modbus core, Modbus register, task
│   └── comm/          communication, independent of operations: UART driver, stream protocol,
│                      stream messages (payload layouts shared by both nodes), Modbus protocol, CRC
├── sensor-node/
│   ├── periodic/      node_operation_data.h, sensor operations, operations_config (the node's operation list)
│   ├── comm/          uart_config (the node's UARTs), messages (what the node reports)
│   ├── distance_sensor  Sharp sensor via ELE340_GRSN: filter clock, ADC with DMA, distance in mm
│   └── accelerometer  LSM303DLHC over I2C
└── control-node/
    ├── periodic/      node_operation_data.h, operations_config
    ├── controllers/   one handler per controller (pid_controller), run by task operations
    ├── comm/          uart_config, messages, modbus_registers (register map for the PC)
    ├── app_handlers   handlers of the control node
    ├── estop          emergency stop (EXTI interrupt)
    └── linmot         interface to the LinMot drive (speed output, stop)
```

Dependencies go downwards only: `core → periodic → comm`. `comm` knows nothing about operations.

**Node-specific parts used by common code.** Three headers have the same name in both nodes and are found through the include path of the node's project:

| Header | Used by | Defines |
|---|---|---|
| `uart_config.h` | `comm/uart_driver` | `UartModule` (the node's UARTs) and their HAL handles |
| `node_operation_data.h` | `periodic/periodic_operation.h` | `NodeOperationData`: the data of the node's own operation types (union member `node`) |
| `operations_config.h` | `periodic/scheduler`, `core` | the node's operation list and `Operations_Init()` |

**Include paths of a node project:** `common/core`, `common/periodic`, `common/comm`, `<node>`, `<node>/periodic`, `<node>/comm` (control node also `control-node/controllers`).

## CubeMX project of a node

CubeMX generates `main()`, the clock setup, the peripheral setup (GPIO, DMA, USART) and the interrupt handlers in each node's project; `HAL_Init()` sets SysTick to 1 ms. Our code is called from two places, inside the USER CODE sections so CubeMX keeps them:

- `main()`, after all `MX_..._Init()` calls: `Core_Start(); Core_Run();`
- `SysTick_Handler()` in `stm32f3xx_it.c`, after `HAL_IncTick()`: `Core_Tick();`

CubeMX settings the code relies on (pins from the course's signal budget for the shield):

| Node | Peripheral | Pin | Setting |
|---|---|---|---|
| both | USART3 (RS-422) | PD8 TX, PD9 RX | asynchronous, RX DMA **circular**, interrupt on |
| both | clock | – | HCLK 72 MHz, APB1 36 MHz; HSE = bypass (8 MHz from the ST-LINK, UM1570 p. 19) |
| control | USART2 (PC) | PA2 TX, PA3 RX | asynchronous, RX DMA circular, interrupt on |
| control | GPIO | PA0 | input (USER button) |
| control | GPIO_EXTI4 | PF4 | falling edge, no pull, EXTI line 4 interrupt, priority 0 (e-stop) |
| control | TIM3 CH1 | PB4 | output compare, toggle on match, pulse 0, auto-reload preload on (LinMot pulses) |
| control | GPIO | PB5 | output (LinMot direction) |
| sensor | TIM4 CH1 | PD12 | PWM generation; TRGO = update event (MAX7407 clock, ADC trigger) |
| sensor | ADC3 IN1 | PB1 | 12 bit, 181.5 cycles, external trigger TIM4 TRGO rising, DMA2 ch5 circular half word, DMA continuous requests on |
| sensor | I2C1 | PB6 SCL, PB7 SDA | standard (accelerometer) |

## Periodic operations

Everything that must run at a fixed interval is a **periodic operation**: reading a GPIO, taking RS-422 frames, answering Modbus requests, running the controller, sending sensor data. Each node lists its operations in one place (`operations_config.c`). SysTick and the main loop treat all of them the same way and do not know what they do.

Each operation has a **processor** (does the work) and, depending on the type, a **handler** (what to do with the result; optional for most types). The processor pointer also identifies the operation's type; there is no separate type tag. Common types are created with the constructors in `common/periodic/operation_constructors.c`, node types with constructors in the node folder.

```
 Hardware ──► comm/uart_driver   HAL + DMA: bytes → circular buffer; transmit queue
                  │
 periodic/scheduler   Scheduler_Tick (SysTick, 1 ms): ticks++ per operation → mark as due
                      RunDueOperations() (main loop): run the processor of every due operation
                  │
 processors           ProcessGpioOperation, ProcessUartStreamOperation, ProcessModbusCoreOperation, ProcessModbusRegOperation (common)
                      ProcessTaskOperation (calls its handler, e.g. a controller) (common);
                      ProcessDistanceOperation, ProcessAccelerationOperation,
                      ProcessSensorStatusOperation (sensor node)
                  │
 handlers             what to do with the data (node application)
```

Rules:

- **Processors run in the main context only** (`RunDueOperations` or `RunOperationNow`). An interrupt may set `due`, never call a processor: processors keep state that is not protected against re-entry.
- **Order in `operations[]` matters.** An operation that produces data comes before the one that uses it, so both run in the same pass.
- **Missed deadlines are counted.** If SysTick finds `due` still set when the period runs out again, `missedCount` is incremented.
- **Enable/disable at runtime:** `SetOperationEnabled(id, on)`. All operations are created at startup (no `malloc`), so IDs stay valid. The operation's state is kept while disabled.
- **Non-periodic runs:** `RunOperationNow(id)` runs an operation immediately without changing its schedule, e.g. to take the newest frame of a stream operation that runs less often than its user. Not used at the moment: the control node's stream operations run every 1 ms, before the controller.

## RS-422 stream (sensor node → control node)

| START `0xAA` | TYPE | SEQ | LEN | PAYLOAD (LEN bytes) | CRC16 (low, high) |
|---|---|---|---|---|---|

CRC covers START to the end of PAYLOAD; the length and CRC make a false start (a data byte `0xAA`) detectable.

- **Receiving** (`comm/stream.c`): frames are assembled once per UART. Each accepted message type has one slot with its newest frame; a new frame overwrites it. One stream operation per message type takes the frame from its slot (`Stream_Take`); its constructor creates the slot. Frames of other types are dropped.
- **Sending:** `Stream_Send` builds a frame and queues it in the UART transmit queue. SEQ counts all frames on a link; the receiving side counts gaps as lost frames.
- **Link errors** (CRC, framing, receive errors), lost frames and unknown types are counted in `Stream_Stats(module)`.
- **Messages** (`comm/stream_messages.c`, shared by both nodes, little-endian). Distance and acceleration are separate messages, because they change at different rates: the distance sensor (GP2Y0A02YK0F) updates only every 38.3 ms ± 9.6 ms (datasheet, Fig. 1, p. 4), the accelerometer much more often.

  | Type | Payload | Sent by the sensor node every |
  |---|---|---|
  | `MSG_DISTANCE` (0x01) | distance [mm], int16 (2 bytes) | 20 ms |
  | `MSG_SENSOR_STATUS` (0x02) | state / fault code (1 byte) | 50 ms |
  | `MSG_ACCELERATION` (0x03) | x, y, z [mg], int16 each (6 bytes) | 5 ms |

- **Bandwidth:** at 115200 baud the line carries about 11,500 bytes/s. With 6 framing bytes per frame, the periods above use about 2,940 bytes/s, about 26 % of the line.
- **Timing:** each value's sample time is only known as its arrival time. If the estimator needs exact sample times, a timestamp (the sensor node's ms tick) can be added to the payloads.
- **Status is sent periodically**, not as a one-off event, so a lost frame is replaced by the next one.

## PC link (control node ↔ PC)

Modbus RTU, the control node is slave 1 (`MODBUS_SLAVE_ADDR`). A request is complete when the line goes silent; the HAL reports an idle line after 1 silent character (the Modbus specification says 3.5), which works because the PC sends each request in one go.

| Function | Request | Reply |
|---|---|---|
| 03 Read registers | start address + number of registers (1–125, consecutive) | byte count + values |
| 06 Write one register | address + value (writable registers only) | echo of the request |
| anything else | – | exception 01 (illegal function) |

Unknown or read-only register: exception 02. Rejected value: the validator's exception (normally 03). Functions and exception codes follow the Modbus Application Protocol Specification V1.1b3, sections 6.3, 6.6 and 7.

- **Values from the application** (distance, deviation, state) are stored with `Modbus_Set`, called through the `Report_...` functions in `control-node/comm/messages.c`. Nothing is sent; the PC reads them. `writeCount` is not changed.
- **Checking writes:** each writable register can have a validator in the register map (`control-node/comm/modbus_registers.c`). Before a write is stored, the Modbus slave calls it; only if it accepts is the value stored, `writeCount` incremented and the echo sent, otherwise the exception is sent. Validators must be fast and without side effects.
- **Reacting to writes: Modbus register operations.** Each one watches one register and calls its handler when it sees a new `writeCount`. The echo means "accepted", not "done".

## Sensor node: distance and acceleration

- **Distance** (`sensor-node/distance_sensor.c`): Sharp GP2Y0A02YK0F → ELE340_GRSN (MAX7407 elliptic low-pass, LT1789 with gain 1 subtracting the RP1 wiper voltage) → ADC3_IN1 on PB1.
  - The MAX7407 needs a clock of 100 × its corner frequency (TIM4_CH1, PD12, 50 % duty). Corner 50 Hz: below the 80 Hz RC in front of the filter, above the sensor's ~26 Hz update rate. The same timer triggers the ADC at 5 kHz, so the clock feedthrough is sampled at a fixed phase.
  - DMA fills a 100-sample ring (20 ms); the distance operation (every 20 ms) averages it.
  - Voltage → distance with a fit to the datasheet curve (Fig. 2): L = 76.5 / (V + 0.048) − 9.1 cm, RMS error 0.9 cm over 20–150 cm. Outside 20–150 cm the value is clamped and a status bit is set.
- **Acceleration** (`sensor-node/accelerometer.c`): LSM303DLHC on the Discovery, I2C1, 200 Hz, ±2 g, high resolution (1 mg per LSB). Read every 5 ms (blocking, about 1 ms).
- **Status** (`MSG_SENSOR_STATUS`, every 50 ms): bits for distance out of range, accelerometer error, start-up error.

## LinMot output (control node)

- `control-node/linmot.c`: step pulses on PB4 (TIM3_CH1) and direction on PB5, through the LinMot card (MAX3084, no inversion) to the drive's X13 input. Drive setting (LinMot Talk): Step/Dir, decoding 1x, Position Indexing, so every rising edge moves one increment and the pulse frequency sets the speed.
- Increment 1 µm (`LINMOT_UM_PER_PULSE`, must match "Pos. Indexing Settings, Resolution"). The MAX3084 is rated for 500 kbps, i.e. 250 kHz pulses = 250 mm/s at 1 µm, so `LINMOT_MAX_SPEED_MM_S` is 200 mm/s. A larger increment allows higher speeds with coarser steps.
- The timer runs in toggle mode; prescaler and auto-reload are chosen per frequency (1 Hz to 200 kHz). New values take effect at the next update, so no shortened pulse.
- The speed is ramped to `LINMOT_MAX_ACCEL_MM_S2`. The direction changes only while no pulses are output.
- `LinMot_Stop()` (also from the e-stop interrupt) forces the output low and stops the timer; pulses stay off until the next `LinMot_Start()`. In Position Indexing, no pulses means the drive holds its position.

## Emergency stop (control node)

The e-stop is SW1 on the control node's ELE340_GRSN, pin PF4 (47 kΩ pull-up, pressed = LOW). Every STM32F303 GPIO can be an interrupt source ("all mappable on external interrupt vectors", datasheet p. 1); PF4 uses EXTI line 4, which has its own interrupt vector.

- Not a periodic operation, which would react only after up to one period. The falling edge triggers an interrupt with the highest priority that stops the LinMot output (`LinMot_Stop`) and sets a latched flag (`control-node/estop.c`). Bouncing does not matter.
- A GPIO operation polls SW1 every 10 ms (`HandleEstopState`): it sets the servo to stopped, updates the state and command registers, and clears the latch once SW1 is released. The servo does not restart by itself; a new start is needed. Register updates happen here and not in the interrupt, because the registers are main-context data.
- Start/stop: from the PC (command register) and from the Discovery USER button (PA0, each press toggles), with the same function. Starting is refused while the e-stop is active.
- This is a software stop: it stops our speed signal. A stop that also works if the software hangs would have to act on the drive's enable input or the motor supply (open point; our drive variant has no safe torque off).

## Open points

- Baud rate of the RS-422 link (check the ADM3488's maximum data rate), controller period, operation periods.
- Sensor node: measure VREF+ (`VDDA_V`, about 3.0 V on the Discovery) and the RP1 wiper voltage (`WIPER_V`); calibrate the distance formula on the real sensor. At 20 cm the sensor gives about 2.5 V, above the LT1789's input range (VS − 1 V), so near distances may be compressed: check TP14/TP15/TP17.
- MAX7407 filter corner (50 Hz) is our choice; the elliptic filter's step response rings, lower the corner if that disturbs the control.
- LinMot: which direction level is which (test), the X13 pins for Step/Dir and the cable to the LinMot card, LinMot Talk settings, `LINMOT_MAX_ACCEL_MM_S2`.
- Speed sign convention between the controller (error = distance − setpoint) and the direction pin: check at the first test.
- Controllers: each controller is a handler run by its own task operation; only one is enabled at a time (`SetOperationEnabled`, from the controller register). The PID handler is a first version (gains, limits, anti-windup, derivative from filtered data).
- Stream assembly: after a CRC error it searches for the next `0xAA` after the broken frame; a later start byte inside the broken frame is skipped.
- Stream link errors are only counted; who evaluates them (fault code, safe state) is open.
- SEQ after a restart of the sending node: the first frame shows a gap, counted once as lost frames.
- Modbus register operation disabled and re-enabled: if the register was written meanwhile, the handler runs once with the newest value. Decide per register if that is wanted (e.g. not for "start").
- Register addresses and the default setpoint, to be fixed together with the PC application.
- Communication-loss detection (no valid sensor frame for N ms → safe state) belongs in the application.
- If the controller's timing jitter turns out too large, it can move to a hardware-timer interrupt.
