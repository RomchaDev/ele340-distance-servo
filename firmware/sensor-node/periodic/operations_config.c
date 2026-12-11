// Operations of the sensor node: the only place that lists what runs periodically.

#include "operations_config.h"

#ifndef TEST_BUILD                          // real operations; the tests are in operations_config_*_test.c
#include "sensor_operations.h"
#include "distance_sensor.h"
#include "accelerometer.h"
#include "operation_constructors.h"
#include "stream_messages.h"
#include "panel.h"

PeriodicOperation operations[OPERATION_COUNT];
const int operationCount = OPERATION_COUNT;

#define OP(id) &operations[id], id          // the first two arguments of every constructor

// Returns the first error. A sensor that does not start is also sent as a status bit, and the
// operations are created in any case, so the control node learns about it.
Result Operations_Init(void)
{
    Result r = UART_Init(UART_RS422);       // baud rate etc. in CubeMX
    Result sensors = Result_First(DistanceSensor_Init(), Accelerometer_Init());
    r = Result_First(r, sensors);
    r = Result_First(r, Sensor_SetStatusFlag(SENSOR_STATUS_INIT_ERROR, sensors.code != RES_OK));
    r = Result_First(r, Panel_Init());

    // Line load at 115200 baud (~11,500 B/s): acceleration 2,400 + voltage 800 + status 180 B/s
    // (6 framing bytes per frame) = ~29 %.
    // The control node sends its panel state every 50 ms (2 bytes + 6 framing); a button gesture sends 3 requests.
    //                                                            id                 period [ms]
    r = Result_First(r, MakeStreamCoreOperation  (OP(OP_ID_CONTROL_LINK),   1, UART_RS422));
    r = Result_First(r, MakeUartStreamOperation  (OP(OP_ID_PANEL_STATE),   10, UART_RS422, MSG_PANEL_STATE, HandlePanelState));
    r = Result_First(r, MakeDistanceOperation    (OP(OP_ID_DISTANCE),      10));    // GP2Y0A02YK0F updates every 38.3 +- 9.6 ms
    r = Result_First(r, MakeAccelerationOperation(OP(OP_ID_ACCELERATION),   5));
    r = Result_First(r, MakeSensorStatusOperation(OP(OP_ID_SENSOR_STATUS), 50));
    //                                                                     port   pin        trigger inverted
    return Result_First(r, MakeGpioOperation(OP(OP_ID_USER_BUTTON), PANEL_PERIOD_MS, GPIOA, GPIO_PIN_0, false, false, HandleUserButton));  // pressed = HIGH
}

#endif
